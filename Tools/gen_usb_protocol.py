#!/usr/bin/env python3
"""Generate matching C (STM32) and Python (Jetson) USB CDC protocol files from Protocol/usb_protocol.json."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
SCHEMA_PATH = ROOT / "Protocol" / "usb_protocol.json"
C_OUT_PATH = ROOT / "Core" / "Inc" / "Systems" / "Comms" / "Usb" / "USBProtocol.h"
PY_OUT_PATH = ROOT / "Tools" / "usb_protocol.py"

TYPE_MAP: dict[str, tuple[str, str, str, int]] = {
    # schema_type: (c_type, struct_fmt, py_type, size_bytes)
    "uint8":   ("uint8_t",  "B", "int",   1),
    "int8":    ("int8_t",   "b", "int",   1),
    "uint16":  ("uint16_t", "H", "int",   2),
    "int16":   ("int16_t",  "h", "int",   2),
    "uint32":  ("uint32_t", "I", "int",   4),
    "int32":   ("int32_t",  "i", "int",   4),
    "float32": ("float",    "f", "float", 4),
}


def parse_msg_id(raw_id: str | int) -> int:
    return int(raw_id, 0) if isinstance(raw_id, str) else int(raw_id)


def payload_size(msg: dict[str, Any]) -> int:
    return sum(TYPE_MAP[f["type"]][3] for f in msg["fields"])


def validate_schema(schema: dict[str, Any]) -> None:
    max_payload = int(schema.get("max_payload_bytes", 58))
    seen_ids: set[int] = set()
    seen_names: set[str] = set()
    for msg in schema["messages"]:
        msg_id = parse_msg_id(msg["id"])
        name = msg["name"]
        if not (0 <= msg_id <= 0xFE):
            raise ValueError(f"Message {name} ID {msg_id:#x} out of range 0x00..0xFE")
        if msg_id in seen_ids:
            raise ValueError(f"Duplicate message ID {msg_id:#x}")
        if name in seen_names:
            raise ValueError(f"Duplicate message name {name}")
        seen_ids.add(msg_id)
        seen_names.add(name)
        for f in msg["fields"]:
            if f["type"] not in TYPE_MAP:
                raise ValueError(f"Unsupported type '{f['type']}' in {name}.{f['name']}")
        size = payload_size(msg)
        if size > max_payload:
            raise ValueError(f"Message {name} payload ({size} B) exceeds max ({max_payload} B)")


def generate_c_header(schema: dict[str, Any]) -> str:
    version = int(schema["version"])
    lines: list[str] = [
        "// AUTO-GENERATED from Protocol/usb_protocol.json by Tools/gen_usb_protocol.py.",
        "// Do not edit by hand; update usb_protocol.json and re-run gen_usb_protocol.py.",
        "",
        "#ifndef SWERVEWORKS_USB_PROTOCOL_H",
        "#define SWERVEWORKS_USB_PROTOCOL_H",
        "",
        "#include <stdint.h>",
        "#include <string.h>",
        '#include "USBCommsSystem.h"',
        '#include "../../../Utils/Common.h"',
        "",
        f"#define USB_PROTOCOL_VERSION {version}u",
        "",
    ]

    for msg in schema["messages"]:
        name = msg["name"]
        msg_id = parse_msg_id(msg["id"])
        size = payload_size(msg)
        struct_name = f"USB_{name}Msg"
        id_macro = f"USB_PROTO_ID_{name.upper()}"

        lines.append(f"// {name} (ID {msg_id:#04x}, {size} bytes, {msg['direction']}): {msg.get('description', '')}")
        lines.append(f"#define {id_macro} 0x{msg_id:02X}u")
        lines.append(f"typedef struct __attribute__((packed)) {{")
        for f in msg["fields"]:
            c_type = TYPE_MAP[f["type"]][0]
            unit = f.get("unit", "")
            comment = f" // [{unit}]" if unit else ""
            lines.append(f"    {c_type} {f['name']};{comment}")
        lines.append(f"}} {struct_name};")
        lines.append(f"_Static_assert(sizeof({struct_name}) == {size}u, \"{struct_name} size mismatch\");")
        lines.append("")

        lines.append("/**")
        lines.append(f" * @brief Decodes a received USB_Packet into a {struct_name} struct.")
        lines.append(" *")
        lines.append(" * @param pkt Pointer to the received USB_Packet.")
        lines.append(f" * @param out Pointer to the destination {struct_name}.")
        lines.append(" * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.")
        lines.append(" */")
        lines.append(f"static inline int usbDecode{name}(const USB_Packet* pkt, {struct_name}* out) {{")
        lines.append(f"    if (pkt == NULL || out == NULL || pkt->msg_id != {id_macro} || pkt->len != sizeof({struct_name})) {{")
        lines.append("        return _FAILURE;")
        lines.append("    }")
        lines.append(f"    memcpy(out, pkt->payload, sizeof({struct_name}));")
        lines.append("    return _SUCCESS;")
        lines.append("}")
        lines.append("")

        lines.append("/**")
        lines.append(f" * @brief Encodes and transmits a {struct_name} packet over USB CDC.")
        lines.append(" *")
        lines.append(" * @param usb Pointer to the initialized USBCommsSystem.")
        lines.append(f" * @param msg Pointer to the {struct_name} payload to send.")
        lines.append(" * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.")
        lines.append(" */")
        lines.append(f"static inline int usbSend{name}(USBCommsSystem* usb, const {struct_name}* msg) {{")
        lines.append("    if (usb == NULL || msg == NULL) {")
        lines.append("        return _FAILURE;")
        lines.append("    }")
        lines.append(f"    return sendUSBPacket(usb, {id_macro}, (const uint8_t*)msg, (uint8_t)sizeof({struct_name}));")
        lines.append("}")
        lines.append("")

    lines.append("#endif // SWERVEWORKS_USB_PROTOCOL_H")
    lines.append("")
    return "\n".join(lines)


def generate_python_module(schema: dict[str, Any]) -> str:
    version = int(schema["version"])
    max_payload = int(schema.get("max_payload_bytes", 58))
    lines: list[str] = [
        '"""AUTO-GENERATED from Protocol/usb_protocol.json by Tools/gen_usb_protocol.py.',
        "",
        "Drop-in Python framing and typed message codec for Jetson Nano <-> STM32 USB CDC.",
        '"""',
        "",
        "from __future__ import annotations",
        "",
        "from dataclasses import dataclass",
        "import struct",
        "from typing import ClassVar",
        "",
        f"USB_PROTOCOL_VERSION = {version}",
        "USB_FRAME_SYNC0 = 0xAA",
        "USB_FRAME_SYNC1 = 0x55",
        f"USB_MAX_PAYLOAD_SIZE = {max_payload}",
        "",
        "",
        "def calc_crc16(data: bytes) -> int:",
        '    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) matching USBCommsSystem.c."""',
        "    crc = 0xFFFF",
        "    for b in data:",
        "        crc ^= b << 8",
        "        for _ in range(8):",
        "            if crc & 0x8000:",
        "                crc = ((crc << 1) ^ 0x1021) & 0xFFFF",
        "            else:",
        "                crc = (crc << 1) & 0xFFFF",
        "    return crc",
        "",
        "",
        "def encode_frame(msg_id: int, payload: bytes) -> bytes:",
        '    """Wrap a message ID and raw payload in the [0xAA][0x55][ID][LEN][PAYLOAD][CRC16_LE] wire frame."""',
        "    if len(payload) > USB_MAX_PAYLOAD_SIZE:",
        '        raise ValueError(f"Payload too large: {len(payload)} > {USB_MAX_PAYLOAD_SIZE}")',
        "    body = bytes([msg_id & 0xFF, len(payload) & 0xFF]) + payload",
        "    crc = calc_crc16(body)",
        "    return bytes([USB_FRAME_SYNC0, USB_FRAME_SYNC1]) + body + struct.pack('<H', crc)",
        "",
        "",
        "class FrameParser:",
        '    """Incremental stream parser that extracts verified (msg_id, payload) tuples from serial bytes."""',
        "",
        "    def __init__(self) -> None:",
        "        self._buf = bytearray()",
        "        self.crc_errors = 0",
        "",
        "    def feed(self, chunk: bytes) -> list[tuple[int, bytes]]:",
        "        self._buf.extend(chunk)",
        "        frames: list[tuple[int, bytes]] = []",
        "        while True:",
        "            idx = self._buf.find(bytes([USB_FRAME_SYNC0, USB_FRAME_SYNC1]))",
        "            if idx < 0:",
        "                if self._buf and self._buf[-1] == USB_FRAME_SYNC0:",
        "                    del self._buf[:-1]",
        "                else:",
        "                    self._buf.clear()",
        "                break",
        "            if idx > 0:",
        "                del self._buf[:idx]",
        "            if len(self._buf) < 4:",
        "                break",
        "            msg_id = self._buf[2]",
        "            length = self._buf[3]",
        "            if length > USB_MAX_PAYLOAD_SIZE:",
        "                self.crc_errors += 1",
        "                del self._buf[:2]",
        "                continue",
        "            total = 6 + length",
        "            if len(self._buf) < total:",
        "                break",
        "            body = bytes(self._buf[2 : 4 + length])",
        "            rx_crc = struct.unpack_from('<H', self._buf, 4 + length)[0]",
        "            if rx_crc == calc_crc16(body):",
        "                frames.append((msg_id, bytes(self._buf[4 : 4 + length])))",
        "                del self._buf[:total]",
        "            else:",
        "                self.crc_errors += 1",
        "                del self._buf[:2]",
        "        return frames",
        "",
    ]

    registry_entries: list[str] = []
    for msg in schema["messages"]:
        name = msg["name"]
        msg_id = parse_msg_id(msg["id"])
        fmt = "<" + "".join(TYPE_MAP[f["type"]][1] for f in msg["fields"])
        field_names = [f["name"] for f in msg["fields"]]
        lines.append("")
        lines.append("@dataclass")
        lines.append(f"class {name}:")
        lines.append(f'    """{msg.get("description", name)} ({msg["direction"]})."""')
        lines.append(f"    MSG_ID: ClassVar[int] = 0x{msg_id:02X}")
        lines.append(f"    STRUCT_FMT: ClassVar[str] = '{fmt}'")
        for f in msg["fields"]:
            py_type = TYPE_MAP[f["type"]][2]
            lines.append(f"    {f['name']}: {py_type}")
        lines.append("")
        args = ", ".join(f"self.{fn}" for fn in field_names)
        lines.append("    def pack(self) -> bytes:")
        lines.append(f"        return struct.pack(self.STRUCT_FMT, {args})")
        lines.append("")
        lines.append("    def to_frame(self) -> bytes:")
        lines.append("        return encode_frame(self.MSG_ID, self.pack())")
        lines.append("")
        lines.append("    @classmethod")
        lines.append(f"    def unpack(cls, payload: bytes) -> {name}:")
        lines.append("        return cls(*struct.unpack(cls.STRUCT_FMT, payload))")
        registry_entries.append(f"    0x{msg_id:02X}: {name},")

    lines.append("")
    lines.append("")
    lines.append("MESSAGE_TYPES: dict[int, type] = {")
    lines.extend(registry_entries)
    lines.append("}")
    lines.append("")
    lines.append("")
    lines.append("def decode_packet(msg_id: int, payload: bytes):")
    lines.append('    """Decode a (msg_id, payload) pair into its typed dataclass (or None if unknown)."""')
    lines.append("    cls = MESSAGE_TYPES.get(msg_id)")
    lines.append("    return cls.unpack(payload) if cls is not None else None")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    validate_schema(schema)
    C_OUT_PATH.write_text(generate_c_header(schema), encoding="utf-8")
    PY_OUT_PATH.write_text(generate_python_module(schema), encoding="utf-8")
    print(f"Generated {C_OUT_PATH.relative_to(ROOT)} and {PY_OUT_PATH.relative_to(ROOT)} ({len(schema['messages'])} messages)")


if __name__ == "__main__":
    main()
