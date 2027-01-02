"""AUTO-GENERATED from Protocol/usb_protocol.json by Tools/gen_usb_protocol.py.

Drop-in Python framing and typed message codec for Jetson Nano <-> STM32 USB CDC.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import ClassVar

USB_PROTOCOL_VERSION = 1
USB_FRAME_SYNC0 = 0xAA
USB_FRAME_SYNC1 = 0x55
USB_MAX_PAYLOAD_SIZE = 58


def calc_crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) matching USBCommsSystem.c."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(msg_id: int, payload: bytes) -> bytes:
    """Wrap a message ID and raw payload in the [0xAA][0x55][ID][LEN][PAYLOAD][CRC16_LE] wire frame."""
    if len(payload) > USB_MAX_PAYLOAD_SIZE:
        raise ValueError(f"Payload too large: {len(payload)} > {USB_MAX_PAYLOAD_SIZE}")
    body = bytes([msg_id & 0xFF, len(payload) & 0xFF]) + payload
    crc = calc_crc16(body)
    return bytes([USB_FRAME_SYNC0, USB_FRAME_SYNC1]) + body + struct.pack('<H', crc)


class FrameParser:
    """Incremental stream parser that extracts verified (msg_id, payload) tuples from serial bytes."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, chunk: bytes) -> list[tuple[int, bytes]]:
        self._buf.extend(chunk)
        frames: list[tuple[int, bytes]] = []
        while True:
            idx = self._buf.find(bytes([USB_FRAME_SYNC0, USB_FRAME_SYNC1]))
            if idx < 0:
                if self._buf and self._buf[-1] == USB_FRAME_SYNC0:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 4:
                break
            msg_id = self._buf[2]
            length = self._buf[3]
            if length > USB_MAX_PAYLOAD_SIZE:
                self.crc_errors += 1
                del self._buf[:2]
                continue
            total = 6 + length
            if len(self._buf) < total:
                break
            body = bytes(self._buf[2 : 4 + length])
            rx_crc = struct.unpack_from('<H', self._buf, 4 + length)[0]
            if rx_crc == calc_crc16(body):
                frames.append((msg_id, bytes(self._buf[4 : 4 + length])))
                del self._buf[:total]
            else:
                self.crc_errors += 1
                del self._buf[:2]
        return frames


@dataclass
class Heartbeat:
    """Bidirectional keepalive and schema version check. (both)."""
    MSG_ID: ClassVar[int] = 0x01
    STRUCT_FMT: ClassVar[str] = '<IHB'
    uptime_ms: int
    seq: int
    protocol_version: int

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.uptime_ms, self.seq, self.protocol_version)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> Heartbeat:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))

@dataclass
class ChassisTwist:
    """Chassis body-frame velocity command from Jetson. (jetson_to_rcu)."""
    MSG_ID: ClassVar[int] = 0x10
    STRUCT_FMT: ClassVar[str] = '<fff'
    vx: float
    vy: float
    omega: float

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.vx, self.vy, self.omega)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> ChassisTwist:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))

@dataclass
class ModuleDirect:
    """Direct single-module steering angle and wheel speed target. (jetson_to_rcu)."""
    MSG_ID: ClassVar[int] = 0x11
    STRUCT_FMT: ClassVar[str] = '<Bff'
    module_index: int
    angle_rad: float
    speed_rad_s: float

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.module_index, self.angle_rad, self.speed_rad_s)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> ModuleDirect:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))

@dataclass
class ModeArm:
    """Chassis control mode select, arm/disarm, and fault clear. (jetson_to_rcu)."""
    MSG_ID: ClassVar[int] = 0x12
    STRUCT_FMT: ClassVar[str] = '<BBB'
    mode: int
    arm: int
    clear_fault: int

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.mode, self.arm, self.clear_fault)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> ModeArm:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))

@dataclass
class ChassisStatus:
    """RCU mode, arm state, and safety monitor fault flags. (rcu_to_jetson)."""
    MSG_ID: ClassVar[int] = 0x20
    STRUCT_FMT: ClassVar[str] = '<BBBBBBB'
    mode: int
    armed: int
    faulted: int
    estop_tripped: int
    cmd_timed_out: int
    mod1_faulted: int
    mod2_faulted: int

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.mode, self.armed, self.faulted, self.estop_tripped, self.cmd_timed_out, self.mod1_faulted, self.mod2_faulted)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> ChassisStatus:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))

@dataclass
class Odometry:
    """Measured steering angles and wheel angular speeds for both modules. (rcu_to_jetson)."""
    MSG_ID: ClassVar[int] = 0x21
    STRUCT_FMT: ClassVar[str] = '<ffff'
    m1_angle: float
    m1_speed: float
    m2_angle: float
    m2_speed: float

    def pack(self) -> bytes:
        return struct.pack(self.STRUCT_FMT, self.m1_angle, self.m1_speed, self.m2_angle, self.m2_speed)

    def to_frame(self) -> bytes:
        return encode_frame(self.MSG_ID, self.pack())

    @classmethod
    def unpack(cls, payload: bytes) -> Odometry:
        return cls(*struct.unpack(cls.STRUCT_FMT, payload))


MESSAGE_TYPES: dict[int, type] = {
    0x01: Heartbeat,
    0x10: ChassisTwist,
    0x11: ModuleDirect,
    0x12: ModeArm,
    0x20: ChassisStatus,
    0x21: Odometry,
}


def decode_packet(msg_id: int, payload: bytes):
    """Decode a (msg_id, payload) pair into its typed dataclass (or None if unknown)."""
    cls = MESSAGE_TYPES.get(msg_id)
    return cls.unpack(payload) if cls is not None else None
