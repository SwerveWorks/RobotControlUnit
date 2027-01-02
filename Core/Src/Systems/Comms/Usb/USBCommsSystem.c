#include "../../../../Inc/Systems/Comms/Usb/USBCommsSystem.h"
#include "../../../../Inc/Utils/Common.h"
#include "../../../../Inc/Utils/MessageFormat.h"
#include <string.h>

#ifndef TEST_MODE
#include "../../../../../USB_DEVICE/App/usbd_cdc_if.h"
#endif

extern uint32_t HAL_GetTick(void);

// Global active USB CDC comms instance for CDC_Receive_FS() ISR routing
static USBCommsSystem* active_usb_system = NULL;

// Default hardware transmit wrapper (calls CubeMX USB CDC Virtual COM Port)
static int defaultUsbTransmit(const uint8_t* data, uint16_t len) {
#ifndef TEST_MODE
    return (CDC_Transmit_FS((uint8_t*)data, len) == USBD_OK) ? 0 : -1;
#else
    (void)data;
    (void)len;
    return -1;
#endif
}

static uint16_t crc16UpdateByte(uint16_t crc, uint8_t byte) {
    crc ^= (uint16_t)byte << 8;
    for (int i = 0; i < 8; i++) {
        if (crc & 0x8000u) {
            crc = (uint16_t)((crc << 1) ^ 0x1021u);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t usbCalcCrc16(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (uint16_t i = 0; i < len; i++) {
        crc = crc16UpdateByte(crc, data[i]);
    }
    return crc;
}

static void dispatchUSBPacket(USBCommsSystem* usb_comms, const USB_Packet* packet) {
    usb_comms->packets_received++;
    usb_comms->last_rx_tick = HAL_GetTick();

    for (uint8_t i = 0; i < usb_comms->subscriber_count; i++) {
        USB_Subscriber* sub = &usb_comms->subscribers[i];
        if (sub->msg_id == packet->msg_id || sub->msg_id == (uint8_t)USB_MSG_WILDCARD) {
            sub->handler(sub->system, packet);
        }
    }
}

static void feedParserByte(USBCommsSystem* usb_comms, uint8_t byte) {
    switch (usb_comms->parse_state) {
        case USB_PARSE_SYNC0:
            if (byte == USB_FRAME_SYNC0) {
                usb_comms->parse_state = USB_PARSE_SYNC1;
            }
            break;

        case USB_PARSE_SYNC1:
            if (byte == USB_FRAME_SYNC1) {
                usb_comms->parse_state = USB_PARSE_MSG_ID;
            } else if (byte != USB_FRAME_SYNC0) {
                usb_comms->parse_state = USB_PARSE_SYNC0;
            }
            break;

        case USB_PARSE_MSG_ID:
            usb_comms->rx_packet.msg_id = byte;
            usb_comms->rx_crc_accum = crc16UpdateByte(0xFFFFu, byte);
            usb_comms->parse_state = USB_PARSE_LEN;
            break;

        case USB_PARSE_LEN:
            if (byte > USB_MAX_PAYLOAD_SIZE) {
                // Invalid length; resync immediately
                usb_comms->crc_errors++;
                usb_comms->parse_state = (byte == USB_FRAME_SYNC0) ? USB_PARSE_SYNC1 : USB_PARSE_SYNC0;
                break;
            }
            usb_comms->rx_packet.len = byte;
            usb_comms->rx_payload_idx = 0;
            usb_comms->rx_crc_accum = crc16UpdateByte(usb_comms->rx_crc_accum, byte);
            usb_comms->parse_state = (byte == 0u) ? USB_PARSE_CRC_LO : USB_PARSE_PAYLOAD;
            break;

        case USB_PARSE_PAYLOAD:
            usb_comms->rx_packet.payload[usb_comms->rx_payload_idx++] = byte;
            usb_comms->rx_crc_accum = crc16UpdateByte(usb_comms->rx_crc_accum, byte);
            if (usb_comms->rx_payload_idx >= usb_comms->rx_packet.len) {
                usb_comms->parse_state = USB_PARSE_CRC_LO;
            }
            break;

        case USB_PARSE_CRC_LO:
            usb_comms->rx_crc_lo = byte;
            usb_comms->parse_state = USB_PARSE_CRC_HI;
            break;

        case USB_PARSE_CRC_HI: {
            uint16_t received_crc = (uint16_t)usb_comms->rx_crc_lo | ((uint16_t)byte << 8);
            usb_comms->parse_state = USB_PARSE_SYNC0;
            if (received_crc == usb_comms->rx_crc_accum) {
                dispatchUSBPacket(usb_comms, &usb_comms->rx_packet);
            } else {
                usb_comms->crc_errors++;
            }
            break;
        }

        default:
            usb_comms->parse_state = USB_PARSE_SYNC0;
            break;
    }
}

int initUSBCommsSystem(USBCommsSystem* usb_comms, const char* name, int hz) {
    if (usb_comms == NULL || name == NULL || hz <= 0) {
        return _FAILURE;
    }

    memset(usb_comms, 0, sizeof(USBCommsSystem));
    initCommsSystem(&usb_comms->base, name, hz, USB_CDC);

    usb_comms->base.system.updateable.update = updateUSBCommsSystem;
    usb_comms->base.system.child = usb_comms;
    usb_comms->tx_fn = defaultUsbTransmit;
    usb_comms->parse_state = USB_PARSE_SYNC0;

    uint32_t rate_ms = 200u;
    char sig_name[32];
    snprintf(sig_name, sizeof(sig_name), "%s_RX", name);
    usb_comms->telem_rx_count = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_COUNT, rate_ms, 0.0f, 1e6f);
    snprintf(sig_name, sizeof(sig_name), "%s_TX", name);
    usb_comms->telem_tx_count = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_COUNT, rate_ms, 0.0f, 1e6f);
    snprintf(sig_name, sizeof(sig_name), "%s_CRC_ERR", name);
    usb_comms->telem_crc_errors = registerTelemetrySignal(sig_name, TELEMETRY_STATUS, UNIT_COUNT, rate_ms, 0.0f, 1e6f);

    active_usb_system = usb_comms;
    ENABLE(usb_comms->base.system);
    return _SUCCESS;
}

int registerUSBReceiver(USBCommsSystem* usb_comms, uint8_t msg_id,
                        void* system, USB_PacketHandler handler, SystemType system_type) {
    if (usb_comms == NULL || system == NULL || handler == NULL) {
        return _FAILURE;
    }

    if (usb_comms->subscriber_count >= MAX_USB_SUBSCRIBERS) {
        sendMessage("USB_COMMS", MSG_ERROR, "MaxSubscribers=%u", MAX_USB_SUBSCRIBERS);
        return _FAILURE;
    }

    // Prevent duplicate registration for the same (msg_id, system, handler) tuple
    for (uint8_t i = 0; i < usb_comms->subscriber_count; i++) {
        USB_Subscriber* existing = &usb_comms->subscribers[i];
        if (existing->msg_id == msg_id && existing->system == system && existing->handler == handler) {
            return _FAILURE;
        }
    }

    USB_Subscriber* sub = &usb_comms->subscribers[usb_comms->subscriber_count++];
    sub->msg_id = msg_id;
    sub->system = system;
    sub->handler = handler;
    sub->system_type = system_type;
    return _SUCCESS;
}

void usbSetTransmitFn(USBCommsSystem* usb_comms, USB_TransmitFn tx_fn) {
    if (usb_comms == NULL) {
        return;
    }
    usb_comms->tx_fn = (tx_fn != NULL) ? tx_fn : defaultUsbTransmit;
}

int encodeUSBPacket(uint8_t msg_id, const uint8_t* payload, uint8_t len,
                    uint8_t* out_buf, uint16_t out_cap) {
    if (out_buf == NULL || len > USB_MAX_PAYLOAD_SIZE) {
        return -1;
    }
    if (len > 0u && payload == NULL) {
        return -1;
    }

    uint16_t frame_len = (uint16_t)len + USB_FRAME_OVERHEAD;
    if (out_cap < frame_len) {
        return -1;
    }

    out_buf[0] = USB_FRAME_SYNC0;
    out_buf[1] = USB_FRAME_SYNC1;
    out_buf[2] = msg_id;
    out_buf[3] = len;
    if (len > 0u) {
        memcpy(&out_buf[4], payload, len);
    }

    uint16_t crc = usbCalcCrc16(&out_buf[2], (uint16_t)(2u + len));
    out_buf[4u + len] = (uint8_t)(crc & 0xFFu);
    out_buf[5u + len] = (uint8_t)((crc >> 8) & 0xFFu);
    return (int)frame_len;
}

int sendUSBPacket(USBCommsSystem* usb_comms, uint8_t msg_id,
                  const uint8_t* payload, uint8_t len) {
    if (usb_comms == NULL || usb_comms->tx_fn == NULL) {
        return _FAILURE;
    }

    int frame_len = encodeUSBPacket(msg_id, payload, len, usb_comms->tx_frame, sizeof(usb_comms->tx_frame));
    if (frame_len < 0) {
        return _FAILURE;
    }

    if (usb_comms->tx_fn(usb_comms->tx_frame, (uint16_t)frame_len) != 0) {
        return _FAILURE;
    }

    usb_comms->packets_sent++;
    return _SUCCESS;
}

int queueUSBBytes(USBCommsSystem* usb_comms, const uint8_t* data, uint32_t len) {
    if (usb_comms == NULL || data == NULL || len == 0u) {
        return 0;
    }

    int queued = 0;
    uint16_t tail = usb_comms->rx_tail;
    uint16_t head = usb_comms->rx_head;

    for (uint32_t i = 0; i < len; i++) {
        uint16_t next_tail = (uint16_t)((tail + 1u) & (USB_RX_RING_SIZE - 1u));
        if (next_tail == head) {
            usb_comms->bytes_dropped += (len - i);
            break;
        }
        usb_comms->rx_ring[tail] = data[i];
        tail = next_tail;
        queued++;
    }

    usb_comms->rx_tail = tail;
    return queued;
}

void system_USB_rx_callback(const uint8_t* data, uint32_t len) {
    if (active_usb_system == NULL) {
        return;
    }
    queueUSBBytes(active_usb_system, data, len);
}

int updateUSBCommsSystem(Updateable* updateable) {
    if (updateable == NULL) {
        return _FAILURE;
    }

    System* system = (System*)updateable->child;
    if (system == NULL) {
        return _FAILURE;
    }

    USBCommsSystem* usb_comms = (USBCommsSystem*)system->child;
    if (usb_comms == NULL) {
        return _FAILURE;
    }

    // Drain all bytes currently queued in the RX ring buffer (bounded to ring capacity per tick)
    uint16_t processed = 0;
    while (usb_comms->rx_head != usb_comms->rx_tail && processed < USB_RX_RING_SIZE) {
        uint8_t byte = usb_comms->rx_ring[usb_comms->rx_head];
        usb_comms->rx_head = (uint16_t)((usb_comms->rx_head + 1u) & (USB_RX_RING_SIZE - 1u));
        feedParserByte(usb_comms, byte);
        processed++;
    }

    sendTelemetryValue(usb_comms->telem_rx_count, (float)usb_comms->packets_received);
    sendTelemetryValue(usb_comms->telem_tx_count, (float)usb_comms->packets_sent);
    sendTelemetryValue(usb_comms->telem_crc_errors, (float)usb_comms->crc_errors);
    return _SUCCESS;
}
