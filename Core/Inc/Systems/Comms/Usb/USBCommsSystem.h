#ifndef SWERVEWORKS_USB_COMMS_SYSTEM_H
#define SWERVEWORKS_USB_COMMS_SYSTEM_H

#include <stdint.h>
#include <stdbool.h>
#include "../../CommsSystem.h"
#include "../../../Utils/Telemetry.h"

// Wire frame constants: [0xAA][0x55][MSG_ID][LEN][PAYLOAD...][CRC16_LO][CRC16_HI]
#define USB_FRAME_SYNC0          0xAAu
#define USB_FRAME_SYNC1          0x55u
#define USB_FRAME_HEADER_SIZE    4u
#define USB_FRAME_CRC_SIZE       2u
#define USB_FRAME_OVERHEAD       (USB_FRAME_HEADER_SIZE + USB_FRAME_CRC_SIZE)

// 58-byte max payload keeps total frame <= 64 bytes (single USB Full-Speed bulk packet)
#define USB_MAX_PAYLOAD_SIZE     58u
#define USB_MAX_FRAME_SIZE       (USB_FRAME_OVERHEAD + USB_MAX_PAYLOAD_SIZE)

// ISR -> scheduler byte ring buffer (must be power of 2)
#define USB_RX_RING_SIZE         512u
#define MAX_USB_SUBSCRIBERS      16u

// Standard SwerveWorks USB CDC packet IDs (Jetson <-> RCU)
typedef enum {
    USB_MSG_HEARTBEAT      = 0x01, // Bidirectional keepalive
    USB_MSG_CHASSIS_TWIST  = 0x10, // Jetson -> RCU: vx, vy, omega
    USB_MSG_MODULE_DIRECT  = 0x11, // Jetson -> RCU: direct module angle/speed targets
    USB_MSG_MODE_ARM       = 0x12, // Jetson -> RCU: mode select / arm / disarm / clear fault
    USB_MSG_CHASSIS_STATUS = 0x20, // RCU -> Jetson: mode, armed, fault flags
    USB_MSG_ODOMETRY       = 0x21, // RCU -> Jetson: module angles and wheel speeds
    USB_MSG_WILDCARD       = 0xFF  // Subscriber wildcard: matches every valid packet ID
} USB_MessageId;

// Decoded USB CDC packet delivered to subscribers
typedef struct {
    uint8_t msg_id;
    uint8_t len;
    uint8_t payload[USB_MAX_PAYLOAD_SIZE];
} USB_Packet;

// Forward declaration
typedef struct USBCommsSystem USBCommsSystem;

// Subscriber callback invoked when a matching packet passes CRC verification
typedef void (*USB_PacketHandler)(void* system, const USB_Packet* packet);

// Pluggable low-level byte transmit backend (defaults to CDC_Transmit_FS on hardware)
typedef int (*USB_TransmitFn)(const uint8_t* data, uint16_t len);

// Registered subscriber for a specific USB message ID (or USB_MSG_WILDCARD)
typedef struct {
    uint8_t msg_id;
    void* system;
    USB_PacketHandler handler;
    SystemType system_type;
} USB_Subscriber;

// Streaming frame parser states
typedef enum {
    USB_PARSE_SYNC0 = 0,
    USB_PARSE_SYNC1,
    USB_PARSE_MSG_ID,
    USB_PARSE_LEN,
    USB_PARSE_PAYLOAD,
    USB_PARSE_CRC_LO,
    USB_PARSE_CRC_HI
} USB_ParseState;

// USB CDC Communications System (inherits Updateable -> System -> CommsSystem)
struct USBCommsSystem {
    CommsSystem base;                              // Must be first member

    // Subscriber management
    USB_Subscriber subscribers[MAX_USB_SUBSCRIBERS];
    uint8_t subscriber_count;

    // Link statistics
    uint32_t packets_received;
    uint32_t packets_sent;
    uint32_t bytes_dropped;
    uint32_t crc_errors;
    uint32_t last_rx_tick;

    // ISR -> scheduler byte ring buffer
    uint8_t rx_ring[USB_RX_RING_SIZE];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;

    // Incremental packet reassembly state
    USB_ParseState parse_state;
    USB_Packet rx_packet;
    uint8_t rx_payload_idx;
    uint16_t rx_crc_accum;
    uint8_t rx_crc_lo;

    // Hardware/test TX backend and persistent TX frame buffer (USB IN transfer is async)
    uint8_t tx_frame[USB_MAX_FRAME_SIZE];
    USB_TransmitFn tx_fn;

    // Telemetry handles
    TelemetrySignal* telem_rx_count;
    TelemetrySignal* telem_tx_count;
    TelemetrySignal* telem_crc_errors;
};

/**
 * @brief Initializes a USB CDC communications system and registers it as the active USB link.
 *
 * @param usb_comms Pointer to the USBCommsSystem structure to initialize.
 * @param name      Human-readable system name.
 * @param hz        Scheduler update frequency in Hertz.
 * @return int      _SUCCESS (0) on success, _FAILURE (1) on invalid arguments.
 */
int initUSBCommsSystem(USBCommsSystem* usb_comms, const char* name, int hz);

/**
 * @brief Registers a subscriber callback for incoming USB packets with a matching message ID.
 *
 * @param usb_comms   Pointer to the initialized USBCommsSystem.
 * @param msg_id      Message ID to subscribe to (or USB_MSG_WILDCARD for all packets).
 * @param system      Pointer to the subscriber system passed back to the handler.
 * @param handler     Callback invoked when a matching packet is decoded.
 * @param system_type SystemType of the subscriber for diagnostics.
 * @return int        _SUCCESS (0) on success, _FAILURE (1) if invalid or full.
 */
int registerUSBReceiver(USBCommsSystem* usb_comms, uint8_t msg_id,
                        void* system, USB_PacketHandler handler, SystemType system_type);

/**
 * @brief Overrides the low-level byte transmit function (e.g., for TEST_MODE capture/loopback).
 *
 * @param usb_comms Pointer to the USBCommsSystem.
 * @param tx_fn     Transmit function returning 0 on success, non-zero on failure.
 */
void usbSetTransmitFn(USBCommsSystem* usb_comms, USB_TransmitFn tx_fn);

/**
 * @brief Computes CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over a byte buffer.
 *
 * @param data Pointer to the input bytes.
 * @param len  Number of bytes to process.
 * @return uint16_t Computed 16-bit CRC value.
 */
uint16_t usbCalcCrc16(const uint8_t* data, uint16_t len);

/**
 * @brief Encodes a message ID and payload into a framed wire packet with sync header and CRC-16.
 *
 * @param msg_id  Message ID byte.
 * @param payload Pointer to payload bytes (may be NULL when len == 0).
 * @param len     Payload length in bytes (0..USB_MAX_PAYLOAD_SIZE).
 * @param out_buf Destination buffer for the encoded wire frame.
 * @param out_cap Capacity of out_buf in bytes (must be >= len + USB_FRAME_OVERHEAD).
 * @return int    Encoded frame length in bytes, or -1 on invalid arguments.
 */
int encodeUSBPacket(uint8_t msg_id, const uint8_t* payload, uint8_t len,
                    uint8_t* out_buf, uint16_t out_cap);

/**
 * @brief Frames and transmits a USB packet over the active TX backend.
 *
 * @param usb_comms Pointer to the USBCommsSystem.
 * @param msg_id    Message ID byte.
 * @param payload   Pointer to payload bytes (may be NULL when len == 0).
 * @param len       Payload length in bytes (0..USB_MAX_PAYLOAD_SIZE).
 * @return int      _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
int sendUSBPacket(USBCommsSystem* usb_comms, uint8_t msg_id,
                  const uint8_t* payload, uint8_t len);

/**
 * @brief Pushes raw incoming USB bytes into the RX ring buffer (ISR-safe).
 *
 * @param usb_comms Pointer to the USBCommsSystem.
 * @param data      Pointer to received bytes.
 * @param len       Number of bytes received.
 * @return int      Number of bytes queued (dropped bytes increment bytes_dropped).
 */
int queueUSBBytes(USBCommsSystem* usb_comms, const uint8_t* data, uint32_t len);

/**
 * @brief Global ISR entry point to call from CubeMX CDC_Receive_FS() in usbd_cdc_if.c.
 *
 * @param data Pointer to the USB CDC receive buffer.
 * @param len  Number of bytes received in this USB transfer.
 */
void system_USB_rx_callback(const uint8_t* data, uint32_t len);

/**
 * @brief Scheduler update callback that drains the RX ring buffer, verifies CRCs, and routes packets.
 *
 * @param updateable Pointer to the base Updateable (embedded in USBCommsSystem).
 * @return int       _SUCCESS (0) on success, _FAILURE (1) on invalid pointer.
 */
int updateUSBCommsSystem(Updateable* updateable);

#endif // SWERVEWORKS_USB_COMMS_SYSTEM_H
