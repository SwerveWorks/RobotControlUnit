// AUTO-GENERATED from Protocol/usb_protocol.json by Tools/gen_usb_protocol.py.
// Do not edit by hand; update usb_protocol.json and re-run gen_usb_protocol.py.

#ifndef SWERVEWORKS_USB_PROTOCOL_H
#define SWERVEWORKS_USB_PROTOCOL_H

#include <stdint.h>
#include <string.h>
#include "USBCommsSystem.h"
#include "../../../Utils/Common.h"

#define USB_PROTOCOL_VERSION 1u

// Heartbeat (ID 0x01, 7 bytes, both): Bidirectional keepalive and schema version check.
#define USB_PROTO_ID_HEARTBEAT 0x01u
typedef struct __attribute__((packed)) {
    uint32_t uptime_ms; // [ms]
    uint16_t seq; // [cnt]
    uint8_t protocol_version; // [ver]
} USB_HeartbeatMsg;
_Static_assert(sizeof(USB_HeartbeatMsg) == 7u, "USB_HeartbeatMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_HeartbeatMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_HeartbeatMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeHeartbeat(const USB_Packet* pkt, USB_HeartbeatMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_HEARTBEAT || pkt->len != sizeof(USB_HeartbeatMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_HeartbeatMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_HeartbeatMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_HeartbeatMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendHeartbeat(USBCommsSystem* usb, const USB_HeartbeatMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_HEARTBEAT, (const uint8_t*)msg, (uint8_t)sizeof(USB_HeartbeatMsg));
}

// ChassisTwist (ID 0x10, 12 bytes, jetson_to_rcu): Chassis body-frame velocity command from Jetson.
#define USB_PROTO_ID_CHASSISTWIST 0x10u
typedef struct __attribute__((packed)) {
    float vx; // [m/s]
    float vy; // [m/s]
    float omega; // [rad/s]
} USB_ChassisTwistMsg;
_Static_assert(sizeof(USB_ChassisTwistMsg) == 12u, "USB_ChassisTwistMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_ChassisTwistMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_ChassisTwistMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeChassisTwist(const USB_Packet* pkt, USB_ChassisTwistMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_CHASSISTWIST || pkt->len != sizeof(USB_ChassisTwistMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_ChassisTwistMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_ChassisTwistMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_ChassisTwistMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendChassisTwist(USBCommsSystem* usb, const USB_ChassisTwistMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_CHASSISTWIST, (const uint8_t*)msg, (uint8_t)sizeof(USB_ChassisTwistMsg));
}

// ModuleDirect (ID 0x11, 9 bytes, jetson_to_rcu): Direct single-module steering angle and wheel speed target.
#define USB_PROTO_ID_MODULEDIRECT 0x11u
typedef struct __attribute__((packed)) {
    uint8_t module_index; // [idx]
    float angle_rad; // [rad]
    float speed_rad_s; // [rad/s]
} USB_ModuleDirectMsg;
_Static_assert(sizeof(USB_ModuleDirectMsg) == 9u, "USB_ModuleDirectMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_ModuleDirectMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_ModuleDirectMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeModuleDirect(const USB_Packet* pkt, USB_ModuleDirectMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_MODULEDIRECT || pkt->len != sizeof(USB_ModuleDirectMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_ModuleDirectMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_ModuleDirectMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_ModuleDirectMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendModuleDirect(USBCommsSystem* usb, const USB_ModuleDirectMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_MODULEDIRECT, (const uint8_t*)msg, (uint8_t)sizeof(USB_ModuleDirectMsg));
}

// ModeArm (ID 0x12, 3 bytes, jetson_to_rcu): Chassis control mode select, arm/disarm, and fault clear.
#define USB_PROTO_ID_MODEARM 0x12u
typedef struct __attribute__((packed)) {
    uint8_t mode; // [enum]
    uint8_t arm; // [bool]
    uint8_t clear_fault; // [bool]
} USB_ModeArmMsg;
_Static_assert(sizeof(USB_ModeArmMsg) == 3u, "USB_ModeArmMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_ModeArmMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_ModeArmMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeModeArm(const USB_Packet* pkt, USB_ModeArmMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_MODEARM || pkt->len != sizeof(USB_ModeArmMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_ModeArmMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_ModeArmMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_ModeArmMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendModeArm(USBCommsSystem* usb, const USB_ModeArmMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_MODEARM, (const uint8_t*)msg, (uint8_t)sizeof(USB_ModeArmMsg));
}

// ChassisStatus (ID 0x20, 7 bytes, rcu_to_jetson): RCU mode, arm state, and safety monitor fault flags.
#define USB_PROTO_ID_CHASSISSTATUS 0x20u
typedef struct __attribute__((packed)) {
    uint8_t mode; // [enum]
    uint8_t armed; // [bool]
    uint8_t faulted; // [bool]
    uint8_t estop_tripped; // [bool]
    uint8_t cmd_timed_out; // [bool]
    uint8_t mod1_faulted; // [bool]
    uint8_t mod2_faulted; // [bool]
} USB_ChassisStatusMsg;
_Static_assert(sizeof(USB_ChassisStatusMsg) == 7u, "USB_ChassisStatusMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_ChassisStatusMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_ChassisStatusMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeChassisStatus(const USB_Packet* pkt, USB_ChassisStatusMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_CHASSISSTATUS || pkt->len != sizeof(USB_ChassisStatusMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_ChassisStatusMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_ChassisStatusMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_ChassisStatusMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendChassisStatus(USBCommsSystem* usb, const USB_ChassisStatusMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_CHASSISSTATUS, (const uint8_t*)msg, (uint8_t)sizeof(USB_ChassisStatusMsg));
}

// Odometry (ID 0x21, 16 bytes, rcu_to_jetson): Measured steering angles and wheel angular speeds for both modules.
#define USB_PROTO_ID_ODOMETRY 0x21u
typedef struct __attribute__((packed)) {
    float m1_angle; // [rad]
    float m1_speed; // [rad/s]
    float m2_angle; // [rad]
    float m2_speed; // [rad/s]
} USB_OdometryMsg;
_Static_assert(sizeof(USB_OdometryMsg) == 16u, "USB_OdometryMsg size mismatch");

/**
 * @brief Decodes a received USB_Packet into a USB_OdometryMsg struct.
 *
 * @param pkt Pointer to the received USB_Packet.
 * @param out Pointer to the destination USB_OdometryMsg.
 * @return int _SUCCESS (0) on match, _FAILURE (1) on ID/length mismatch.
 */
static inline int usbDecodeOdometry(const USB_Packet* pkt, USB_OdometryMsg* out) {
    if (pkt == NULL || out == NULL || pkt->msg_id != USB_PROTO_ID_ODOMETRY || pkt->len != sizeof(USB_OdometryMsg)) {
        return _FAILURE;
    }
    memcpy(out, pkt->payload, sizeof(USB_OdometryMsg));
    return _SUCCESS;
}

/**
 * @brief Encodes and transmits a USB_OdometryMsg packet over USB CDC.
 *
 * @param usb Pointer to the initialized USBCommsSystem.
 * @param msg Pointer to the USB_OdometryMsg payload to send.
 * @return int _SUCCESS (0) on success, _FAILURE (1) on error or TX busy.
 */
static inline int usbSendOdometry(USBCommsSystem* usb, const USB_OdometryMsg* msg) {
    if (usb == NULL || msg == NULL) {
        return _FAILURE;
    }
    return sendUSBPacket(usb, USB_PROTO_ID_ODOMETRY, (const uint8_t*)msg, (uint8_t)sizeof(USB_OdometryMsg));
}

#endif // SWERVEWORKS_USB_PROTOCOL_H
