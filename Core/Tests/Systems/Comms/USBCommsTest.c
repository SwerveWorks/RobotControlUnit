#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../../Inc/Systems/Comms/Usb/USBCommsSystem.h"
#include "../../../Inc/Systems/Comms/Usb/USBProtocol.h"
#include "../../../Inc/Utils/Common.h"
#include "../../../Inc/Utils/MessageFormat.h"
#include "../../../Inc/Utils/Telemetry.h"
#include "../../Test/test.h"

// Stub HAL tick and telemetry transport for TEST_MODE
static uint32_t g_fake_tick_ms = 0u;

uint32_t HAL_GetTick(void) {
    return g_fake_tick_ms;
}

void sendMessage(const char* sender, MessageType type, const char* format, ...) {
    (void)sender;
    (void)type;
    (void)format;
}

int sendMessageSync(const char* sender, MessageType type, const char* format, ...) {
    (void)sender;
    (void)type;
    (void)format;
    return 1;
}

static uint8_t g_usb_tx_capture[256];
static uint16_t g_usb_tx_len = 0u;

static int testUsbTxCapture(const uint8_t* data, uint16_t len) {
    if (g_usb_tx_len + len > sizeof(g_usb_tx_capture)) {
        return -1;
    }
    memcpy(&g_usb_tx_capture[g_usb_tx_len], data, len);
    g_usb_tx_len = (uint16_t)(g_usb_tx_len + len);
    return 0;
}

static int g_twist_calls = 0;
static USB_Packet g_last_twist_pkt;
static int g_hb_calls = 0;
static int g_wildcard_calls = 0;
static const float k_twist_vals[3] = {1.25f, -0.5f, 0.75f};
static const uint8_t k_noise[4] = {0x00, 0xAA, 0x99, 0xFF};

static void testTwistHandler(void* system, const USB_Packet* pkt) {
    (void)system;
    g_twist_calls++;
    g_last_twist_pkt = *pkt;
}

static void testHeartbeatHandler(void* system, const USB_Packet* pkt) {
    (void)system;
    (void)pkt;
    g_hb_calls++;
}

static void testWildcardHandler(void* system, const USB_Packet* pkt) {
    (void)system;
    (void)pkt;
    g_wildcard_calls++;
}

int main(void) {
    TEST(USBCommsFramingAndRouting, {
        initTelemetry();
        g_fake_tick_ms = 1000u;
        g_usb_tx_len = 0u;
        g_twist_calls = 0;
        g_hb_calls = 0;
        g_wildcard_calls = 0;

        USBCommsSystem usb;
        ASSERT_OK(initUSBCommsSystem(&usb, "USB_JETSON", 100) == _SUCCESS, "initUSBCommsSystem");
        usbSetTransmitFn(&usb, testUsbTxCapture);

        int dummy_chassis = 1;
        int dummy_hb = 2;
        int dummy_logger = 3;
        ASSERT_OK(registerUSBReceiver(&usb, USB_MSG_CHASSIS_TWIST, &dummy_chassis, testTwistHandler, CONTROLLER) == _SUCCESS, "register twist sub");
        ASSERT_OK(registerUSBReceiver(&usb, USB_MSG_HEARTBEAT, &dummy_hb, testHeartbeatHandler, EXTERNAL) == _SUCCESS, "register heartbeat sub");
        ASSERT_OK(registerUSBReceiver(&usb, USB_MSG_WILDCARD, &dummy_logger, testWildcardHandler, COMMS) == _SUCCESS, "register wildcard sub");

        // 1) Round-trip encode/send a 12-byte twist packet + 0-byte heartbeat
        ASSERT_OK(sendUSBPacket(&usb, USB_MSG_CHASSIS_TWIST, (const uint8_t*)k_twist_vals, sizeof(k_twist_vals)) == _SUCCESS, "send twist");
        ASSERT_OK(sendUSBPacket(&usb, USB_MSG_HEARTBEAT, NULL, 0u) == _SUCCESS, "send zero-len heartbeat");
        ASSERT_EQ(usb.packets_sent, 2, "packets_sent", "2");
        ASSERT_EQ(g_usb_tx_len, (uint16_t)(12u + USB_FRAME_OVERHEAD + USB_FRAME_OVERHEAD), "wire frame total len", "24");

        // 2) Inject leading noise (including stray 0xAA sync byte), then feed 1 byte per tick
        system_USB_rx_callback(k_noise, sizeof(k_noise));
        for (uint16_t i = 0; i < g_usb_tx_len; i++) {
            system_USB_rx_callback(&g_usb_tx_capture[i], 1u);
            ASSERT_OK(UPDATE(&usb.base.system.updateable) == _SUCCESS, "chunked update");
        }

        ASSERT_EQ(usb.packets_received, 2, "packets_received", "2");
        ASSERT_EQ(usb.crc_errors, 0, "crc_errors", "0");
        ASSERT_EQ(g_twist_calls, 1, "twist handler calls", "1");
        ASSERT_EQ(g_hb_calls, 1, "heartbeat handler calls", "1");
        ASSERT_EQ(g_wildcard_calls, 2, "wildcard handler calls", "2");
        ASSERT_EQ(g_last_twist_pkt.len, 12, "twist payload len", "12");

        float decoded[3];
        memcpy(decoded, g_last_twist_pkt.payload, sizeof(decoded));
        ASSERT_EQ(decoded[0], 1.25f, "decoded vx", "1.25");
        ASSERT_EQ(decoded[1], -0.5f, "decoded vy", "-0.5");
        ASSERT_EQ(decoded[2], 0.75f, "decoded omega", "0.75");

        // 3) Corrupt 1 payload byte -> rejected by CRC-16, followed by a valid packet that succeeds
        uint8_t bad_frame[USB_MAX_FRAME_SIZE];
        int bad_len = encodeUSBPacket(USB_MSG_CHASSIS_TWIST, (const uint8_t*)k_twist_vals, sizeof(k_twist_vals), bad_frame, sizeof(bad_frame));
        ASSERT_OK(bad_len > 0, "encode bad_frame");
        bad_frame[5] ^= 0xFFu;
        system_USB_rx_callback(bad_frame, (uint32_t)bad_len);
        system_USB_rx_callback(g_usb_tx_capture, (uint32_t)(12u + USB_FRAME_OVERHEAD));
        g_fake_tick_ms += 250u;
        ASSERT_OK(UPDATE(&usb.base.system.updateable) == _SUCCESS, "update after bad+good");

        ASSERT_EQ(usb.crc_errors, 1, "corrupted packet caught", "1");
        ASSERT_EQ(g_twist_calls, 2, "valid packet after corruption dispatched", "2");
        ASSERT_OK(usb.telem_rx_count != NULL && usb.telem_tx_count != NULL && usb.telem_crc_errors != NULL, "USB telemetry registered");
        ASSERT_EQ(usb.telem_rx_count->last_value, 3.0f, "telem RX count", "3");
        ASSERT_EQ(usb.telem_crc_errors->last_value, 1.0f, "telem CRC errors", "1");
    });

    TEST(USBProtocolCodegen, {
        initTelemetry();
        g_usb_tx_len = 0u;
        g_twist_calls = 0;

        USBCommsSystem usb;
        ASSERT_OK(initUSBCommsSystem(&usb, "USB_PROTO", 100) == _SUCCESS, "init usb");
        usbSetTransmitFn(&usb, testUsbTxCapture);

        int dummy = 1;
        ASSERT_OK(registerUSBReceiver(&usb, USB_PROTO_ID_CHASSISTWIST, &dummy, testTwistHandler, CONTROLLER) == _SUCCESS, "register twist");

        USB_ChassisTwistMsg tx_twist;
        tx_twist.vx = 1.25f;
        tx_twist.vy = -0.5f;
        tx_twist.omega = 0.75f;
        ASSERT_OK(usbSendChassisTwist(&usb, &tx_twist) == _SUCCESS, "usbSendChassisTwist");
        ASSERT_EQ(g_usb_tx_len, (uint16_t)(sizeof(USB_ChassisTwistMsg) + USB_FRAME_OVERHEAD), "twist wire len", "18");

        system_USB_rx_callback(g_usb_tx_capture, g_usb_tx_len);
        ASSERT_OK(UPDATE(&usb.base.system.updateable) == _SUCCESS, "update decodes generated frame");
        ASSERT_EQ(g_twist_calls, 1, "twist callback fired", "1");

        USB_ChassisTwistMsg rx_twist;
        ASSERT_OK(usbDecodeChassisTwist(&g_last_twist_pkt, &rx_twist) == _SUCCESS, "usbDecodeChassisTwist");
        ASSERT_EQ(rx_twist.vx, 1.25f, "rx vx", "1.25");
        ASSERT_EQ(rx_twist.vy, -0.5f, "rx vy", "-0.5");
        ASSERT_EQ(rx_twist.omega, 0.75f, "rx omega", "0.75");

        // Wrong decoder must fail cleanly
        USB_OdometryMsg wrong_odom;
        ASSERT_OK(usbDecodeOdometry(&g_last_twist_pkt, &wrong_odom) == _FAILURE, "wrong decoder rejects packet");
    });

    return 0;
}
