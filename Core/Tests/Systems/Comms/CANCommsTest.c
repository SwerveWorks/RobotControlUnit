#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../../Inc/Systems/Comms/Can/CANCommsSystem.h"
#include "../../../Inc/Utils/Common.h"
#include "../../../Inc/Utils/MessageFormat.h"
#include "../../../Inc/Utils/Telemetry.h"
#include "../../Test/test.h"

// Stub HAL tick and telemetry transport for TEST_MODE
static uint32_t g_fake_tick_ms = 0u;
static int g_can_tx_msg_count = 0;

uint32_t HAL_GetTick(void) {
    return g_fake_tick_ms;
}

void sendMessage(const char* sender, MessageType type, const char* format, ...) {
    (void)sender;
    (void)format;
    if (type == MSG_CAN_TX) {
        g_can_tx_msg_count++;
    }
}

int sendMessageSync(const char* sender, MessageType type, const char* format, ...) {
    (void)sender;
    (void)type;
    (void)format;
    return 1;
}

static int g_can_sub_calls = 0;
static uint32_t g_can_last_id = 0u;
static uint32_t g_can_last_ide = 0u;
static uint8_t g_can_last_data[8];

static const char* k_sample_dbc =
    "BO_ 256 BMS_Status: 8 BMS\r\n"
    " SG_ Pack_State : 0|8@0+ (1,0) [0|255] \"cnt\" RCU\r\n"
    "BO_ 74565 EXT_Node: 4 EXT\r\n"
    " SG_ Ext_Code : 0|8@0+ (1,0) [0|255] \"cnt\" RCU\r\n";

static uint8_t k_std_payload[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
static uint8_t k_ext_payload[8] = {0xAB, 0xCD, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static uint8_t k_tx_payload[4] = {0xDE, 0xAD, 0xBE, 0xEF};

static void testCanHandler(void* system, CAN_Message* message) {
    (void)system;
    g_can_sub_calls++;
    g_can_last_ide = message->header.IDE;
    g_can_last_id = (message->header.IDE == CAN_ID_EXT)
                        ? message->header.ExtId
                        : message->header.StdId;
    memcpy(g_can_last_data, message->data, 8);
}

int main(void) {
    TEST(CANCommsFixes, {
        initTelemetry();
        g_can_tx_msg_count = 0;
        g_can_sub_calls = 0;
        g_can_last_id = 0u;
        g_can_last_ide = 0u;

        CANCommsSystem can1;
        ASSERT_OK(initCANCommsSystem(&can1, "CAN1", 100, CAN_1) == 0, "initCANCommsSystem");
        ASSERT_OK(loadCANDatabase(&can1, (const unsigned char*)k_sample_dbc) == 0, "loadCANDatabase in TEST_MODE");
        ASSERT_EQ(can1.message_list->num_messages, 2, "parsed DBC messages", "2");

        int dummy_sys = 42;
        ASSERT_OK(registerCANReceiver(&can1, "RCU", &dummy_sys, testCanHandler, CONTROLLER) == 0, "register RCU subscriber");

        // 1) Standard 11-bit RX frame
        CAN_RxHeaderTypeDef rx_std;
        memset(&rx_std, 0, sizeof(rx_std));
        rx_std.StdId = 0x100u;
        rx_std.IDE = CAN_ID_STD;
        rx_std.DLC = 8u;
        ASSERT_OK(queueCANMessage(&can1, &rx_std, k_std_payload, CAN_1) == 0, "queue std RX");

        // 2) Extended 29-bit RX frame
        CAN_RxHeaderTypeDef rx_ext;
        memset(&rx_ext, 0, sizeof(rx_ext));
        rx_ext.ExtId = 0x12345u;
        rx_ext.IDE = CAN_ID_EXT;
        rx_ext.DLC = 4u;
        ASSERT_OK(queueCANMessage(&can1, &rx_ext, k_ext_payload, CAN_1) == 0, "queue ext RX");

        // 3) Outbound TX increments messages_sent once and defers MSG_CAN_TX until UPDATE()
        ASSERT_OK(sendCANMessage(&can1, 0x200u, k_tx_payload, 4u) == 0, "sendCANMessage");
        ASSERT_EQ(can1.messages_sent, 1, "messages_sent", "1");
        ASSERT_EQ(g_can_tx_msg_count, 0, "deferred TX telemetry before update", "0");

        ASSERT_OK(UPDATE(&can1.base.system.updateable) == 0, "CAN update");
        ASSERT_EQ(can1.messages_received, 2, "messages_received (no double count)", "2");
        ASSERT_EQ(g_can_sub_calls, 2, "subscriber calls", "2");
        ASSERT_EQ(g_can_last_ide, CAN_ID_EXT, "extended IDE preserved", "CAN_ID_EXT");
        ASSERT_EQ(g_can_last_id, 0x12345u, "extended 29-bit ExtId preserved", "0x12345");
        ASSERT_EQ(g_can_last_data[0], 0xAB, "extended payload byte 0", "0xAB");
        ASSERT_EQ(g_can_tx_msg_count, 1, "deferred TX telemetry emitted", "1");
        ASSERT_EQ(can1.messages_sent, 1, "messages_sent unchanged after drain", "1");
    });

    return 0;
}
