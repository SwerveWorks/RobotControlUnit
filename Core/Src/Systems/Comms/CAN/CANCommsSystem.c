#ifndef TEST_MODE
#include "stm32f7xx_it.h"
#include "stm32f7xx_hal.h"
#endif

#include "../../../../Inc/Systems/Comms/Can/CANCommsSystem.h"
#include "../../../../Inc/Utils/MessageFormat.h"
#include <string.h>
#include <stdio.h>

// Forward declare internal helpers
void processCANQueue(CANCommsSystem* can_comms);
static void processCANTxEvents(CANCommsSystem* can_comms);

// Forward declare the callback that replaces receive_CAN_message
void system_CAN_message_callback(CAN_RxHeaderTypeDef* RxHeader, uint8_t* RxData, CANBus bus);

// Global pointer to active CAN comms systems (one per bus)
static CANCommsSystem* active_can_systems[MAX_BUS] = {NULL, NULL};

int initCANCommsSystem(CANCommsSystem* can_comms, const char* name, int hz, CANBus bus) {
    if (!can_comms || bus >= MAX_BUS) {
        return -1;
    }
    
    // Initialize base CommsSystem  
    initCommsSystem(&can_comms->base, name, hz, CAN);
    
    // Set our update function and enable
    can_comms->base.system.updateable.update = updateCANCommsSystem;
    can_comms->base.system.updateable.enabled = ENABLED;
    can_comms->base.system.child = can_comms;
    
    // Initialize CAN specific fields
    can_comms->bus = bus;
    can_comms->message_list = &can_messages[bus];
    can_comms->subscriber_count = 0;
    
    // Clear statistics
    can_comms->messages_received = 0;
    can_comms->messages_sent = 0;
    can_comms->messages_dropped = 0;
    
    // Initialize message queues
    can_comms->queue_head = 0;
    can_comms->queue_tail = 0;
    can_comms->tx_event_head = 0;
    can_comms->tx_event_tail = 0;
    
    // Initialize the underlying CAN bus
    if (init_CANBus(bus) != 0) {
        return -1;
    }
    
    // Register this system globally for callback routing
    active_can_systems[bus] = can_comms;
    
    // Enable the system
    ENABLE(can_comms->base.system);
    
    return 0;
}

int loadCANDatabase(CANCommsSystem* can_comms, const unsigned char* dbc_data) {
    if (!can_comms || !dbc_data) {
        return -1;
    }
    
    return load_dbc_file(can_comms->bus, dbc_data);
}

int registerCANReceiver(CANCommsSystem* can_comms, const char* receiver_name, 
                       void* system, CAN_MessageHandler handler, SystemType system_type) {
    if (!can_comms || !receiver_name || !system || !handler) {
        return -1;
    }
    
    // Check if we have space
    if (can_comms->subscriber_count >= MAX_CAN_SUBSCRIBERS) {
        sendMessage("CAN_COMMS", MSG_ERROR, "MaxSubscribers=%d", MAX_CAN_SUBSCRIBERS);
        return -1;
    }
    
    // Check if already registered
    for (int i = 0; i < can_comms->subscriber_count; i++) {
        if (strcmp(can_comms->subscribers[i].receiver_name, receiver_name) == 0) {
            sendMessage("CAN_COMMS", MSG_WARNING, "ReceiverAlreadyRegistered=%s", receiver_name);
            return -1;
        }
    }
    
    // Add new subscriber
    CAN_Subscriber* sub = &can_comms->subscribers[can_comms->subscriber_count];
    strncpy(sub->receiver_name, receiver_name, MAX_NODE_NAME_LENGTH - 1);
    sub->receiver_name[MAX_NODE_NAME_LENGTH - 1] = '\0';
    sub->system = system;
    sub->handler = handler;
    sub->system_type = system_type;
    
    can_comms->subscriber_count++;
    
    sendMessage("CAN_COMMS", MSG_DEBUG, "RegisteredReceiver=%s;Type=%d", receiver_name, system_type);
    return 0;
}



int sendCANMessage(CANCommsSystem* can_comms, uint32_t id, uint8_t* data, uint8_t len) {
    if (!can_comms || !data || len > 8) {
        return -1;
    }
    
    int result = send_CAN_message(can_comms->bus, CAN_2A, id, data, len);
    
    if (result == 0) {
        can_comms->messages_sent++;
        notifyCANTxEvent(can_comms->bus, id, len, data);
    }
    
    return result;
}

void processCANMessage(CANCommsSystem* can_comms, CAN_Message* message) {
    if (!can_comms || !message) {
        return;
    }
    
    can_comms->messages_received++;
    
    // Send telemetry for the received message (even if template is NULL)
    char data_hex[17];
    for (int i = 0; i < message->header.DLC && i < 8; i++) {
        sprintf(&data_hex[i*2], "%02X", message->data[i]);
    }
    data_hex[message->header.DLC * 2] = '\0';
    
    // Use template name if available, otherwise "UNKNOWN"
    const char* msg_name = message->template ? message->template->name : "UNKNOWN";
    uint32_t msg_id = (message->header.IDE == CAN_ID_EXT)
                          ? message->header.ExtId
                          : message->header.StdId;
    
    sendMessage("CAN", MSG_CAN_RX, "ID:0x%lX;DLC:%lu;Data:%s;Msg:%s", 
                (unsigned long)msg_id, (unsigned long)message->header.DLC, data_hex, msg_name);
    
    // Only route to subscribers if we have a valid template
    if (!message->template) {
        sendMessage("CAN_COMMS", MSG_WARNING, "UnknownMessageID=0x%lX", (unsigned long)msg_id);
        return;
    }

    // Route message to subscribers - find any subscriber that matches any signal receiver
    for (int sub_idx = 0; sub_idx < can_comms->subscriber_count; sub_idx++) {
        CAN_Subscriber* subscriber = &can_comms->subscribers[sub_idx];
        
        // Check if this subscriber matches any signal receiver for this message
        for (int sig_idx = 0; sig_idx < message->template->signal_count; sig_idx++) {
            CAN_Signal_Template* sig_template = &message->template->signals[sig_idx];
            
            if (strcmp(subscriber->receiver_name, sig_template->reciever) == 0) {
                // Call the subscriber's handler once per message
                subscriber->handler(subscriber->system, message);
                
                sendMessage("CAN_COMMS", MSG_DEBUG, "RoutedMsg=%s;To=%s", 
                           message->template->name, subscriber->receiver_name);
                break; // Found match, don't check other signals for this subscriber
            }
        }
    }
}

int updateCANCommsSystem(Updateable* updateable) {
    // TEMPORARY: Comment out all processing to test scheduler overflow
    if (!updateable) {
        return -1;
    }
    
    // Get the System first, then the child  
    System* system = (System*)updateable->child;
    if (!system) {
        return -1;
    }
    
    CANCommsSystem* can_comms = (CANCommsSystem*)system->child;
    if (!can_comms) {
        return -1;
    }
    
    // Drain deferred TX telemetry events
    processCANTxEvents(can_comms);

    // Process queued RX messages every cycle
    int queue_depth = (can_comms->queue_tail - can_comms->queue_head + CAN_RX_QUEUE_SIZE) % CAN_RX_QUEUE_SIZE;
    
    if (queue_depth > 0) {
        processCANQueue(can_comms);
    }
    
    return 0;
}

// Heavy message processing - called from scheduler context
void processCANQueue(CANCommsSystem* can_comms) {
    if (!can_comms) return;
    
    int processed = 0;
    int max_iterations = CAN_RX_QUEUE_SIZE;
    
    while (can_comms->queue_head != can_comms->queue_tail && processed < max_iterations) {
        CAN_Queue_Item* queue_item = &can_comms->rx_queue[can_comms->queue_head];
        
        // Use stack buffer to avoid malloc
        uint8_t message_buffer[sizeof(CAN_Message) + sizeof(CAN_Signal) * MAX_SIGNALS];
        CAN_Message* can_message = (CAN_Message*)message_buffer;
        memset(can_message, 0, sizeof(CAN_Message));
        
        // Restore both standard and extended ID fields cleanly
        can_message->header.IDE = queue_item->ide;
        if (queue_item->ide == CAN_ID_EXT) {
            can_message->header.ExtId = queue_item->id;
        } else {
            can_message->header.StdId = queue_item->id;
        }
        can_message->header.DLC = queue_item->dlc;
        memcpy(can_message->data, queue_item->data, 8);
        can_message->template = NULL;
        
        // Do the heavy lifting: DBC parsing and message routing (increments messages_received once)
        parseMessage(can_comms->message_list, can_message);
        processCANMessage(can_comms, can_message);
        
        processed++;
        
        // Move to next queued item
        can_comms->queue_head = (can_comms->queue_head + 1) % CAN_RX_QUEUE_SIZE;
    }
    
    if (processed >= max_iterations) {
        sendMessage("CAN_ERROR", MSG_ERROR, "InfiniteLoopProtection_Bus%d", can_comms->bus);
    }
}

// Queue a CAN message for deferred processing (interrupt-safe)
int queueCANMessage(CANCommsSystem* can_comms, void* header, uint8_t* data, CANBus bus) {
    if (!can_comms || !header || !data) {
        return -1;
    }
    
    const CAN_RxHeaderTypeDef* rx_header = (const CAN_RxHeaderTypeDef*)header;
    
    int next_tail = (can_comms->queue_tail + 1) % CAN_RX_QUEUE_SIZE;
    if (next_tail == can_comms->queue_head) {
        return -1; // Queue full
    }
    
    CAN_Queue_Item* queue_item = &can_comms->rx_queue[can_comms->queue_tail];
    queue_item->ide = rx_header->IDE;
    queue_item->id = (rx_header->IDE == CAN_ID_EXT) ? rx_header->ExtId : rx_header->StdId;
    queue_item->dlc = (rx_header->DLC <= 8u) ? rx_header->DLC : 8u;
    memcpy(queue_item->data, data, 8);
    queue_item->bus = bus;
    
    // Update tail pointer (atomic on single-core Cortex-M7)
    can_comms->queue_tail = next_tail;
    
    return 0;
}

// System-level callback to replace receive_CAN_message
void system_CAN_message_callback(CAN_RxHeaderTypeDef* RxHeader, uint8_t* RxData, CANBus bus) {
    if (bus >= MAX_BUS) {
        return;
    }

    CANCommsSystem* can_comms = active_can_systems[bus];
    if (!can_comms) {
        return;
    }

    if (queueCANMessage(can_comms, RxHeader, RxData, bus) != 0) {
        can_comms->messages_dropped++;
    }
}

// Interrupt-safe TX event notification: enqueues for deferred telemetry emission
void notifyCANTxEvent(CANBus bus, uint32_t id, uint8_t dlc, const uint8_t* data) {
    if (bus >= MAX_BUS) {
        return;
    }
    CANCommsSystem* can_comms = active_can_systems[bus];
    if (!can_comms) {
        return;
    }

    int next_tail = (can_comms->tx_event_tail + 1) % CAN_TX_EVENT_QUEUE_SIZE;
    if (next_tail == can_comms->tx_event_head) {
        return; // TX telemetry queue full; drop telemetry event without blocking
    }

    CAN_Queue_Item* item = &can_comms->tx_event_queue[can_comms->tx_event_tail];
    item->id = id;
    item->ide = CAN_ID_STD;
    item->dlc = (dlc <= 8u) ? dlc : 8u;
    item->bus = bus;
    memset(item->data, 0, sizeof(item->data));
    if (data != NULL && item->dlc > 0u) {
        memcpy(item->data, data, item->dlc);
    }

    can_comms->tx_event_tail = next_tail;
}

static void processCANTxEvents(CANCommsSystem* can_comms) {
    if (!can_comms) {
        return;
    }

    while (can_comms->tx_event_head != can_comms->tx_event_tail) {
        CAN_Queue_Item* item = &can_comms->tx_event_queue[can_comms->tx_event_head];
        char data_hex[17];
        for (uint32_t i = 0; i < item->dlc && i < 8u; i++) {
            sprintf(&data_hex[i * 2u], "%02X", item->data[i]);
        }
        data_hex[item->dlc * 2u] = '\0';

        sendMessage("CAN", MSG_CAN_TX, "ID:0x%lX;DLC:%lu;Data:%s",
                    (unsigned long)item->id, (unsigned long)item->dlc, data_hex);

        can_comms->tx_event_head = (can_comms->tx_event_head + 1) % CAN_TX_EVENT_QUEUE_SIZE;
    }
}
