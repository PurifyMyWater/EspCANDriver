#include "EspCANDriver.h"

#include <algorithm>
#include <cstdio>
#include <memory>

#include "esp_check.h"
#include "esp_twai.h"

const char* EspCANDriver::toString(const EspCANDriver::CANTxErrorEvent& event)
{
    static char buffer[MAX_TX_ERROR_FLAGS_STR_SIZE + 14]; // 13 = length of format string + 1 null terminator
    snprintf(buffer, sizeof(buffer), "{errorFlags=%s}", ::toString(event.errorFlags));
    return buffer;
}

const char* EspCANDriver::toString(const EspCANDriver::CANInternalEvent& event)
{
    return std::visit([](const auto& e) { return toString(e); }, event);
}

EspCANDriver::EspCANDriver(const twai_onchip_node_config_t& nodeConfig, OSInterface& osInterface, esp_err_t& success) :
    osInterface(osInterface)
{
    success = twai_new_node_onchip(&nodeConfig, &nodeHandle);
    if (success != ESP_OK)
    {
        OSInterfaceLogError(TAG, "Failed to create CAN node: %s", esp_err_to_name(success));
        nodeHandle = nullptr;
    }

    bool res;
    eventQueue = std::make_unique<OSInterface::OSInterface_Queue<CANInternalEvent>>(osInterface, ESPCANDRIVER_EVENT_QUEUE_SIZE, res);
    if (!res)
    {
        OSInterfaceLogError(TAG, "Failed to create CAN event queue");
        twai_node_delete(nodeHandle);
        nodeHandle = nullptr;
        success    = ESP_FAIL;
        return;
    }

    twai_event_callbacks_t user_cbs = {
        .on_tx_done      = isrOnTxDone,
        .on_rx_done      = isrOnRxDone,
        .on_state_change = isrOnStateChange,
        .on_error        = isrOnError,
    };
    success = twai_node_register_event_callbacks(nodeHandle, &user_cbs, this);
    if (success != ESP_OK)
    {
        OSInterfaceLogError(TAG, "Failed to register CAN event callbacks: %s", esp_err_to_name(success));
        twai_node_delete(nodeHandle);
        nodeHandle = nullptr;
    }
}

EspCANDriver::~EspCANDriver()
{
    if (!isValidCANDriver())
    {
        return;
    }

    twai_node_delete(nodeHandle);
    nodeHandle = nullptr;
}

CANEvent EspCANDriver::getEvent(uint32_t maxTimeToWait_ms)
{
    if (!isValidCANDriver())
    {
        return std::monostate{};
    }

    while (true)
    {
        CANInternalEvent internalEvent;
        if (!eventQueue->receive(internalEvent, maxTimeToWait_ms))
        {
            return std::monostate{};
        }
        CANEvent event = std::visit(
            []<typename CANEventType>(CANEventType& e) -> CANEvent
            {
                static CANInternalEvent storedEvent = CANNotReadyEvent{}; // Using notReadyEvent as empty value
                using T                             = std::decay_t<CANEventType>;
                if constexpr (std::is_same_v<T, CANRXDoneEvent>)
                {
                    return e;
                }
                else if constexpr (std::is_same_v<T, CANTXDoneEvent>)
                {
                    if (std::holds_alternative<CANTxErrorEvent>(storedEvent))
                    {
                        CANTxErrorEvent& txErrorEvent = std::get<CANTxErrorEvent>(storedEvent);
                        bool             isTxSuccess  = e.errorFlags.is_tx_success;
                        e.errorFlags.val              = txErrorEvent.errorFlags.val;
                        e.errorFlags.is_tx_success    = isTxSuccess;

                        storedEvent = std::monostate{};
                        return e;
                    }
                    if (std::holds_alternative<CANTXDoneEvent>(storedEvent))
                    {
                        OSInterfaceLogWarning(TAG,
                                              "Received multiple consecutive CANTXDoneEvent without a CANTxErrorEvent, "
                                              "sending older incomplete event and storing new one");
                        CANEvent oldTXDoneEvent = std::get<CANTXDoneEvent>(storedEvent);
                        storedEvent             = e;
                        return oldTXDoneEvent;
                    }
                    return e;
                }
                else if constexpr (std::is_same_v<T, CANStateChangedEvent>)
                {
                    return e;
                }
                else if constexpr (std::is_same_v<T, CANTxErrorEvent>)
                {
                    if (std::holds_alternative<CANTXDoneEvent>(storedEvent))
                    {
                        CANTXDoneEvent& txDoneEvent          = std::get<CANTXDoneEvent>(storedEvent);
                        bool            isTxSuccess          = txDoneEvent.errorFlags.is_tx_success;
                        txDoneEvent.errorFlags.val           = e.errorFlags.val;
                        txDoneEvent.errorFlags.is_tx_success = isTxSuccess;

                        storedEvent = std::monostate{};
                        return txDoneEvent;
                    }
                    if (std::holds_alternative<CANTxErrorEvent>(storedEvent))
                    {
                        OSInterfaceLogWarning(TAG, "Received multiple consecutive CANTxErrorEvent without a "
                                                   "CANTXDoneEvent, overwriting previous stored event");
                    }
                    storedEvent = e;
                    OSInterfaceLogDebug(TAG, "Stored CANTxErrorEvent %s, waiting for corresponding CANTXDoneEvent",
                                        toString(e));
                    return std::monostate{}; // Indicate that no complete event is ready yet
                }
                else
                {
                    OSInterfaceLogError(TAG, "Received unknown CAN event type: %s", toString(e));
                    return std::monostate{};
                }
            },
            internalEvent);
        if (!std::holds_alternative<std::monostate>(event))
        {
            return event; // Return only complete events, otherwise continue waiting
        }
    }
}

bool EspCANDriver::sendFrame(const CANFrame& frame, int32_t maxTimeToWait_ms)
{
    if (!isValidCANDriver())
    {
        return false;
    }

    twai_frame_t twaiFrame = reinterpretCANFrameToTwaiFrame(frame);
    return twai_node_transmit(nodeHandle, &twaiFrame, maxTimeToWait_ms);
}

bool EspCANDriver::enable()
{
    if (!isValidCANDriver())
    {
        return false;
    }

    return twai_node_enable(nodeHandle) == ESP_OK;
}

bool EspCANDriver::disable()
{
    if (!isValidCANDriver())
    {
        return false;
    }

    return twai_node_disable(nodeHandle) == ESP_OK;
}

bool EspCANDriver::recoverFromBusOff()
{
    if (!isValidCANDriver())
    {
        return false;
    }

    return twai_node_recover(nodeHandle) == ESP_OK;
}

bool EspCANDriver::isValidCANDriver() const
{
    if (nodeHandle == nullptr)
    {
        OSInterfaceLogError(TAG, "EspCANDriver has not been initialized properly");
        return false;
    }
    return true;
}

bool IRAM_ATTR EspCANDriver::isrOnTxDone(twai_node_handle_t handle, const twai_tx_done_event_data_t* edata,
                                         void* user_ctx)
{
    CANTXDoneEvent event;
    copyTwaiFrameToCANFrame(*edata->done_tx_frame, event.frame);
    event.errorFlags.is_tx_success = edata->is_tx_success;

    const EspCANDriver* driver = static_cast<EspCANDriver*>(user_ctx);
    driver->eventQueue->sendToBackFromISR(event);

    return false; // The actual yielding logic is handled inside eventQueue->sendToBackFromISR()
}

bool IRAM_ATTR EspCANDriver::isrOnRxDone(twai_node_handle_t handle, const twai_rx_done_event_data_t* edata,
                                         void* user_ctx)
{
    CANRXDoneEvent event;
    twai_frame_t   rx_frame = {
          .buffer     = event.frame.data,
          .buffer_len = sizeof(event.frame.data),
    };

    event.driverErrorCode = twai_node_receive_from_isr(handle, &rx_frame);
    if (event.driverErrorCode == ESP_OK)
    {
        copyTwaiFrameToCANFrame(rx_frame, event.frame);
        const EspCANDriver* driver = static_cast<EspCANDriver*>(user_ctx);
        driver->eventQueue->sendToBackFromISR(event);
    }

    return false; // The actual yielding logic is handled inside eventQueue->sendToBackFromISR()
}

bool IRAM_ATTR EspCANDriver::isrOnStateChange(twai_node_handle_t handle, const twai_state_change_event_data_t* edata,
                                              void* user_ctx)
{
    CANStateChangedEvent event;
    event.oldState = twaiErrorStateToCANErrorState(edata->old_sta);
    event.newState = twaiErrorStateToCANErrorState(edata->new_sta);

    const EspCANDriver* driver = static_cast<EspCANDriver*>(user_ctx);
    driver->eventQueue->sendToBackFromISR(event);

    return false; // The actual yielding logic is handled inside eventQueue->sendToBackFromISR()
}

bool IRAM_ATTR EspCANDriver::isrOnError(twai_node_handle_t handle, const twai_error_event_data_t* edata, void* user_ctx)
{
    CANTxErrorEvent event;
    event.errorFlags.arb_lost      = edata->err_flags.arb_lost;
    event.errorFlags.bit_err       = edata->err_flags.bit_err;
    event.errorFlags.form_err      = edata->err_flags.form_err;
    event.errorFlags.stuff_err     = edata->err_flags.stuff_err;
    event.errorFlags.ack_err       = edata->err_flags.ack_err;
    event.errorFlags.is_tx_success = 0; // Not applicable for error events

    const EspCANDriver* driver = static_cast<EspCANDriver*>(user_ctx);
    driver->eventQueue->sendToBackFromISR(event);

    return false; // The actual yielding logic is handled inside eventQueue->sendToBackFromISR()
}

void IRAM_ATTR EspCANDriver::copyTwaiFrameToCANFrame(const twai_frame_t& twaiFrame, CANFrame& canFrame)
{
    canFrame.id.N_AI      = twaiFrame.header.id;
    canFrame.dlc          = twaiFrame.header.dlc;
    canFrame.ide          = twaiFrame.header.ide;
    canFrame.rtr          = twaiFrame.header.rtr;
    canFrame.fdf          = twaiFrame.header.fdf;
    canFrame.brs          = twaiFrame.header.brs;
    canFrame.esi          = twaiFrame.header.esi;
    canFrame.trigger_time = twaiFrame.header.trigger_time;
    memcpy(canFrame.data, twaiFrame.buffer, std::min(twaiFrame.buffer_len, std::ranges::size(canFrame.data)));
}

twai_frame_t EspCANDriver::reinterpretCANFrameToTwaiFrame(const CANFrame& canFrame)
{
    twai_frame_t twaiFrame = {
        .header = {
            .id           = canFrame.id.N_AI,
            .dlc          = canFrame.dlc,
            .ide          = canFrame.ide,
            .rtr          = canFrame.rtr,
            .fdf          = canFrame.fdf,
            .brs          = canFrame.brs,
            .esi          = canFrame.esi,
            .trigger_time = canFrame.trigger_time,
        },
        .buffer     = const_cast<uint8_t*>(canFrame.data),
        .buffer_len = sizeof(canFrame.data)
    };
    return twaiFrame;
}

CANErrorState IRAM_ATTR EspCANDriver::twaiErrorStateToCANErrorState(const twai_error_state_t twaiState)
{
    switch (twaiState)
    {
        case TWAI_ERROR_PASSIVE:
            return CAN_ERROR_PASSIVE;
        case TWAI_ERROR_WARNING:
            return CAN_ERROR_WARNING;
        case TWAI_ERROR_BUS_OFF:
            return CAN_ERROR_BUS_OFF;
        default:
            return CAN_ERROR_ACTIVE;
    }
}
