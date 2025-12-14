#ifndef ESPCANDriver_h
#define ESPCANDriver_h

#include <memory>
#include <EspOSInterface.h>
#include <esp_twai_onchip.h>
#include "CANInterface.h"

#if CONFIG_TWAI_ISR_CACHE_SAFE != 1
    #error "ESP CAN driver requires CONFIG_TWAI_ISR_CACHE_SAFE to be enabled"
#endif

class EspCANDriver : public CANInterface
{
public:
    constexpr static const char* TAG = "EspCANDriver";

private:
    static constexpr uint32_t ESPCANDRIVER_EVENT_QUEUE_SIZE = 4;

    using CANTxErrorEvent = struct CANTxErrorEvent
    {
        CANTXErrorFlags errorFlags;
    };

    /// This value is used to indicate that no complete event is ready yet, it must not be exposed outside the driver
    using CANNotReadyEvent = struct CANNotReadyEvent
    {};

    using CANInternalEvent = std::variant<std::monostate, CANRXDoneEvent, CANTXDoneEvent, CANStateChangedEvent,
                                          CANNotReadyEvent, CANTxErrorEvent>;

    static const char* toString(const CANTxErrorEvent& event);

    static const char* toString(const CANInternalEvent& event);

public:
    EspCANDriver(const twai_onchip_node_config_t& nodeConfig, OSInterface& osInterface, esp_err_t& success);
    ~EspCANDriver() override;

    // Disable copy constructor and assignment operator
    EspCANDriver(const EspCANDriver&)            = delete;
    EspCANDriver& operator=(const EspCANDriver&) = delete;

    // Disable move constructor and assignment operator
    EspCANDriver(EspCANDriver&&)            = delete;
    EspCANDriver& operator=(EspCANDriver&&) = delete;

    CANEvent getEvent(uint32_t maxTimeToWait_ms) override;
    bool     sendFrame(const CANFrame& frame, int32_t maxTimeToWait_ms) override;
    bool     enable() override;
    bool     disable() override;
    bool     recoverFromBusOff() override;

private:
    [[nodiscard]] bool   isValidCANDriver() const;
    static void          copyTwaiFrameToCANFrame(const twai_frame_t& twaiFrame, CANFrame& canFrame);
    static CANErrorState twaiErrorStateToCANErrorState(twai_error_state_t twaiState);
    static twai_frame_t reinterpretCANFrameToTwaiFrame(const CANFrame& canFrame);

    static bool isrOnTxDone(twai_node_handle_t handle, const twai_tx_done_event_data_t* edata, void* user_ctx);
    static bool isrOnRxDone(twai_node_handle_t handle, const twai_rx_done_event_data_t* edata, void* user_ctx);
    static bool isrOnStateChange(twai_node_handle_t handle, const twai_state_change_event_data_t* edata,
                                 void* user_ctx);
    static bool isrOnError(twai_node_handle_t handle, const twai_error_event_data_t* edata, void* user_ctx);

    const OSInterface&                                                  osInterface;
    twai_node_handle_t                                                  nodeHandle = nullptr;
    std::unique_ptr<OSInterface::OSInterface_Queue<CANInternalEvent>>   eventQueue;
};

#endif // ESPCANDriver_h
