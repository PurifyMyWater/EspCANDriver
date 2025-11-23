#ifndef ESPCANDriver_h
#define ESPCANDriver_h

#include "CANInterface.h"

class EspCANDriver : public CANInterface
{
private:
    using CANTxErrorEvent = struct CANTxErrorEvent
    {
        CANTXErrorFlags errorFlags;
    };

    using CANInternalEvent = std::variant<CANRXDoneEvent, CANTXDoneEvent, CANStateChangedEvent, CANNoEvent, CANTxErrorEvent>;

    static const char* toString(const CANTxErrorEvent& event);

    static const char* toString(const CANInternalEvent& event);

public:
    EspCANDriver();
    ~EspCANDriver() override;

    CANEvent getEvent(uint32_t maxTimeToWait_ms) override;
    bool     sendFrame(const CANFrame& frame, int32_t maxTimeToWait_ms) override;
    bool     enable() override;
    bool     disable() override;
    bool     recoverFromBusOff() override;
};

#endif // ESPCANDriver_h
