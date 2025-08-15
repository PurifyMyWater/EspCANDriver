#ifndef ESPCANDriver_h
#define ESPCANDriver_h

#include "CANInterface.h"

class EspCANDriver : public CANInterface
{
public:


    // CANInterface methods
    uint32_t frameAvailable() override;

    bool readFrame(CANFrame* frame) override;

    bool writeFrame(CANFrame* frame) override;

    bool active() override;

    ACKResult getWriteFrameACK() override;

    ~EspCANDriver() override;
};

#endif // ESPCANDriver_h
