#include "EspCANDriver.h"

#include <cstdlib>

uint32_t EspCANDriver::frameAvailable()
{
    abort();
}

bool EspCANDriver::readFrame(CANFrame* frame)
{
    abort();
}

bool EspCANDriver::writeFrame(CANFrame* frame)
{
    abort();
}

bool EspCANDriver::active()
{
    abort();
}

ACKResult EspCANDriver::getWriteFrameACK()
{
    abort();
}

EspCANDriver::~EspCANDriver()
{
    abort();
}
