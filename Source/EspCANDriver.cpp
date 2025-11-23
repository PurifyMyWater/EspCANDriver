#include "EspCANDriver.h"

#include <cstdio>
#include <cstdlib>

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

EspCANDriver::EspCANDriver()
{

}

EspCANDriver::~EspCANDriver()
{
    abort();
}

CANEvent EspCANDriver::getEvent(uint32_t maxTimeToWait_ms)
{
    return CANNoEvent{};
}

bool EspCANDriver::sendFrame(const CANFrame& frame, int32_t maxTimeToWait_ms)
{
    return false;
}

bool EspCANDriver::enable()
{
    return false;
}

bool EspCANDriver::disable()
{
    return false;
}

bool EspCANDriver::recoverFromBusOff()
{
    return false;
}
