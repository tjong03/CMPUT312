#include "Platform.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <mmsystem.h>
#endif

namespace platform
{
#ifdef _WIN32
    std::string defaultArmPort()     { return "COM3"; }
    std::string defaultArduinoPort() { return "COM4"; }
    HighResTimerScope::HighResTimerScope()  { timeBeginPeriod(1); }
    HighResTimerScope::~HighResTimerScope() { timeEndPeriod(1); }
#else
    std::string defaultArmPort()     { return "/dev/ttyACM0"; }
    std::string defaultArduinoPort() { return "/dev/ttyACM1"; }
    HighResTimerScope::HighResTimerScope()  {}
    HighResTimerScope::~HighResTimerScope() {}
#endif
}
