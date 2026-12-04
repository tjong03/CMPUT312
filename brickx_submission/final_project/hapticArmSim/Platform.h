#pragma once

#include <chrono>
#include <string>
#include <thread>

// Small OS-specific helpers so the rest of the code never needs <windows.h>.
namespace platform
{
    inline void sleepMs(int a_ms)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(a_ms));
    }

    // Default serial port names for the two USB devices.
    //   Windows: COM3 / COM4
    //   Linux:   /dev/ttyACM0 / /dev/ttyACM1 (override with --arm-port / --arduino-port)
    std::string defaultArmPort();
    std::string defaultArduinoPort();

    // RAII: raises the OS timer resolution to 1 ms on Windows (timeBeginPeriod).
    // No-op on Linux, where sleeps and poll() are already 1 ms accurate or better.
    class HighResTimerScope
    {
    public:
        HighResTimerScope();
        ~HighResTimerScope();
        HighResTimerScope(const HighResTimerScope&) = delete;
        HighResTimerScope& operator=(const HighResTimerScope&) = delete;
    };
}
