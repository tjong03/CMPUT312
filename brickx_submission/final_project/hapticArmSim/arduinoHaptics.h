#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <string>
#include <iostream>
#include <cstdint>
class Win32ArduinoHaptic
{
public:
    Win32ArduinoHaptic() = default;
    ~Win32ArduinoHaptic() { close(); }

    bool open(const std::string& a_portName)   // e.g. "COM5" (NOT the fdcanusb port)
    {
        close();
        std::string fullPath = "\\\\.\\" + a_portName;

        m_handle = CreateFileA(fullPath.c_str(), GENERIC_WRITE, 0, nullptr,
            OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (m_handle == INVALID_HANDLE_VALUE) return false;

        DCB dcb = {};
        dcb.DCBlength = sizeof(dcb);
        if (GetCommState(m_handle, &dcb))
        {
            dcb.BaudRate = CBR_115200;          // must match Serial.begin(115200)
            dcb.ByteSize = 8;
            dcb.StopBits = ONESTOPBIT;
            dcb.Parity = NOPARITY;
            SetCommState(m_handle, &dcb);
        }

        COMMTIMEOUTS timeouts = {};
        timeouts.WriteTotalTimeoutConstant = 10;
        SetCommTimeouts(m_handle, &timeouts);

        // Opening the port resets most Arduinos. Wait for the sketch to restart.
        // This only runs once at startup, so it's fine here.
        Sleep(2000);
        PurgeComm(m_handle, PURGE_TXCLEAR);
        return true;
    }

    void close()
    {
        if (m_handle != INVALID_HANDLE_VALUE)
        {
            send(0);                            // stop vibration
            CloseHandle(m_handle);
            m_handle = INVALID_HANDLE_VALUE;
        }
    }

    bool isOpen() const { return m_handle != INVALID_HANDLE_VALUE; }

    // Sends one effect number (0 = stop, 1-123 = DRV2605 effect)
    void send(uint8_t a_effect)
    {
        if (m_handle == INVALID_HANDLE_VALUE) return;
        DWORD written = 0;
        WriteFile(m_handle, &a_effect, 1, &written, nullptr);
    }

private:
    HANDLE m_handle = INVALID_HANDLE_VALUE;
};