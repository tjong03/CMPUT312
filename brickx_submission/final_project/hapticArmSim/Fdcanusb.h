#pragma once

#include "CanFrame.h"
#include "Platform.h"
#include "SerialPort.h"

#include <string>
#include <vector>

// Driver for the mjbots fdcanusb (USB-CDC, ASCII "can send" protocol).
// Platform independent: all OS access goes through SerialPort.
class Fdcanusb
{
public:
    Fdcanusb() = default;
    ~Fdcanusb() { close(); }

    // a_portName: "COM3" on Windows, "/dev/ttyACM0" or "/dev/fdcanusb" on Linux.
    bool open(const std::string& a_portName);
    void close();
    bool isOpen() const { return m_port.isOpen(); }
    const std::string& lastError() const { return m_port.lastError(); }

    // Sends all frames in one batched USB write and reads back the expected replies.
    void blockingCycle(const std::vector<CanFrame>& a_send, std::vector<CanFrame>* a_replies);

private:
    SerialPort m_port;
    platform::HighResTimerScope m_timerScope; // 1 ms timer resolution on Windows
    std::string m_rxPending;

    bool readLine(std::string& a_out);
    static bool parseRcvLine(const std::string& a_line, CanFrame& a_out);
};
