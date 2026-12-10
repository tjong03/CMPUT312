#pragma once

#include "SerialPort.h"

#include <cstdint>
#include <string>

// Streams DRV2605 commands to the Arduino over a serial port (protocol: see vibration_moto.ino).
class ArduinoHaptic
{
public:
    ArduinoHaptic() = default;
    ~ArduinoHaptic() { close(); }

    // e.g. "COM4" on Windows, "/dev/ttyACM1" or "/dev/serial/by-id/..." on Linux.
    // This is NOT the fdcanusb port. Blocks ~2 s because opening the port resets most Arduinos.
    bool open(const std::string& a_portName);
    void close();
    bool isOpen() const { return m_port.isOpen(); }
    const std::string& lastError() const { return m_port.lastError(); }

    // Packet header that starts a texture packet: { 0xFF, level, hz }.
    static constexpr uint8_t PACKET_HEADER = 0xFF;

    // Sends one raw byte (0 = stop, 128..251 = DRV2605 library effect 0..123).
    void send(uint8_t a_effect);

    // Texture packet, written to the port in a single call.
    //   a_level: strength 1..127 (0 stops)   a_hz: pulses per second (0 = constant buzz)
    void sendTexture(uint8_t a_level, uint8_t a_hz);

    // Stops the motor.
    void stop() { send(0); }

private:
    SerialPort m_port;
};