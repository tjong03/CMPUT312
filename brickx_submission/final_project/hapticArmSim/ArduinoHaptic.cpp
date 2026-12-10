#include "ArduinoHaptic.h"
#include "Platform.h"

bool ArduinoHaptic::open(const std::string& a_portName)
{
    close();

    SerialPort::Options opt;
    opt.baudRate = 115200;      // must match Serial.begin(115200)
    opt.readable = false;       // write-only link
    opt.assertDtrRts = true;    // DTR toggling is what resets the Arduino on open
    opt.writeTimeoutMs = 10;
    if (!m_port.open(a_portName, opt)) return false;

    // Opening the port resets most Arduinos. Wait for the sketch to restart.
    // Only runs once at startup.
    platform::sleepMs(2000);
    m_port.purgeTx();
    return true;
}

void ArduinoHaptic::close()
{
    if (m_port.isOpen())
    {
        stop();
        m_port.close();
    }
}

void ArduinoHaptic::send(uint8_t a_effect)
{
    if (!m_port.isOpen()) return;
    m_port.write(&a_effect, 1);
}

void ArduinoHaptic::sendTexture(uint8_t a_level, uint8_t a_hz)
{
    if (!m_port.isOpen()) return;
    const uint8_t packet[3] = { PACKET_HEADER, a_level, a_hz };
    m_port.write(packet, sizeof(packet));
}
