#pragma once

#include <cstddef>
#include <memory>
#include <string>

// Minimal cross-platform serial port (Win32 COM ports / POSIX termios).
// Used for both the mjbots fdcanusb (USB-CDC) and the Arduino haptics board.
class SerialPort
{
public:
    struct Options
    {
        int  baudRate       = 115200; // ignored by USB-CDC devices, needed for real UARTs
        bool readable       = true;   // open for reading as well as writing
        bool assertDtrRts   = true;   // raise DTR/RTS after opening
        int  writeTimeoutMs = 20;
    };

    SerialPort();
    ~SerialPort();
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // a_name: "COM3" on Windows, "/dev/ttyACM0" (or /dev/serial/by-id/...) on Linux.
    bool open(const std::string& a_name, const Options& a_opt);
    bool open(const std::string& a_name) { return open(a_name, Options()); }
    void close();
    bool isOpen() const;

    // Reads up to a_len bytes, waiting at most a_timeoutMs for the first byte.
    // Returns bytes read, 0 on timeout, -1 on error.
    long read(void* a_buf, size_t a_len, int a_timeoutMs);

    // Writes the whole buffer (or gives up after the write timeout). Returns bytes written.
    size_t write(const void* a_buf, size_t a_len);

    void purgeRx();
    void purgeTx();

    // Human-readable reason for the last open() failure.
    const std::string& lastError() const { return m_lastError; }

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
    std::string m_lastError;
};
