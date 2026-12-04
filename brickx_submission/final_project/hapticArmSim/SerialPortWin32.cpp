#ifdef _WIN32

#include "SerialPort.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

struct SerialPort::Impl
{
    HANDLE handle = INVALID_HANDLE_VALUE;
    int readTimeoutMs = -1; // cached so SetCommTimeouts only runs when it changes
    int writeTimeoutMs = 20;

    void applyReadTimeout(int a_ms)
    {
        if (a_ms == readTimeoutMs) return;
        COMMTIMEOUTS t = {};
        // MAXDWORD interval + multiplier + constant: return immediately if bytes are
        // waiting, otherwise wait up to 'constant' ms for the first byte.
        t.ReadIntervalTimeout = MAXDWORD;
        t.ReadTotalTimeoutMultiplier = MAXDWORD;
        t.ReadTotalTimeoutConstant = static_cast<DWORD>(a_ms > 0 ? a_ms : 1);
        t.WriteTotalTimeoutConstant = static_cast<DWORD>(writeTimeoutMs);
        t.WriteTotalTimeoutMultiplier = 0;
        SetCommTimeouts(handle, &t);
        readTimeoutMs = a_ms;
    }
};

SerialPort::SerialPort() : m_impl(new Impl) {}
SerialPort::~SerialPort() { close(); }

bool SerialPort::isOpen() const { return m_impl->handle != INVALID_HANDLE_VALUE; }

bool SerialPort::open(const std::string& a_name, const Options& a_opt)
{
    close();
    m_lastError.clear();

    const std::string fullPath = "\\\\.\\" + a_name;
    const DWORD access = a_opt.readable ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_WRITE;

    HANDLE h = CreateFileA(fullPath.c_str(), access, 0, nullptr,
        OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE)
    {
        m_lastError = "CreateFile failed, error " + std::to_string(GetLastError());
        return false;
    }

    DCB dcb = {};
    dcb.DCBlength = sizeof(dcb);
    if (GetCommState(h, &dcb))
    {
        dcb.BaudRate = static_cast<DWORD>(a_opt.baudRate);
        dcb.ByteSize = 8;
        dcb.StopBits = ONESTOPBIT;
        dcb.Parity = NOPARITY;
        if (a_opt.assertDtrRts)
        {
            dcb.fDtrControl = DTR_CONTROL_ENABLE;
            dcb.fRtsControl = RTS_CONTROL_ENABLE;
        }
        SetCommState(h, &dcb);
    }

    m_impl->handle = h;
    m_impl->writeTimeoutMs = a_opt.writeTimeoutMs;
    m_impl->readTimeoutMs = -1;
    m_impl->applyReadTimeout(2);

    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return true;
}

void SerialPort::close()
{
    if (m_impl->handle != INVALID_HANDLE_VALUE)
    {
        CloseHandle(m_impl->handle);
        m_impl->handle = INVALID_HANDLE_VALUE;
    }
}

long SerialPort::read(void* a_buf, size_t a_len, int a_timeoutMs)
{
    if (m_impl->handle == INVALID_HANDLE_VALUE) return -1;
    m_impl->applyReadTimeout(a_timeoutMs);
    DWORD n = 0;
    if (!ReadFile(m_impl->handle, a_buf, static_cast<DWORD>(a_len), &n, nullptr)) return -1;
    return static_cast<long>(n);
}

size_t SerialPort::write(const void* a_buf, size_t a_len)
{
    if (m_impl->handle == INVALID_HANDLE_VALUE) return 0;
    const char* p = static_cast<const char*>(a_buf);
    size_t off = 0;
    int stalls = 0;
    while (off < a_len && stalls < 10)
    {
        DWORD n = 0;
        if (!WriteFile(m_impl->handle, p + off, static_cast<DWORD>(a_len - off), &n, nullptr)) break;
        off += n;
        if (n == 0) ++stalls;
    }
    return off;
}

void SerialPort::purgeRx() { if (isOpen()) PurgeComm(m_impl->handle, PURGE_RXCLEAR); }
void SerialPort::purgeTx() { if (isOpen()) PurgeComm(m_impl->handle, PURGE_TXCLEAR); }

#endif // _WIN32
