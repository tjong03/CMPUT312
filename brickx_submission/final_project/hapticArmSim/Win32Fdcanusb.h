#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct Win32CanFrame
{
    uint32_t arbitration_id = 0;
    uint8_t source = 0;
    uint8_t destination = 0;
    uint8_t data[64] = {};
    uint8_t size = 0;
    bool reply_required = false;
};

class Win32Fdcanusb
{
public:
    Win32Fdcanusb() = default;
    ~Win32Fdcanusb() { close(); }

    bool open(const std::string& a_portName = "COM3")
    {
        close();
        std::string fullPath = "\\\\.\\" + a_portName;

        m_handle = CreateFileA(
            fullPath.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            0,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            nullptr);

        if (m_handle == INVALID_HANDLE_VALUE)
        {
            return false;
        }

        // Configure USB-CDC serial parameters
        DCB dcb = {};
        dcb.DCBlength = sizeof(dcb);
        if (GetCommState(m_handle, &dcb))
        {
            dcb.BaudRate = CBR_115200; // Ignored by USB CDC, required by Win32
            dcb.ByteSize = 8;
            dcb.StopBits = ONESTOPBIT;
            dcb.Parity = NOPARITY;
            dcb.fDtrControl = DTR_CONTROL_ENABLE;
            dcb.fRtsControl = RTS_CONTROL_ENABLE;
            SetCommState(m_handle, &dcb);
        }

        // Short timeouts so the haptics loop never hangs
        COMMTIMEOUTS timeouts = {};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.ReadTotalTimeoutConstant = 2;
        timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
        timeouts.WriteTotalTimeoutConstant = 20;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        SetCommTimeouts(m_handle, &timeouts);

        timeBeginPeriod(1);

        PurgeComm(m_handle, PURGE_RXCLEAR | PURGE_TXCLEAR);
        return true;
    }

    void close()
    {
        if (m_handle != INVALID_HANDLE_VALUE)
        {
            CloseHandle(m_handle);
            m_handle = INVALID_HANDLE_VALUE;

            timeEndPeriod(1);
        }
    }

    bool isOpen() const { return m_handle != INVALID_HANDLE_VALUE; }

    // Sends all frames in one batched USB write and reads back the expected replies
    void blockingCycle(const std::vector<Win32CanFrame>& a_send,
        std::vector<Win32CanFrame>* a_replies)
    {
        if (m_handle == INVALID_HANDLE_VALUE) return;

        // resync
        m_rxPending.clear();
        PurgeComm(m_handle, PURGE_RXCLEAR);

        // 1. Format all CAN-FD frames into fdcanusb ASCII commands
        std::string txBuffer;
        txBuffer.reserve(a_send.size() * 64);
        size_t expectedReplies = 0;

        for (const auto& f : a_send)
        {
            uint32_t arbId = (f.reply_required ? 0x8000u : 0x0000u) | (f.destination & 0x7Fu);
            char hdr[32];
            std::snprintf(hdr, sizeof(hdr), "can send %04x ", arbId);
            txBuffer += hdr;

            static const char HEX[] = "0123456789abcdef";
            for (uint8_t i = 0; i < f.size; ++i)
            {
                txBuffer.push_back(HEX[(f.data[i] >> 4) & 0x0F]);
                txBuffer.push_back(HEX[f.data[i] & 0x0F]);
            }
            txBuffer.push_back('\n');

            if (f.reply_required) ++expectedReplies;
        }

        // 2. Write batch to COM port
        size_t off = 0;
        int stalls = 0;
        while (off < txBuffer.size() && stalls < 10)
        {
            DWORD n = 0;
            if (!WriteFile(m_handle, txBuffer.data() + off,
                static_cast<DWORD>(txBuffer.size() - off), &n, nullptr)) break;
            off += n;
            if (n == 0) ++stalls;
        }
        if (off < txBuffer.size()) std::cerr << "[fdcanusb] short write " << off << "/" << txBuffer.size() << "\n";

        const auto tSent = std::chrono::steady_clock::now();
        std::string trace;

        // 3. Read back "OK" + "rcv <id> <hex> ..." lines
        if (a_replies) a_replies->clear();
        size_t rcvCount = 0;
        constexpr int REPLY_DEADLINE_MS = 3;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(REPLY_DEADLINE_MS);

        while (rcvCount < expectedReplies && std::chrono::steady_clock::now() < deadline)
        {
            std::string line;
            if (!readLine(line)) continue;

            if (line.rfind("rcv ", 0) == 0)
            {
                ++rcvCount;
                Win32CanFrame rx;
                if (parseRcvLine(line, rx))
                {
                    if (a_replies) a_replies->push_back(rx);
                    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - tSent).count();
                    trace += " id" + std::to_string(rx.source) + "@" + std::to_string(ms).substr(0, 4) + "ms";
                }
            }
            else if (line.rfind("ERR", 0) == 0)
            {
                std::cerr << "[fdcanusb] " << line << "\n";
            }
            else if (line != "OK")
            {
                std::cerr << "[fdcanusb] unexpected: " << line << "\n";
            }
        }

        if (rcvCount < expectedReplies)
        {
            std::cerr << "[fdcanusb] got" << trace << " of " << expectedReplies << "\n";
        }
    }

private:
    HANDLE m_handle = INVALID_HANDLE_VALUE;
    std::string m_rxPending;

    bool readLine(std::string& a_out)
    {
        while (true)
        {
            auto pos = m_rxPending.find('\n');
            if (pos != std::string::npos)
            {
                a_out = m_rxPending.substr(0, pos);
                if (!a_out.empty() && a_out.back() == '\r') a_out.pop_back();
                m_rxPending.erase(0, pos + 1);
                return true;
            }

            char buf[256];
            DWORD bytesRead = 0;
            if (!ReadFile(m_handle, buf, sizeof(buf), &bytesRead, nullptr) || bytesRead == 0)
            {
                return false;
            }
            m_rxPending.append(buf, bytesRead);
        }
    }

    static bool parseRcvLine(const std::string& a_line, Win32CanFrame& a_out)
    {
        // Format: "rcv <hex_id> <hex_data> [flags...]"
        std::istringstream iss(a_line);
        std::string tag, idStr, dataStr;
        if (!(iss >> tag >> idStr >> dataStr)) return false;

        a_out.arbitration_id = static_cast<uint32_t>(std::stoul(idStr, nullptr, 16));
        a_out.source = static_cast<uint8_t>((a_out.arbitration_id >> 8) & 0x7Fu);
        a_out.destination = static_cast<uint8_t>(a_out.arbitration_id & 0x7Fu);

        const size_t byteCount = std::min<size_t>(dataStr.size() / 2, sizeof(a_out.data));
        a_out.size = static_cast<uint8_t>(byteCount);
        for (size_t i = 0; i < byteCount; ++i)
        {
            unsigned int byteVal = 0;
            std::sscanf(dataStr.c_str() + i * 2, "%2x", &byteVal);
            a_out.data[i] = static_cast<uint8_t>(byteVal);
        }
        return true;
    }
};