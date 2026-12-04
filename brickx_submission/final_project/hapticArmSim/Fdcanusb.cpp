#include "Fdcanusb.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <sstream>

bool Fdcanusb::open(const std::string& a_portName)
{
    close();

    SerialPort::Options opt;
    opt.writeTimeoutMs = 20; // short timeouts so the haptics loop never hangs
    if (!m_port.open(a_portName, opt)) return false;

    m_rxPending.clear();
    m_port.purgeRx();
    m_port.purgeTx();
    return true;
}

void Fdcanusb::close()
{
    m_port.close();
    m_rxPending.clear();
}

void Fdcanusb::blockingCycle(const std::vector<CanFrame>& a_send, std::vector<CanFrame>* a_replies)
{
    if (!m_port.isOpen()) return;

    // resync
    m_rxPending.clear();
    m_port.purgeRx();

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

    // 2. Write batch to the port
    const size_t written = m_port.write(txBuffer.data(), txBuffer.size());
    if (written < txBuffer.size())
        std::cerr << "[fdcanusb] short write " << written << "/" << txBuffer.size() << "\n";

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
            CanFrame rx;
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
        std::cerr << "[fdcanusb] got" << trace << " of " << expectedReplies << "\n";
}

bool Fdcanusb::readLine(std::string& a_out)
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
        const long n = m_port.read(buf, sizeof(buf), 2);
        if (n <= 0) return false;
        m_rxPending.append(buf, static_cast<size_t>(n));
    }
}

bool Fdcanusb::parseRcvLine(const std::string& a_line, CanFrame& a_out)
{
    // Format: "rcv <hex_id> <hex_data> [flags...]"
    std::istringstream iss(a_line);
    std::string tag, idStr, dataStr;
    if (!(iss >> tag >> idStr >> dataStr)) return false;

    try
    {
        a_out.arbitration_id = static_cast<uint32_t>(std::stoul(idStr, nullptr, 16));
    }
    catch (...)
    {
        return false;
    }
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
