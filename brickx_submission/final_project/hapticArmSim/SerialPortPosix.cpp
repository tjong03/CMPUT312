#ifndef _WIN32

#include "SerialPort.h"

#include <cerrno>
#include <chrono>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

struct SerialPort::Impl
{
    int fd = -1;
    int writeTimeoutMs = 20;
};

namespace
{
    speed_t toSpeed(int a_baud)
    {
        switch (a_baud)
        {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:     return B115200;
        }
    }
}

SerialPort::SerialPort() : m_impl(new Impl) {}
SerialPort::~SerialPort() { close(); }

bool SerialPort::isOpen() const { return m_impl->fd >= 0; }

bool SerialPort::open(const std::string& a_name, const Options& a_opt)
{
    close();
    m_lastError.clear();

    const int flags = (a_opt.readable ? O_RDWR : O_WRONLY) | O_NOCTTY | O_NONBLOCK;
    int fd = ::open(a_name.c_str(), flags);
    if (fd < 0)
    {
        m_lastError = std::string(std::strerror(errno));
        if (errno == EACCES)
            m_lastError += " (add yourself to the 'dialout' group: sudo usermod -aG dialout $USER, then log out/in)";
        return false;
    }

    // Exclusive access, like Win32 share mode 0
    ::ioctl(fd, TIOCEXCL);

    termios tio;
    if (::tcgetattr(fd, &tio) != 0)
    {
        m_lastError = std::string("tcgetattr: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }

    ::cfmakeraw(&tio);
    ::cfsetispeed(&tio, toSpeed(a_opt.baudRate));
    ::cfsetospeed(&tio, toSpeed(a_opt.baudRate));
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    if (::tcsetattr(fd, TCSANOW, &tio) != 0)
    {
        m_lastError = std::string("tcsetattr: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }

    if (a_opt.assertDtrRts)
    {
        int bits = 0;
        if (::ioctl(fd, TIOCMGET, &bits) == 0)
        {
            bits |= (TIOCM_DTR | TIOCM_RTS);
            ::ioctl(fd, TIOCMSET, &bits);
        }
    }

    m_impl->fd = fd;
    m_impl->writeTimeoutMs = a_opt.writeTimeoutMs;
    ::tcflush(fd, TCIOFLUSH);
    return true;
}

void SerialPort::close()
{
    if (m_impl->fd >= 0)
    {
        ::close(m_impl->fd);
        m_impl->fd = -1;
    }
}

long SerialPort::read(void* a_buf, size_t a_len, int a_timeoutMs)
{
    if (m_impl->fd < 0) return -1;

    pollfd p;
    p.fd = m_impl->fd;
    p.events = POLLIN;
    p.revents = 0;

    int rc;
    do { rc = ::poll(&p, 1, a_timeoutMs); } while (rc < 0 && errno == EINTR);
    if (rc < 0) return -1;
    if (rc == 0) return 0;
    if (p.revents & (POLLERR | POLLNVAL)) return -1;

    ssize_t n;
    do { n = ::read(m_impl->fd, a_buf, a_len); } while (n < 0 && errno == EINTR);
    if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
    if (n == 0 && (p.revents & POLLHUP)) return -1; // device unplugged
    return static_cast<long>(n);
}

size_t SerialPort::write(const void* a_buf, size_t a_len)
{
    if (m_impl->fd < 0) return 0;

    const char* p = static_cast<const char*>(a_buf);
    size_t off = 0;
    const auto deadline = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(m_impl->writeTimeoutMs);

    while (off < a_len)
    {
        ssize_t n = ::write(m_impl->fd, p + off, a_len - off);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) break;

        // Output buffer full: wait for room, but never past the deadline
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0) break;
        pollfd pf;
        pf.fd = m_impl->fd;
        pf.events = POLLOUT;
        pf.revents = 0;
        ::poll(&pf, 1, static_cast<int>(left));
    }
    return off;
}

void SerialPort::purgeRx() { if (m_impl->fd >= 0) ::tcflush(m_impl->fd, TCIFLUSH); }
void SerialPort::purgeTx() { if (m_impl->fd >= 0) ::tcflush(m_impl->fd, TCOFLUSH); }

#endif // !_WIN32
