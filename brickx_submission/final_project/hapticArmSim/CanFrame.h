#pragma once

#include <cstdint>

// Plain CAN-FD frame description shared by the fdcanusb driver and the arm device.
struct CanFrame
{
    uint32_t arbitration_id = 0;
    uint8_t source = 0;
    uint8_t destination = 0;
    uint8_t data[64] = {};
    uint8_t size = 0;
    bool reply_required = false;
};
