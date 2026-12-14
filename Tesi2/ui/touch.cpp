#include "touch.h"

namespace {
constexpr uint16_t kTouchI2cAddress = 0x15;
constexpr uint8_t kTouchDataRegister = 0x02;
constexpr uint32_t kTouchPayloadLength = 7;
constexpr int kTouchPressEvent = 2;
} // namespace

int read_touch(int *x, int *y)
{
    if (x == nullptr || y == nullptr)
    {
        return 0;
    }

    uint8_t data_raw[kTouchPayloadLength] = {0};
    if (i2c_read(kTouchI2cAddress, kTouchDataRegister, data_raw, kTouchPayloadLength) != 0)
    {
        return 0;
    }

    const int event = data_raw[1] >> 6;
    if (event != kTouchPressEvent)
    {
        return 0;
    }

    *x = static_cast<int>(data_raw[2]) + static_cast<int>(data_raw[1] & 0x0F) * 256;
    *y = static_cast<int>(data_raw[4]) + static_cast<int>(data_raw[3] & 0x0F) * 256;
    return 1;
}

int i2c_read(uint16_t addr, uint8_t reg_addr, uint8_t *reg_data, uint32_t length)
{
    Wire.beginTransmission(addr);
    Wire.write(reg_addr);
    if (Wire.endTransmission(true) != 0)
    {
        return -1;
    }

    const uint32_t received = Wire.requestFrom(static_cast<uint8_t>(addr), static_cast<size_t>(length), true);
    if (received < length)
    {
        return -1;
    }

    for (uint32_t i = 0; i < length; ++i)
    {
        reg_data[i] = static_cast<uint8_t>(Wire.read());
    }
    return 0;
}

int i2c_write(uint8_t addr, uint8_t reg_addr, const uint8_t *reg_data, uint32_t length)
{
    Wire.beginTransmission(addr);
    Wire.write(reg_addr);
    for (uint32_t i = 0; i < length; ++i)
    {
        Wire.write(reg_data[i]);
    }
    return (Wire.endTransmission(true) == 0) ? 0 : -1;
}
