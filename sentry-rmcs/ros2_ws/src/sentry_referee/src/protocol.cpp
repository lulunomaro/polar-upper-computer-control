#include "sentry_referee/protocol.hpp"

namespace sentry_referee {

uint8_t crc8(const uint8_t* data, size_t len, uint8_t init) {
    uint8_t crc = init;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = static_cast<uint8_t>((crc & 0x01) ? ((crc >> 1) ^ 0x8C) : (crc >> 1));
    }
    return crc;
}

uint16_t crc16(const uint8_t* data, size_t len, uint16_t init) {
    uint16_t crc = init;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b)
            crc = static_cast<uint16_t>((crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1));
    }
    return crc;
}

bool verify_frame(const uint8_t* frame, size_t len) {
    if (len < kHeaderLen + 4)
        return false;
    if (crc8(frame, 4) != frame[4])
        return false;
    const uint16_t expect = static_cast<uint16_t>(frame[len - 2] | (frame[len - 1] << 8));
    return crc16(frame, len - 2) == expect;
}

}  // namespace sentry_referee