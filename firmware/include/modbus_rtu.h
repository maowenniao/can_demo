#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

namespace modbus {

enum CrcOrder {
  kCrcLowFirst = 0,
  kCrcHighFirst = 1,
};

uint16_t crc16(const uint8_t* data, size_t length);

std::vector<uint8_t> read_holding(uint8_t station, uint16_t reg, uint16_t count, CrcOrder order);
std::vector<uint8_t> read_input(uint8_t station, uint16_t reg, uint16_t count, CrcOrder order);
std::vector<uint8_t> write_single(uint8_t station, uint16_t reg, uint16_t value, CrcOrder order);
std::vector<uint8_t> write_multiple(uint8_t station, uint16_t reg, const uint8_t* data, size_t nbytes,
                                   CrcOrder order);

bool crc_ok(const uint8_t* frame, size_t length, CrcOrder order);

}  // namespace modbus
