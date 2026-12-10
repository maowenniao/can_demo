#include "modbus_rtu.h"

namespace modbus {

uint16_t crc16(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

static std::vector<uint8_t> with_crc(std::vector<uint8_t> pdu, CrcOrder order) {
  const uint16_t crc = crc16(pdu.data(), pdu.size());
  const uint8_t lo = static_cast<uint8_t>(crc & 0xFF);
  const uint8_t hi = static_cast<uint8_t>((crc >> 8) & 0xFF);
  if (order == kCrcHighFirst) {
    pdu.push_back(hi);
    pdu.push_back(lo);
  } else {
    pdu.push_back(lo);
    pdu.push_back(hi);
  }
  return pdu;
}

static std::vector<uint8_t> read_regs(uint8_t station, uint8_t func, uint16_t reg, uint16_t count,
                                      CrcOrder order) {
  std::vector<uint8_t> pdu = {
      station,
      func,
      static_cast<uint8_t>((reg >> 8) & 0xFF),
      static_cast<uint8_t>(reg & 0xFF),
      static_cast<uint8_t>((count >> 8) & 0xFF),
      static_cast<uint8_t>(count & 0xFF),
  };
  return with_crc(pdu, order);
}

std::vector<uint8_t> read_holding(uint8_t station, uint16_t reg, uint16_t count, CrcOrder order) {
  return read_regs(station, 0x03, reg, count, order);
}

std::vector<uint8_t> read_input(uint8_t station, uint16_t reg, uint16_t count, CrcOrder order) {
  return read_regs(station, 0x04, reg, count, order);
}

std::vector<uint8_t> write_single(uint8_t station, uint16_t reg, uint16_t value, CrcOrder order) {
  std::vector<uint8_t> pdu = {
      station,
      0x06,
      static_cast<uint8_t>((reg >> 8) & 0xFF),
      static_cast<uint8_t>(reg & 0xFF),
      static_cast<uint8_t>((value >> 8) & 0xFF),
      static_cast<uint8_t>(value & 0xFF),
  };
  return with_crc(pdu, order);
}

std::vector<uint8_t> write_multiple(uint8_t station, uint16_t reg, const uint8_t* data, size_t nbytes,
                                   CrcOrder order) {
  const uint16_t count = static_cast<uint16_t>(nbytes / 2);
  std::vector<uint8_t> pdu = {
      station,
      0x10,
      static_cast<uint8_t>((reg >> 8) & 0xFF),
      static_cast<uint8_t>(reg & 0xFF),
      static_cast<uint8_t>((count >> 8) & 0xFF),
      static_cast<uint8_t>(count & 0xFF),
      static_cast<uint8_t>(nbytes & 0xFF),
  };
  if (data != nullptr && nbytes > 0) {
    pdu.insert(pdu.end(), data, data + nbytes);
  }
  return with_crc(pdu, order);
}

bool crc_ok(const uint8_t* frame, size_t length, CrcOrder order) {
  if (frame == nullptr || length < 4) {
    return false;
  }
  const uint16_t expect = crc16(frame, length - 2);
  const uint8_t lo = static_cast<uint8_t>(expect & 0xFF);
  const uint8_t hi = static_cast<uint8_t>((expect >> 8) & 0xFF);
  if (order == kCrcHighFirst) {
    return frame[length - 2] == hi && frame[length - 1] == lo;
  }
  return frame[length - 2] == lo && frame[length - 1] == hi;
}

bool parse_read_words(const uint8_t* frame, size_t length, uint8_t station, uint8_t function,
                      std::vector<uint16_t>& words) {
  words.clear();
  if (!crc_ok(frame, length, kCrcLowFirst) || length < 5 || frame[0] != station) {
    return false;
  }
  if (frame[1] != function) {
    return false;
  }
  const uint8_t nbytes = frame[2];
  if ((nbytes % 2) != 0 || length != static_cast<size_t>(nbytes) + 5) {
    return false;
  }
  for (uint8_t offset = 0; offset < nbytes; offset = static_cast<uint8_t>(offset + 2)) {
    const uint16_t word = static_cast<uint16_t>((frame[3 + offset] << 8) | frame[4 + offset]);
    words.push_back(word);
  }
  return true;
}

}  // namespace modbus
