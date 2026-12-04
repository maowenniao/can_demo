#include "pd_frame.h"

#include <string.h>

namespace pd {

uint8_t checksum(const uint8_t* data, size_t length) {
  uint32_t sum = 0;
  for (size_t i = 0; i < length; ++i) {
    sum += data[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

std::vector<uint8_t> build(uint8_t addr, uint8_t func, const uint8_t* payload, size_t payload_len) {
  std::vector<uint8_t> frame;
  frame.reserve(payload_len + 5);
  frame.push_back(kHead);
  frame.push_back(addr);
  frame.push_back(func);
  frame.insert(frame.end(), payload, payload + payload_len);
  frame.push_back(checksum(frame.data(), frame.size()));
  frame.push_back(kTail);
  return frame;
}

std::vector<uint8_t> read_simple(uint8_t addr, uint8_t func) {
  return build(addr, func, nullptr, 0);
}

std::vector<uint8_t> motor_enable(uint8_t addr, uint8_t en) {
  return build(addr, kMotorEnable, &en, 1);
}

std::vector<uint8_t> stop_now(uint8_t addr) {
  return read_simple(addr, kStopNow);
}

std::vector<uint8_t> set_slave_addr(uint8_t addr, uint8_t new_addr) {
  return build(addr, kSetSlaveAddr, &new_addr, 1);
}

std::vector<uint8_t> set_can_id(uint8_t addr, uint32_t id) {
  uint8_t payload[4] = {
      static_cast<uint8_t>((id >> 24) & 0xFF),
      static_cast<uint8_t>((id >> 16) & 0xFF),
      static_cast<uint8_t>((id >> 8) & 0xFF),
      static_cast<uint8_t>(id & 0xFF),
  };
  return build(addr, kSetCanId, payload, 4);
}

std::vector<uint8_t> speed_mode(uint8_t addr, uint8_t dir, uint8_t acc, float speed_rpm) {
  uint32_t bits = 0;
  memcpy(&bits, &speed_rpm, sizeof(bits));
  uint8_t payload[6] = {
      dir,
      acc,
      static_cast<uint8_t>((bits >> 24) & 0xFF),
      static_cast<uint8_t>((bits >> 16) & 0xFF),
      static_cast<uint8_t>((bits >> 8) & 0xFF),
      static_cast<uint8_t>(bits & 0xFF),
  };
  return build(addr, kSpeedMode, payload, 6);
}

std::vector<uint8_t> position_mode(uint8_t func, uint8_t addr, uint8_t dir, uint8_t acc,
                                   uint16_t speed_rpm, uint32_t pulses) {
  uint8_t payload[9] = {
      dir,
      acc,
      static_cast<uint8_t>((speed_rpm >> 8) & 0xFF),
      static_cast<uint8_t>(speed_rpm & 0xFF),
      static_cast<uint8_t>((pulses >> 24) & 0xFF),
      static_cast<uint8_t>((pulses >> 16) & 0xFF),
      static_cast<uint8_t>((pulses >> 8) & 0xFF),
      static_cast<uint8_t>(pulses & 0xFF),
      0x00,
  };
  return build(addr, func, payload, 9);
}

bool parse_one(const uint8_t* bytes, size_t length, ParsedFrame& out) {
  out = ParsedFrame();
  if (bytes == nullptr || length < 5) {
    return false;
  }
  out.raw.assign(bytes, bytes + length);
  if (bytes[0] != kHead || bytes[length - 1] != kTail) {
    return false;
  }
  const uint8_t expect = checksum(bytes, length - 2);
  out.checksum_ok = expect == bytes[length - 2];
  out.addr = bytes[1];
  out.func = bytes[2];
  if (length > 5) {
    out.data.assign(bytes + 3, bytes + length - 2);
  }
  return out.checksum_ok;
}

std::vector<std::vector<uint8_t>> slice_can(const uint8_t* frame, size_t length, size_t chunk) {
  std::vector<std::vector<uint8_t>> parts;
  if (frame == nullptr || chunk == 0) {
    return parts;
  }
  for (size_t offset = 0; offset < length; offset += chunk) {
    size_t n = length - offset;
    if (n > chunk) {
      n = chunk;
    }
    parts.emplace_back(frame + offset, frame + offset + n);
  }
  return parts;
}

CanReassembler::CanReassembler(uint32_t silence_ms) : silence_ms_(silence_ms) {}

void CanReassembler::set_silence_ms(uint32_t silence_ms) { silence_ms_ = silence_ms; }

void CanReassembler::push(uint32_t now_ms, const uint8_t* data, size_t length) {
  if (data == nullptr || length == 0) {
    return;
  }
  buf_.insert(buf_.end(), data, data + length);
  last_ms_ = now_ms;
  have_ = true;
}

void CanReassembler::clear() {
  buf_.clear();
  have_ = false;
}

bool CanReassembler::poll(uint32_t now_ms, std::vector<uint8_t>& out) {
  if (!have_) {
    return false;
  }
  if (static_cast<uint32_t>(now_ms - last_ms_) < silence_ms_) {
    return false;
  }
  out.swap(buf_);
  buf_.clear();
  have_ = false;
  return true;
}

}  // namespace pd
