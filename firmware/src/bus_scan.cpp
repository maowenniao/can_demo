#include "bus_scan.h"

#include "modbus_rtu.h"

#include <sstream>

namespace busscan {
namespace {

constexpr modbus::CrcOrder kCrc = modbus::kCrcLowFirst;

const char* link_name(hostcmd::LinkState state) {
  switch (state) {
    case hostcmd::kLinkUp:
      return "online";
    case hostcmd::kLinkDown:
      return "offline";
    case hostcmd::kLinkUnconfigured:
      return "unconfigured";
    default:
      return "unknown";
  }
}

const char* platform_name(const hostcmd::Runtime& runtime, int index) {
  const hostcmd::LinkState step = runtime.stepper_link[index];
  const hostcmd::LinkState servo = runtime.servo_link[index];
  const bool step_known = step == hostcmd::kLinkUp || step == hostcmd::kLinkDown;
  const bool servo_known = servo == hostcmd::kLinkUp || servo == hostcmd::kLinkDown;
  if (step_known && servo_known) {
    if (step == hostcmd::kLinkUp && servo == hostcmd::kLinkUp) {
      return "online";
    }
    if (step == hostcmd::kLinkDown && servo == hostcmd::kLinkDown) {
      return "absent";
    }
    return "fault";
  }
  return "unknown";
}

const char* gimbal_name(int index) {
  static const char* names[] = {"G1", "G2", "G3", "G4"};
  return names[index];
}

void append_id(std::ostringstream& out, bool& any, int ident) {
  if (any) {
    out << ',';
  }
  any = true;
  out << ident;
}

void remember(hostcmd::LinkState state, int ident, std::ostringstream& online, bool& any_on,
              std::ostringstream& offline, bool& any_off, std::ostringstream& unconfigured, bool& any_un) {
  if (state == hostcmd::kLinkUp) {
    append_id(online, any_on, ident);
  } else if (state == hostcmd::kLinkDown) {
    append_id(offline, any_off, ident);
  } else if (state == hostcmd::kLinkUnconfigured) {
    append_id(unconfigured, any_un, ident);
  }
}

}  // namespace

std::string devices_json(const hostcmd::Runtime& runtime) {
  std::ostringstream online;
  std::ostringstream offline;
  std::ostringstream unconfigured;
  std::ostringstream stations;
  std::ostringstream platforms;
  bool any_on = false;
  bool any_off = false;
  bool any_un = false;
  stations << '[';
  platforms << '[';
  for (int i = 0; i < 4; ++i) {
    const int step_id = runtime.gimbal[i].stepper_station;
    const int servo_id = runtime.gimbal[i].servo_station;
    const hostcmd::LinkState step = runtime.stepper_link[i];
    const hostcmd::LinkState servo = runtime.servo_link[i];
    if (i != 0) {
      stations << ',';
      platforms << ',';
    }
    stations << "{\"id\":" << step_id << ",\"role\":\"stepper\",\"gimbal\":" << (i + 1) << ",\"state\":\""
             << link_name(step) << "\"},{\"id\":" << servo_id
             << ",\"role\":\"servo\",\"gimbal\":" << (i + 1) << ",\"state\":\"" << link_name(servo)
             << "\",\"reg\":";
    if (runtime.gimbal[i].position_reg_set) {
      stations << runtime.gimbal[i].position_reg;
    } else {
      stations << "null";
    }
    stations << '}';
    remember(step, step_id, online, any_on, offline, any_off, unconfigured, any_un);
    remember(servo, servo_id, online, any_on, offline, any_off, unconfigured, any_un);
    platforms << "{\"gimbal\":" << (i + 1) << ",\"state\":\"" << platform_name(runtime, i)
              << "\",\"stepper\":" << step_id << ",\"servo\":" << servo_id << '}';
  }
  stations << ']';
  platforms << ']';
  std::ostringstream out;
  out << "{\"evt\":\"devices\",\"online\":[" << online.str() << "],\"offline\":[" << offline.str()
      << "],\"unconfigured\":[" << unconfigured.str()
      << "],\"stations\":" << stations.str() << ",\"platforms\":" << platforms.str()
      << ",\"probe\":{\"stepper_fc\":4,\"stepper_reg\":47,\"servo_fc\":3,\"attempts\":" << kProbeAttempts
      << "}}";
  return out.str();
}

constexpr int kLinkMissLimit = 3;

bool note_station(hostcmd::Runtime& runtime, uint8_t station, bool up) {
  if (station == 0) {
    return false;
  }
  bool changed = false;
  for (int i = 0; i < 4; ++i) {
    if (runtime.gimbal[i].stepper_station == station) {
      if (up) {
        runtime.stepper_miss[i] = 0;
        if (runtime.stepper_link[i] != hostcmd::kLinkUp) {
          runtime.stepper_link[i] = hostcmd::kLinkUp;
          changed = true;
        }
      } else if (runtime.stepper_miss[i] < 255) {
        ++runtime.stepper_miss[i];
        if (runtime.stepper_miss[i] >= kLinkMissLimit && runtime.stepper_link[i] != hostcmd::kLinkDown) {
          runtime.stepper_link[i] = hostcmd::kLinkDown;
          changed = true;
        }
      }
    }
    if (runtime.gimbal[i].servo_station == station) {
      if (up) {
        runtime.servo_miss[i] = 0;
        if (runtime.servo_link[i] != hostcmd::kLinkUp) {
          runtime.servo_link[i] = hostcmd::kLinkUp;
          changed = true;
        }
      } else if (runtime.servo_miss[i] < 255) {
        ++runtime.servo_miss[i];
        if (runtime.servo_miss[i] >= kLinkMissLimit && runtime.servo_link[i] != hostcmd::kLinkDown) {
          runtime.servo_link[i] = hostcmd::kLinkDown;
          changed = true;
        }
      }
    }
  }
  return changed;
}

bool note_reply(hostcmd::Runtime& runtime, uint8_t station, const std::vector<uint8_t>& frame) {
  const bool up = station != 0 && frame.size() >= 4 && frame[0] == station &&
                  modbus::crc_ok(frame.data(), frame.size(), kCrc);
  return note_station(runtime, station, up);
}

bool blocked(const hostcmd::Runtime& runtime, int index, bool servo, std::string& code, std::string& message) {
  if (index < 0 || index > 3) {
    return false;
  }
  const hostcmd::LinkState step = runtime.stepper_link[index];
  const hostcmd::LinkState servo_state = runtime.servo_link[index];
  const bool step_known = step == hostcmd::kLinkUp || step == hostcmd::kLinkDown;
  const bool servo_known = servo_state == hostcmd::kLinkUp || servo_state == hostcmd::kLinkDown;
  if (step_known && servo_known && step == hostcmd::kLinkDown && servo_state == hostcmd::kLinkDown) {
    code = "platform_offline";
    message = std::string(gimbal_name(index)) + " 未接入，不下发运动、校准或设置零位";
    return true;
  }
  if (step_known && servo_known && step != servo_state) {
    code = "platform_fault";
    message = std::string(gimbal_name(index)) + " 只有一台设备应答，接线或站号异常，已锁定";
    return true;
  }
  const hostcmd::LinkState mine = servo ? servo_state : step;
  if (mine == hostcmd::kLinkDown) {
    code = "platform_offline";
    message = std::string(gimbal_name(index)) + " 的这台设备未接入，不下发";
    return true;
  }
  return false;
}

void Scanner::publish(const hostcmd::Runtime& runtime) {
  event_ = devices_json(runtime);
  event_ready_ = true;
}

void Scanner::finish(hostcmd::Runtime& runtime) {
  active_ = false;
  waiting_ = false;
  runtime.scanning = false;
  publish(runtime);
}

void Scanner::advance(hostcmd::Runtime& runtime) {
  ++index_;
  attempts_left_ = kProbeAttempts;
  if (index_ >= jobs_.size()) {
    finish(runtime);
  }
}

void Scanner::start(hostcmd::Runtime& runtime) {
  jobs_.clear();
  index_ = 0;
  attempts_left_ = kProbeAttempts;
  waiting_ = false;
  active_ = true;
  runtime.scanning = true;
  for (int i = 0; i < 4; ++i) {
    const uint8_t step = runtime.gimbal[i].stepper_station;
    if (step >= 1) {
      runtime.stepper_link[i] = hostcmd::kLinkUnknown;
      Job job;
      job.station = step;
      job.index = i;
      job.servo = false;
      job.function = 0x04;
      job.reg = kStepperProbeReg;
      jobs_.push_back(job);
    } else {
      runtime.stepper_link[i] = hostcmd::kLinkDown;
    }
    const int servo = runtime.gimbal[i].servo_station;
    if (runtime.gimbal[i].position_reg_set && servo >= 1 && servo <= 253) {
      runtime.servo_link[i] = hostcmd::kLinkUnknown;
      Job job;
      job.station = static_cast<uint8_t>(servo);
      job.index = i;
      job.servo = true;
      job.function = 0x03;
      job.reg = runtime.gimbal[i].position_reg;
      jobs_.push_back(job);
    } else {
      runtime.servo_link[i] = hostcmd::kLinkUnconfigured;
    }
  }
  if (jobs_.empty()) {
    finish(runtime);
    return;
  }
  publish(runtime);
}

void Scanner::abort(hostcmd::Runtime& runtime) {
  if (!active_ && !waiting_) {
    runtime.scanning = false;
    return;
  }
  active_ = false;
  waiting_ = false;
  runtime.scanning = false;
  publish(runtime);
}

bool Scanner::next_frame(std::vector<uint8_t>& frame) {
  if (!active_ || waiting_ || index_ >= jobs_.size()) {
    return false;
  }
  const Job& job = jobs_[index_];
  if (job.function == 0x04) {
    frame = modbus::read_input(job.station, job.reg, 1, kCrc);
  } else if (job.function == 0x03) {
    frame = modbus::read_holding(job.station, job.reg, 1, kCrc);
  } else {
    return false;
  }
  if (attempts_left_ > 0) {
    --attempts_left_;
  }
  waiting_ = true;
  return true;
}

void Scanner::on_reply(hostcmd::Runtime& runtime, const std::vector<uint8_t>& frame) {
  if (!waiting_ || index_ >= jobs_.size()) {
    return;
  }
  const Job& job = jobs_[index_];
  const bool up = frame.size() >= 4 && frame[0] == job.station && modbus::crc_ok(frame.data(), frame.size(), kCrc);
  if (!up) {
    on_timeout(runtime);
    return;
  }
  waiting_ = false;
  if (job.servo) {
    runtime.servo_link[job.index] = hostcmd::kLinkUp;
  } else {
    runtime.stepper_link[job.index] = hostcmd::kLinkUp;
  }
  advance(runtime);
}

void Scanner::on_timeout(hostcmd::Runtime& runtime) {
  if (!waiting_ || index_ >= jobs_.size()) {
    return;
  }
  waiting_ = false;
  if (attempts_left_ > 0) {
    return;
  }
  const Job& job = jobs_[index_];
  if (job.servo) {
    runtime.servo_link[job.index] = hostcmd::kLinkDown;
  } else {
    runtime.stepper_link[job.index] = hostcmd::kLinkDown;
  }
  advance(runtime);
}

bool Scanner::take_event(std::string& json) {
  if (!event_ready_) {
    return false;
  }
  event_ready_ = false;
  json = event_;
  return true;
}

}  // namespace busscan
