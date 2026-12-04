#pragma once

#include <stddef.h>
#include <stdint.h>

#include <map>
#include <string>

namespace jsonmini {

class Object {
 public:
  bool parse(const std::string& text);
  bool has(const std::string& key) const;
  bool is_null(const std::string& key) const;
  bool boolean(const std::string& key, bool& out) const;
  bool number(const std::string& key, double& out) const;
  std::string str(const std::string& key) const;
  const std::string& error() const { return error_; }

 private:
  std::map<std::string, std::string> raw_;
  std::string error_;
};

std::string escape(const std::string& text);
std::string hex_of(const uint8_t* data, size_t length);

}  // namespace jsonmini
