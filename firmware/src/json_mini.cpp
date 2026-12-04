#include "json_mini.h"

#include <stdlib.h>

#include <cctype>

namespace jsonmini {
namespace {

void skip(const std::string& text, size_t& i) {
  while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i]))) {
    ++i;
  }
}

bool parse_string(const std::string& text, size_t& i, std::string& out) {
  if (i >= text.size() || text[i] != '"') {
    return false;
  }
  ++i;
  out.clear();
  while (i < text.size()) {
    char c = text[i++];
    if (c == '"') {
      return true;
    }
    if (c == '\\' && i < text.size()) {
      char e = text[i++];
      if (e == 'n') {
        out.push_back('\n');
      } else if (e == 't') {
        out.push_back('\t');
      } else {
        out.push_back(e);
      }
    } else {
      out.push_back(c);
    }
  }
  return false;
}

}  // namespace

bool Object::parse(const std::string& text) {
  raw_.clear();
  error_.clear();
  size_t i = 0;
  skip(text, i);
  if (i >= text.size() || text[i] != '{') {
    error_ = "需要 JSON 对象";
    return false;
  }
  ++i;
  skip(text, i);
  if (i < text.size() && text[i] == '}') {
    return true;
  }
  while (i < text.size()) {
    skip(text, i);
    std::string key;
    if (!parse_string(text, i, key)) {
      error_ = "对象键必须是字符串";
      return false;
    }
    skip(text, i);
    if (i >= text.size() || text[i] != ':') {
      error_ = "键后缺少冒号";
      return false;
    }
    ++i;
    skip(text, i);
    if (i >= text.size()) {
      error_ = "缺少值";
      return false;
    }
    std::string value;
    if (text[i] == '"') {
      std::string decoded;
      if (!parse_string(text, i, decoded)) {
        error_ = "字符串没有结束";
        return false;
      }
      value = std::string("\"") + decoded + "\"";
    } else {
      size_t start = i;
      while (i < text.size() && text[i] != ',' && text[i] != '}' &&
             !std::isspace(static_cast<unsigned char>(text[i]))) {
        ++i;
      }
      value = text.substr(start, i - start);
      if (value.empty()) {
        error_ = "空值";
        return false;
      }
    }
    raw_[key] = value;
    skip(text, i);
    if (i < text.size() && text[i] == ',') {
      ++i;
      continue;
    }
    if (i < text.size() && text[i] == '}') {
      return true;
    }
    error_ = "对象没有正确结束";
    return false;
  }
  error_ = "对象被截断";
  return false;
}

bool Object::has(const std::string& key) const { return raw_.find(key) != raw_.end(); }

bool Object::is_null(const std::string& key) const {
  auto it = raw_.find(key);
  return it != raw_.end() && it->second == "null";
}

bool Object::boolean(const std::string& key, bool& out) const {
  auto it = raw_.find(key);
  if (it == raw_.end()) {
    return false;
  }
  if (it->second == "true") {
    out = true;
    return true;
  }
  if (it->second == "false") {
    out = false;
    return true;
  }
  return false;
}

bool Object::number(const std::string& key, double& out) const {
  auto it = raw_.find(key);
  if (it == raw_.end() || it->second.empty() || it->second[0] == '"') {
    return false;
  }
  char* end = nullptr;
  out = strtod(it->second.c_str(), &end);
  return end != it->second.c_str() && end != nullptr && *end == '\0';
}

std::string Object::str(const std::string& key) const {
  auto it = raw_.find(key);
  if (it == raw_.end() || it->second.size() < 2 || it->second.front() != '"') {
    return "";
  }
  return it->second.substr(1, it->second.size() - 2);
}

std::string escape(const std::string& text) {
  std::string out;
  for (char c : text) {
    if (c == '"' || c == '\\') {
      out.push_back('\\');
    }
    out.push_back(c);
  }
  return out;
}

std::string hex_of(const uint8_t* data, size_t length) {
  static const char* kHex = "0123456789ABCDEF";
  std::string out;
  out.resize(length * 2);
  for (size_t i = 0; i < length; ++i) {
    out[i * 2] = kHex[data[i] >> 4];
    out[i * 2 + 1] = kHex[data[i] & 0x0F];
  }
  return out;
}

}  // namespace jsonmini
