#pragma once
// Minimal read-only JSON parser for the host tools (no third-party deps).
// Supports objects, arrays, strings (incl. basic escapes + \uXXXX -> UTF-8),
// numbers, true/false/null.  Not intended as a general-purpose library.

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mini_json {

struct Value {
  enum class Type { Null, Bool, Number, String, Array, Object };
  Type type = Type::Null;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<Value> array;
  std::vector<std::pair<std::string, Value>> object;

  bool isNull() const { return type == Type::Null; }
  bool isBool() const { return type == Type::Bool; }
  bool isNumber() const { return type == Type::Number; }
  bool isString() const { return type == Type::String; }
  bool isArray() const { return type == Type::Array; }
  bool isObject() const { return type == Type::Object; }
  const std::vector<Value>& asArray() const {
    if (type != Type::Array) throw std::runtime_error("mini_json: value is not an array");
    return array;
  }
  const std::vector<std::pair<std::string, Value>>& asObject() const {
    if (type != Type::Object) throw std::runtime_error("mini_json: value is not an object");
    return object;
  }
  const Value* find(const std::string& key) const {
    if (type != Type::Object) return nullptr;
    for (const auto& kv : object) {
      if (kv.first == key) return &kv.second;
    }
    return nullptr;
  }
  const Value& operator[](const std::string& key) const {
    static const Value null_value;
    const Value* v = find(key);
    return v ? *v : null_value;
  }
  const Value& operator[](std::size_t i) const {
    if (type != Type::Array || i >= array.size()) {
      static const Value null_value;
      return null_value;
    }
    return array[i];
  }
  std::size_t size() const {
    if (type == Type::Array) return array.size();
    if (type == Type::Object) return object.size();
    return 0;
  }
  double asNumber(double fallback = 0.0) const { return type == Type::Number ? number : fallback; }
  bool asBool(bool fallback = false) const { return type == Type::Bool ? boolean : fallback; }
  const std::string& asString() const {
    static const std::string empty;
    return type == Type::String ? string : empty;
  }
};

class Parser {
 public:
  explicit Parser(const std::string& text) : s_(text) {}
  Value parse() {
    skipWs();
    Value v = parseValue();
    skipWs();
    if (pos_ != s_.size()) fail("trailing characters after JSON value");
    return v;
  }

 private:
  const std::string& s_;
  std::size_t pos_ = 0;

  [[noreturn]] void fail(const std::string& msg) const {
    throw std::runtime_error("mini_json parse error at byte " + std::to_string(pos_) + ": " + msg);
  }
  void skipWs() {
    while (pos_ < s_.size() &&
           (s_[pos_] == ' ' || s_[pos_] == '\t' || s_[pos_] == '\n' || s_[pos_] == '\r')) {
      ++pos_;
    }
  }
  char peek() const { return pos_ < s_.size() ? s_[pos_] : '\0'; }
  char get() {
    if (pos_ >= s_.size()) fail("unexpected end of input");
    return s_[pos_++];
  }
  bool consume(char c) {
    if (peek() == c) {
      ++pos_;
      return true;
    }
    return false;
  }
  void expect(char c) {
    if (!consume(c)) fail(std::string("expected '") + c + "'");
  }
  void expectLiteral(const char* lit) {
    for (const char* p = lit; *p; ++p) {
      if (get() != *p) fail(std::string("expected literal ") + lit);
    }
  }
  static void appendUtf8(std::string& out, unsigned int cp) {
    if (cp <= 0x7F) {
      out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
      out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
      out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
      out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
  }
  unsigned int parseHex4() {
    unsigned int v = 0;
    for (int i = 0; i < 4; ++i) {
      const char c = get();
      v <<= 4;
      if (c >= '0' && c <= '9') v |= static_cast<unsigned int>(c - '0');
      else if (c >= 'a' && c <= 'f') v |= static_cast<unsigned int>(c - 'a' + 10);
      else if (c >= 'A' && c <= 'F') v |= static_cast<unsigned int>(c - 'A' + 10);
      else fail("bad \\u escape");
    }
    return v;
  }
  std::string parseString() {
    expect('"');
    std::string out;
    while (true) {
      const char c = get();
      if (c == '"') break;
      if (c == '\\') {
        const char e = get();
        switch (e) {
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'b': out.push_back('\b'); break;
          case 'f': out.push_back('\f'); break;
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          case 'u': {
            unsigned int cp = parseHex4();
            if (cp >= 0xD800 && cp <= 0xDBFF && peek() == '\\') {
              // Try a UTF-16 surrogate pair.
              const std::size_t save = pos_;
              ++pos_;
              if (peek() == 'u') {
                ++pos_;
                const unsigned int low = parseHex4();
                if (low >= 0xDC00 && low <= 0xDFFF) {
                  cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
                } else {
                  pos_ = save;
                }
              } else {
                pos_ = save;
              }
            }
            appendUtf8(out, cp);
            break;
          }
          default: fail("bad escape character");
        }
      } else {
        out.push_back(c);
      }
    }
    return out;
  }
  Value parseNumber() {
    const std::size_t start = pos_;
    if (peek() == '-') ++pos_;
    while (peek() >= '0' && peek() <= '9') ++pos_;
    if (peek() == '.') {
      ++pos_;
      while (peek() >= '0' && peek() <= '9') ++pos_;
    }
    if (peek() == 'e' || peek() == 'E') {
      ++pos_;
      if (peek() == '+' || peek() == '-') ++pos_;
      while (peek() >= '0' && peek() <= '9') ++pos_;
    }
    const std::string token = s_.substr(start, pos_ - start);
    char* end = nullptr;
    const double d = std::strtod(token.c_str(), &end);
    if (end == token.c_str() || *end != '\0' || !std::isfinite(d)) fail("bad number");
    Value v;
    v.type = Value::Type::Number;
    v.number = d;
    return v;
  }
  Value parseValue() {
    skipWs();
    const char c = peek();
    if (c == '{') return parseObject();
    if (c == '[') return parseArray();
    if (c == '"') {
      Value v;
      v.type = Value::Type::String;
      v.string = parseString();
      return v;
    }
    if (c == 't') {
      expectLiteral("true");
      Value v;
      v.type = Value::Type::Bool;
      v.boolean = true;
      return v;
    }
    if (c == 'f') {
      expectLiteral("false");
      Value v;
      v.type = Value::Type::Bool;
      v.boolean = false;
      return v;
    }
    if (c == 'n') {
      expectLiteral("null");
      return Value();
    }
    if (c == '-' || (c >= '0' && c <= '9')) return parseNumber();
    fail(std::string("unexpected character '") + c + "'");
  }
  Value parseObject() {
    expect('{');
    Value v;
    v.type = Value::Type::Object;
    skipWs();
    if (consume('}')) return v;
    while (true) {
      skipWs();
      const std::string key = parseString();
      skipWs();
      expect(':');
      Value val = parseValue();
      v.object.emplace_back(key, std::move(val));
      skipWs();
      if (consume('}')) break;
      expect(',');
    }
    return v;
  }
  Value parseArray() {
    expect('[');
    Value v;
    v.type = Value::Type::Array;
    skipWs();
    if (consume(']')) return v;
    while (true) {
      v.array.push_back(parseValue());
      skipWs();
      if (consume(']')) break;
      expect(',');
    }
    return v;
  }
};

inline Value parse(const std::string& text) { return Parser(text).parse(); }

inline std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open file: " + path);
  std::ostringstream os;
  os << in.rdbuf();
  return os.str();
}

}  // namespace mini_json
