#include "jsonInternal.h"

#include <locale.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef __APPLE__
#include <xlocale.h>
#endif

namespace json {
namespace internal {

namespace {

// libstdc++ before version 11 has no std::from_chars or std::to_chars for
// floating point, so strtod and snprintf are used with an explicit locale.
locale_t cLocale() {
  static const locale_t locale =
      newlocale(LC_ALL_MASK, "C", static_cast<locale_t>(nullptr));
  return locale;
}

class ScopedCLocale {
 public:
  ScopedCLocale() : previous_(uselocale(cLocale())) {}
  ~ScopedCLocale() { uselocale(previous_); }
  ScopedCLocale(const ScopedCLocale &) = delete;
  ScopedCLocale &operator=(const ScopedCLocale &) = delete;

 private:
  locale_t previous_;
};

bool isIdentifier(std::string_view s) {
  if (s.empty() || (s[0] >= '0' && s[0] <= '9')) return false;
  for (char c : s) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9') || c == '_' || c == '-';
    if (!ok) return false;
  }
  return true;
}

}  // namespace

size_t findInvalidUtf8(std::string_view text) {
  const size_t n = text.size();
  size_t i = 0;
  while (i < n) {
    const unsigned char lead = text[i];
    if (lead < 0x80) {
      i++;
      continue;
    }
    size_t length;
    // Range of the second byte; the remaining ones are always 80..BF.
    unsigned char low = 0x80;
    unsigned char high = 0xBF;
    if (lead >= 0xC2 && lead <= 0xDF) {
      length = 2;
    } else if (lead >= 0xE0 && lead <= 0xEF) {
      length = 3;
      if (lead == 0xE0) low = 0xA0;   // overlong
      if (lead == 0xED) high = 0x9F;  // surrogates
    } else if (lead >= 0xF0 && lead <= 0xF4) {
      length = 4;
      if (lead == 0xF0) low = 0x90;   // overlong
      if (lead == 0xF4) high = 0x8F;  // above U+10FFFF
    } else {
      return i;
    }
    if (n - i < length) return i;
    for (size_t k = 1; k < length; k++) {
      const unsigned char c = text[i + k];
      if (c < low || c > high) return i;
      low = 0x80;
      high = 0xBF;
    }
    i += length;
  }
  return std::string_view::npos;
}

double textToDouble(const std::string &text) {
  return strtod_l(text.c_str(), nullptr, cLocale());
}

std::string doubleToText(double d) {
  char buf[40];
  {
    const ScopedCLocale scope;
    for (int digits = 15; digits <= 17; digits++) {
      snprintf(buf, sizeof(buf), "%.*g", digits, d);
      if (textToDouble(buf) == d) break;
    }
  }
  std::string s = buf;
  if (s.find_first_of(".e") == std::string::npos) s += ".0";
  return s;
}

std::string keySegment(std::string_view key) {
  if (isIdentifier(key)) return "." + std::string(key);
  std::string s = "[";
  appendQuoted(key, &s);
  return s + "]";
}

std::string indexSegment(size_t index) {
  return "[" + std::to_string(index) + "]";
}

std::string joinedPath(const std::string &segments) {
  return segments.empty() || segments[0] != '.' ? segments : segments.substr(1);
}

void appendQuoted(std::string_view text, std::string *out) {
  out->push_back('"');
  for (char c : text) {
    switch (c) {
      case '"':
        *out += "\\\"";
        break;
      case '\\':
        *out += "\\\\";
        break;
      case '\b':
        *out += "\\b";
        break;
      case '\f':
        *out += "\\f";
        break;
      case '\n':
        *out += "\\n";
        break;
      case '\r':
        *out += "\\r";
        break;
      case '\t':
        *out += "\\t";
        break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
          *out += buf;
        } else {
          out->push_back(c);
        }
    }
  }
  out->push_back('"');
}

}  // namespace internal
}  // namespace json
