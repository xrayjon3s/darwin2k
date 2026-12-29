#include "jsonInternal.h"

#include <locale.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef __APPLE__
#include <xlocale.h>
#endif

#include <algorithm>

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

bool isBlank(char c) { return c == ' ' || c == '\t' || c == '\r'; }

size_t skipDigits(std::string_view text, size_t i) {
  while (i < text.size() && text[i] >= '0' && text[i] <= '9') i++;
  return i;
}

bool isNumber(std::string_view text) {
  const size_t start = !text.empty() && text[0] == '-' ? 1 : 0;
  size_t i = skipDigits(text, start);
  if (i == start || (text[start] == '0' && i > start + 1)) return false;
  if (i < text.size() && text[i] == '.') {
    const size_t fraction = i + 1;
    i = skipDigits(text, fraction);
    if (i == fraction) return false;
  }
  if (i < text.size() && (text[i] == 'e' || text[i] == 'E')) {
    i++;
    if (i < text.size() && (text[i] == '+' || text[i] == '-')) i++;
    const size_t exponent = i;
    i = skipDigits(text, exponent);
    if (i == exponent) return false;
  }
  return i == text.size();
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

std::string excerpt(std::string_view text) {
  constexpr size_t kMaxLength = 40;
  std::string s;
  if (text.size() <= kMaxLength) {
    appendQuoted(text, &s);
    return s;
  }
  size_t end = kMaxLength;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    end--;  // not inside a character
  }
  appendQuoted(std::string(text.substr(0, end)) + "...", &s);
  return s;
}

bool isScalarWord(std::string_view text) {
  return text == "true" || text == "false" || text == "null" || isNumber(text);
}

bool startsComment(std::string_view text) {
  return text.substr(0, 1) == "#" || text.substr(0, 2) == "//" ||
         text.substr(0, 2) == "/*";
}

bool readsAsScalar(std::string_view line) {
  size_t end = 0;
  while (end < line.size() && line[end] != ',' && line[end] != ']' &&
         line[end] != '}' && !startsComment(line.substr(end))) {
    end++;
  }
  while (end > 0 && isBlank(line[end - 1])) end--;
  return isScalarWord(line.substr(0, end));
}

bool looksLikeMember(std::string_view text) {
  const size_t keyEnd = std::min(text.find_first_of(" \t,:[]{}"), text.size());
  const size_t colon = text.find_first_not_of(" \t", keyEnd);
  // http://... is not a member.
  return keyEnd > 0 && colon != std::string_view::npos && text[colon] == ':' &&
         text.substr(colon + 1, 2) != "//";
}

const char *swallowedByString(std::string_view text) {
  int depth = 0;
  for (size_t i = 0; i < text.size(); i++) {
    const char c = text[i];
    if (i > 0 && isBlank(text[i - 1]) && startsComment(text.substr(i))) {
      return "what looks like a comment";
    }
    if (c == '[' || c == '{') depth++;
    if ((c == ']' || c == '}') && --depth < 0) return "a closing bracket";
    if (c == ',') {
      const size_t next = text.find_first_not_of(" \t", i + 1);
      if (next == std::string_view::npos) return "a comma at the end";
      if (looksLikeMember(text.substr(next))) {
        return "what looks like another member";
      }
    }
  }
  return nullptr;
}

}  // namespace internal
}  // namespace json
