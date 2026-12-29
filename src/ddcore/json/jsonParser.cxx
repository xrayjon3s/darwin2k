#include "jsonParser.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <memory>
#include <system_error>

#include "jsonInternal.h"

namespace json {

namespace {

bool isDigit(char c) { return c >= '0' && c <= '9'; }

bool isWordChar(char c) {
  return isDigit(c) || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         c == '_';
}

/// Line and column of an offset that only moves forward.
class PositionTracker {
 public:
  explicit PositionTracker(std::string_view text) : text_(text) {}

  void advanceTo(size_t offset) {
    for (; offset_ < offset; offset_++) {
      const char c = text_[offset_];
      const bool crlf =
          c == '\r' && offset_ + 1 < text_.size() && text_[offset_ + 1] == '\n';
      if (c == '\n' || (c == '\r' && !crlf)) {
        line_++;
        column_ = 1;
      } else if ((static_cast<unsigned char>(c) & 0xC0) != 0x80) {
        column_++;  // not a UTF-8 continuation byte
      }
    }
  }

  int line() const { return line_; }
  int column() const { return column_; }

 private:
  std::string_view text_;
  size_t offset_ = 0;
  int line_ = 1;
  int column_ = 1;
};

void appendUtf8(unsigned codePoint, std::string *out) {
  const auto add = [out](unsigned byte) {
    out->push_back(static_cast<char>(byte));
  };
  if (codePoint < 0x80) {
    add(codePoint);
  } else if (codePoint < 0x800) {
    add(0xC0 | codePoint >> 6);
    add(0x80 | (codePoint & 0x3F));
  } else if (codePoint < 0x10000) {
    add(0xE0 | codePoint >> 12);
    add(0x80 | (codePoint >> 6 & 0x3F));
    add(0x80 | (codePoint & 0x3F));
  } else {
    add(0xF0 | codePoint >> 18);
    add(0x80 | (codePoint >> 12 & 0x3F));
    add(0x80 | (codePoint >> 6 & 0x3F));
    add(0x80 | (codePoint & 0x3F));
  }
}

/** Recursive descent parser. The functions return false after calling fail(),
 * and all of them leave pos_ after what they have read. */
class Parser {
 public:
  Parser(std::string_view text, const ParseOptions &options, Error *error)
      : text_(text),
        options_(options),
        maxDepth_(std::min(options.maxDepth, internal::kNestingLimit)),
        error_(error),
        position_(text) {}

  bool parseDocument(Value *out) {
    const size_t bad = internal::findInvalidUtf8(text_);
    if (bad != std::string_view::npos) {
      return fail(bad, "invalid UTF-8 (is the file in another encoding?)");
    }
    if (text_.substr(0, 3) == "\xEF\xBB\xBF") {  // byte order mark
      text_.remove_prefix(3);
      position_ = PositionTracker(text_);
    }
    if (!skipSpace() || !parseValue(out, 0) || !skipSpace()) return false;
    if (!atEnd()) {
      return fail(pos_, "expected end of input, found " + describe(pos_));
    }
    return true;
  }

 private:
  bool atEnd() const { return pos_ >= text_.size(); }
  char peek(size_t ahead = 0) const {
    return pos_ + ahead < text_.size() ? text_[pos_ + ahead] : '\0';
  }
  bool accept(char c) {
    if (atEnd() || text_[pos_] != c) return false;
    pos_++;
    return true;
  }

  bool fail(size_t offset, const std::string &message) {
    if (error_) {
      PositionTracker position(text_);
      position.advanceTo(offset);
      *error_ = Error();
      error_->line = position.line();
      error_->column = position.column();
      error_->message = message;
    }
    return false;
  }

  int lineOf(size_t offset) const {
    PositionTracker position(text_);
    position.advanceTo(offset);
    return position.line();
  }

  /// The character at the offset, for messages.
  std::string describe(size_t offset) const {
    if (offset >= text_.size()) return "end of input";
    const unsigned char c = text_[offset];
    if (c < 0x20 || c == 0x7F) {
      char buf[8];
      snprintf(buf, sizeof(buf), "U+%04X", static_cast<unsigned>(c));
      return buf;
    }
    size_t end = offset + 1;
    while (end < text_.size() &&
           (static_cast<unsigned char>(text_[end]) & 0xC0) == 0x80) {
      end++;
    }
    return "'" + std::string(text_.substr(offset, end - offset)) + "'";
  }

  bool skipSpace() {
    while (!atEnd()) {
      const char c = peek();
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
        pos_++;
      } else if (c == '/' && (peek(1) == '/' || peek(1) == '*')) {
        if (!options_.allowComments) {
          return fail(pos_, "comments are not allowed here");
        }
        if (peek(1) == '/') {
          while (!atEnd() && peek() != '\n' && peek() != '\r') pos_++;
        } else {
          const size_t end = text_.find("*/", pos_ + 2);
          if (end == std::string_view::npos) {
            return fail(pos_, "comment is not closed");
          }
          pos_ = end + 2;
        }
      } else {
        break;
      }
    }
    return true;
  }

  bool parseValue(Value *out, int depth) {
    position_.advanceTo(pos_);
    const int line = position_.line();
    const int column = position_.column();
    if (!parseAnyType(out, depth)) return false;
    out->setPosition(line, column);
    return true;
  }

  bool parseAnyType(Value *out, int depth) {
    const char c = peek();
    if (c == '{' || c == '[') {
      if (depth >= maxDepth_) {
        return fail(pos_, "nested more than " + std::to_string(maxDepth_) +
                              " levels deep");
      }
      return c == '{' ? parseObject(out, depth + 1)
                      : parseArray(out, depth + 1);
    }
    if (c == '"') {
      std::string s;
      if (!parseString(&s)) return false;
      *out = Value(std::move(s));
      return true;
    }
    if (c == '-' || isDigit(c)) return parseNumber(out);
    if (isWordChar(c)) return parseWord(out);
    if (c == '\'') return fail(pos_, "strings need double quotes");
    return fail(pos_, "expected a value, found " + describe(pos_));
  }

  bool parseWord(Value *out) {
    const size_t start = pos_;
    while (isWordChar(peek())) pos_++;
    const std::string_view word = text_.substr(start, pos_ - start);
    if (word == "null") {
      *out = Value();
    } else if (word == "true") {
      *out = Value(true);
    } else if (word == "false") {
      *out = Value(false);
    } else {
      return fail(start, "unexpected word '" + std::string(word) +
                             "' (strings need double quotes)");
    }
    return true;
  }

  bool parseNumber(Value *out) {
    const size_t start = pos_;
    accept('-');
    if (!isDigit(peek())) {
      return fail(pos_, "expected a digit after '-', found " + describe(pos_));
    }
    if (accept('0')) {
      if (isDigit(peek())) {
        return fail(start, "numbers must not have leading zeros");
      }
    } else {
      skipDigits();
    }
    bool isInteger = true;
    if (accept('.')) {
      isInteger = false;
      if (!isDigit(peek())) {
        return fail(pos_, "expected a digit after the decimal point, found " +
                              describe(pos_));
      }
      skipDigits();
    }
    if (accept('e') || accept('E')) {
      isInteger = false;
      if (!accept('+')) accept('-');
      if (!isDigit(peek())) {
        return fail(
            pos_, "expected a digit in the exponent, found " + describe(pos_));
      }
      skipDigits();
    }
    if (isWordChar(peek()) || peek() == '.') {
      return fail(pos_, "unexpected " + describe(pos_) + " in a number");
    }

    const std::string number(text_.substr(start, pos_ - start));
    if (isInteger) {
      int64_t i = 0;
      const auto result =
          std::from_chars(number.data(), number.data() + number.size(), i);
      if (result.ec != std::errc()) {
        return fail(start,
                    "integer does not fit in 64 bits (add .0 for a "
                    "floating-point number)");
      }
      *out = Value(i);
    } else {
      const double d = internal::textToDouble(number);
      if (!std::isfinite(d)) {
        return fail(start, "number is too large for a double");
      }
      *out = Value(d);
    }
    return true;
  }

  void skipDigits() {
    while (isDigit(peek())) pos_++;
  }

  bool parseString(std::string *out) {
    const size_t start = pos_;
    pos_++;  // opening quote
    while (true) {
      const size_t plain = pos_;
      while (!atEnd() && peek() != '"' && peek() != '\\' &&
             static_cast<unsigned char>(peek()) >= 0x20) {
        pos_++;
      }
      out->append(text_.data() + plain, pos_ - plain);
      if (atEnd() || peek() == '\n' || peek() == '\r') {
        return fail(start, "string is not closed on the same line");
      }
      if (accept('"')) return true;
      if (peek() != '\\') {
        return fail(pos_, "control character " + describe(pos_) +
                              " has to be escaped in a string");
      }
      if (!parseEscape(out)) return false;
    }
  }

  bool parseEscape(std::string *out) {
    const size_t start = pos_;
    pos_++;  // backslash
    const char c = peek();
    switch (c) {
      case '"':
      case '\\':
      case '/':
        out->push_back(c);
        break;
      case 'b':
        out->push_back('\b');
        break;
      case 'f':
        out->push_back('\f');
        break;
      case 'n':
        out->push_back('\n');
        break;
      case 'r':
        out->push_back('\r');
        break;
      case 't':
        out->push_back('\t');
        break;
      case 'u':
        pos_++;
        return parseUnicodeEscape(start, out);
      default:
        return fail(start,
                    "unknown escape: backslash followed by " + describe(pos_));
    }
    pos_++;
    return true;
  }

  bool parseUnicodeEscape(size_t start, std::string *out) {
    unsigned codePoint;
    if (!parseHex4(start, &codePoint)) return false;
    if (codePoint >= 0xDC00 && codePoint <= 0xDFFF) {
      return fail(start,
                  "\\u escape is the second half of a surrogate pair "
                  "without the first");
    }
    if (codePoint >= 0xD800 && codePoint <= 0xDBFF) {
      const size_t second = pos_;
      unsigned low = 0;
      if (accept('\\') && accept('u') && !parseHex4(second, &low)) return false;
      if (low < 0xDC00 || low > 0xDFFF) {
        return fail(start,
                    "\\u escape is the first half of a surrogate pair "
                    "without the second");
      }
      codePoint = 0x10000 + ((codePoint - 0xD800) << 10) + (low - 0xDC00);
    }
    appendUtf8(codePoint, out);
    return true;
  }

  bool parseHex4(size_t escapeStart, unsigned *value) {
    *value = 0;
    for (int i = 0; i < 4; i++, pos_++) {
      const char c = peek();
      unsigned digit;
      if (isDigit(c)) {
        digit = c - '0';
      } else if (c >= 'a' && c <= 'f') {
        digit = c - 'a' + 10;
      } else if (c >= 'A' && c <= 'F') {
        digit = c - 'A' + 10;
      } else {
        return fail(escapeStart, "\\u needs four hexadecimal digits");
      }
      *value = *value * 16 + digit;
    }
    return true;
  }

  /** Reads what follows an element: a comma, the closing bracket, or both if
   * trailing commas are allowed. Sets *done after the closing bracket. */
  bool parseSeparator(size_t open, char close, bool *done) {
    if (!skipSpace()) return false;
    const size_t comma = pos_;
    const bool hasComma = accept(',');
    if (hasComma && !skipSpace()) return false;
    if (atEnd()) return failUnclosed(open);
    if (accept(close)) {
      if (hasComma && !options_.allowTrailingCommas) {
        return fail(comma, std::string("comma before '") + close +
                               "' is not allowed here");
      }
      *done = true;
      return true;
    }
    if (!hasComma) {
      return fail(pos_, std::string("expected ',' or '") + close + "', found " +
                            describe(pos_));
    }
    return true;
  }

  bool failUnclosed(size_t open) {
    return fail(pos_, "unexpected end of input: " + describe(open) +
                          " on line " + std::to_string(lineOf(open)) +
                          " is not closed");
  }

  bool parseArray(Value *out, int depth) {
    const size_t open = pos_;
    pos_++;
    Array array;
    if (!skipSpace()) return false;
    bool done = accept(']');
    while (!done) {
      if (atEnd()) return failUnclosed(open);
      Value element;
      if (!parseValue(&element, depth)) return false;
      array.push_back(std::move(element));
      if (!parseSeparator(open, ']', &done)) return false;
    }
    *out = Value(std::move(array));
    return true;
  }

  bool parseObject(Value *out, int depth) {
    const size_t open = pos_;
    pos_++;
    Object object;
    if (!skipSpace()) return false;
    bool done = accept('}');
    while (!done) {
      if (atEnd()) return failUnclosed(open);
      if (peek() != '"') {
        return fail(pos_,
                    "expected a key in double quotes, found " + describe(pos_));
      }
      const size_t keyStart = pos_;
      std::string key;
      if (!parseString(&key)) return false;
      if (options_.duplicateKeys == DuplicateKeys::kReject) {
        if (const Value *first = object.find(key)) {
          std::string message = "duplicate key ";
          internal::appendQuoted(key, &message);
          return fail(keyStart, message + " (first value is on line " +
                                    std::to_string(first->line()) + ")");
        }
      }
      if (!skipSpace()) return false;
      if (!accept(':')) {
        return fail(pos_,
                    "expected ':' after the key, found " + describe(pos_));
      }
      if (!skipSpace()) return false;
      Value value;
      if (!parseValue(&value, depth)) return false;
      object.set(std::move(key), std::move(value));
      if (!parseSeparator(open, '}', &done)) return false;
    }
    *out = Value(std::move(object));
    return true;
  }

  std::string_view text_;
  const ParseOptions options_;
  const int maxDepth_;
  Error *const error_;
  size_t pos_ = 0;
  PositionTracker position_;
};

bool readFile(const std::string &filename, std::string *text) {
  const std::unique_ptr<FILE, int (*)(FILE *)> file(
      fopen(filename.c_str(), "rb"), fclose);
  if (!file) return false;
  char buf[16384];
  size_t n;
  while ((n = fread(buf, 1, sizeof(buf), file.get())) > 0) text->append(buf, n);
  return !ferror(file.get());
}

}  // namespace

std::optional<Value> parse(std::string_view text, const ParseOptions &options,
                           Error *error) {
  Value value;
  if (!Parser(text, options, error).parseDocument(&value)) return std::nullopt;
  return value;
}

std::optional<Value> parseFile(const std::string &filename,
                               const ParseOptions &options, Error *error) {
  std::string text;
  std::optional<Value> value;
  if (readFile(filename, &text)) {
    value = parse(text, options, error);
  } else if (error) {
    *error = Error();
    error->message = std::string("cannot read file: ") + strerror(errno);
  }
  if (!value && error) error->source = filename;
  return value;
}

}  // namespace json
