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

bool isControl(char c) { return static_cast<unsigned char>(c) < 0x20; }

/// Characters that cannot start a string or be in a key without quotes.
bool isPunctuator(char c) {
  return c == ',' || c == ':' || c == '[' || c == ']' || c == '{' || c == '}';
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
  Parser(std::string_view text, const ParseOptions &options, Error *error,
         std::vector<Error> *warnings)
      : text_(text),
        options_(options),
        hjson_(options.syntax == Syntax::kHjson),
        maxDepth_(std::min(options.maxDepth, internal::kNestingLimit)),
        error_(error),
        warnings_(warnings),
        source_(std::make_shared<const std::string>(options.source)),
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
    if (!skipSpace()) return false;
    const size_t start = pos_;
    if (hjson_ && startsMember()) return parseRootMembers(out);
    if (!parseValue(out, 0) || !skipSpace()) return false;
    if (!atEnd()) {
      if (!unquoted_.empty() && unquoted_.front().start == start) {
        return fail(start, "expected \"key: value\", found " +
                               internal::excerpt(unquoted_.front().text) +
                               " (keys with spaces need quotes)");
      }
      return fail(pos_, "expected end of input, found " + describe(pos_));
    }
    return true;
  }

 private:
  struct UnquotedString {
    size_t start;
    std::string_view text;
  };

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
      error_->source = *source_;
      error_->line = position.line();
      error_->column = position.column();
      error_->message = message;
    }
    return false;
  }

  /// Adds a warning about the unquoted string that has just been read.
  void warn(const std::string &message) {
    if (!warnings_) return;
    Error warning;
    warning.source = *source_;
    warning.line = position_.line();
    warning.column = position_.column();
    warning.message = message;
    warnings_->push_back(std::move(warning));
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
      } else if ((c == '#' && hjson_) ||
                 (c == '/' && (peek(1) == '/' || peek(1) == '*'))) {
        if (!hjson_) return fail(pos_, "strict JSON has no comments");
        if (c == '#' || peek(1) == '/') {
          pos_ = endOfLine();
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

  size_t endOfLine() const {
    return std::min(text_.find_first_of("\n\r", pos_), text_.size());
  }

  bool hasLineBreak(size_t start, size_t end) const {
    return text_.substr(start, end - start).find_first_of("\n\r") !=
           std::string_view::npos;
  }

  bool parseValue(Value *out, int depth) {
    position_.advanceTo(pos_);
    const int line = position_.line();
    const int column = position_.column();
    if (!parseAnyType(out, depth)) return false;
    out->setPosition(source_, line, column);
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
    if (c == '"' || (c == '\'' && hjson_)) {
      std::string s;
      const bool isMultiline = text_.substr(pos_, 3) == "'''";
      if (!(isMultiline ? parseMultilineString(&s) : parseString(&s))) {
        return false;
      }
      *out = Value(std::move(s));
      return true;
    }
    if (hjson_) return parseUnquoted(out);
    if (c == '-' || isDigit(c)) return parseNumber(out);
    if (isWordChar(c)) return parseWord(out);
    if (c == '\'') return fail(pos_, "strings need double quotes");
    return fail(pos_, "expected a value, found " + describe(pos_));
  }

  /// A number, a literal, or a string without quotes.
  bool parseUnquoted(Value *out) {
    const char c = peek();
    if (atEnd() || isPunctuator(c)) {
      return fail(pos_, "expected a value, found " + describe(pos_));
    }
    const std::string_view line = text_.substr(pos_, endOfLine() - pos_);
    if (internal::readsAsScalar(line)) {
      return c == '-' || isDigit(c) ? parseNumber(out) : parseWord(out);
    }
    const std::string_view text =
        line.substr(0, line.find_last_not_of(" \t") + 1);
    for (size_t i = 0; i < text.size(); i++) {
      if (isControl(text[i]) && text[i] != '\t') {
        return fail(pos_ + i, "control character " + describe(pos_ + i) +
                                  " has to be escaped in a quoted string");
      }
    }
    unquoted_.push_back({pos_, text});
    if (const char *what = internal::swallowedByString(text)) {
      warn("the unquoted string " + internal::excerpt(text) + " includes " +
           what + "; use quotes to show where it ends");
    }
    pos_ += line.size();
    *out = Value(text);
    return true;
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
                    "integer does not fit in 64 bits (write it with .0 as a "
                    "floating-point number, or in quotes)");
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
    const char quote = peek();
    pos_++;
    while (true) {
      const size_t plain = pos_;
      while (!atEnd() && peek() != quote && peek() != '\\' &&
             !isControl(peek())) {
        pos_++;
      }
      out->append(text_.data() + plain, pos_ - plain);
      if (atEnd() || peek() == '\n' || peek() == '\r') {
        return fail(start, "string is not closed on the same line");
      }
      if (accept(quote)) return true;
      if (peek() != '\\') {
        return fail(pos_, "control character " + describe(pos_) +
                              " has to be escaped in a string");
      }
      if (!parseEscape(out)) return false;
    }
  }

  /** Text between triple single quotes. Its indentation, up to the column of
   * the opening quotes, and the last line break do not belong to it. */
  bool parseMultilineString(std::string *out) {
    const size_t start = pos_;
    const int indent = position_.column() - 1;
    const size_t end = text_.find("'''", start + 3);
    if (end == std::string_view::npos) {
      return fail(start, "multi-line string is not closed with '''");
    }
    pos_ = text_.find_first_not_of(" \t\r", start + 3);
    if (accept('\n')) skipIndent(indent);
    while (pos_ < end) {
      const char c = peek();
      if (isControl(c) && c != '\t' && c != '\n' && c != '\r') {
        return fail(pos_, "control character " + describe(pos_) +
                              " has to be escaped in a quoted string");
      }
      if (c != '\r') out->push_back(c);
      pos_++;
      if (c == '\n') skipIndent(indent);
    }
    if (!out->empty() && out->back() == '\n') out->pop_back();
    pos_ = end + 3;
    return true;
  }

  void skipIndent(int indent) {
    while (indent-- > 0 && (peek() == ' ' || peek() == '\t')) pos_++;
  }

  bool parseEscape(std::string *out) {
    const size_t start = pos_;
    pos_++;  // backslash
    const char c = peek();
    if (hjson_ && accept('\'')) {
      out->push_back(c);
      return true;
    }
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

  /** Reads what follows an element: a comma (in Hjson also a line break), the
   * closing bracket, or in Hjson both. Sets *done after the closing bracket. */
  bool parseSeparator(size_t open, char close, bool *done) {
    const size_t start = pos_;
    if (!skipSpace()) return false;
    const size_t comma = pos_;
    const bool hasComma = accept(',');
    if (hasComma && !skipSpace()) return false;
    if (atEnd()) return failUnclosed(open, close);
    if (accept(close)) {
      if (hasComma && !hjson_) {
        return fail(comma, std::string("strict JSON has no comma before '") +
                               close + "'");
      }
      *done = true;
      return true;
    }
    if (hasComma || (hjson_ && hasLineBreak(start, pos_))) return true;
    return fail(pos_, std::string(hjson_ ? "expected ',', a new line, or '"
                                         : "expected ',' or '") +
                          close + "', found " + describe(pos_));
  }

  bool failUnclosed(size_t open, char close) {
    return fail(pos_, "unexpected end of input: " + describe(open) +
                          " on line " + std::to_string(lineOf(open)) +
                          " is not closed" + swallowedHint(open, close));
  }

  /** The usual reason for a missing bracket in Hjson is an unquoted string
   * that includes it. */
  std::string swallowedHint(size_t open, char close) const {
    for (const UnquotedString &s : unquoted_) {
      if (s.start > open && s.text.find(close) != std::string_view::npos) {
        return " (the unquoted string " + internal::excerpt(s.text) +
               " on line " + std::to_string(lineOf(s.start)) + " includes a '" +
               close + "'; use quotes to show where it ends)";
      }
    }
    return "";
  }

  /// Whether a key and a colon follow, i.e. the root braces are left out.
  bool startsMember() {
    const size_t start = pos_;
    Error *const error = error_;
    error_ = nullptr;
    std::string key;
    const bool result = parseKey(&key) && skipSpace() && peek() == ':';
    error_ = error;
    pos_ = start;
    return result;
  }

  bool parseKey(std::string *key) {
    if (peek() == '"' || (peek() == '\'' && hjson_)) {
      if (text_.substr(pos_, 3) == "'''") {
        return fail(pos_, "a key cannot be a multi-line string");
      }
      return parseString(key);
    }
    if (!hjson_) {
      return fail(pos_,
                  "expected a key in double quotes, found " + describe(pos_));
    }
    const size_t start = pos_;
    while (!atEnd() && !isPunctuator(peek()) && peek() != ' ' &&
           !isControl(peek())) {
      pos_++;
    }
    if (pos_ == start) {
      return fail(pos_, "expected a key, found " + describe(pos_));
    }
    key->assign(text_.data() + start, pos_ - start);
    return true;
  }

  bool parseArray(Value *out, int depth) {
    const size_t open = pos_;
    pos_++;
    Array array;
    if (!skipSpace()) return false;
    bool done = accept(']');
    while (!done) {
      if (atEnd()) return failUnclosed(open, ']');
      if (peek() == '}') {
        return fail(pos_, "expected a value or ']', found '}'" +
                              swallowedHint(open, ']'));
      }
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
      if (atEnd()) return failUnclosed(open, '}');
      if (peek() == ']') {
        return fail(pos_, "expected a key or '}', found ']'" +
                              swallowedHint(open, '}'));
      }
      if (!parseMember(&object, depth)) return false;
      if (!parseSeparator(open, '}', &done)) return false;
    }
    *out = Value(std::move(object));
    return true;
  }

  /// The members of a root object without braces, up to the end of the input.
  bool parseRootMembers(Value *out) {
    if (maxDepth_ < 1) return fail(pos_, "nested more than 0 levels deep");
    position_.advanceTo(pos_);
    const int line = position_.line();
    const int column = position_.column();
    Object object;
    while (!atEnd()) {
      if (!parseMember(&object, 1)) return false;
      const size_t end = pos_;
      if (!skipSpace()) return false;
      if (accept(',')) {
        if (!skipSpace()) return false;
      } else if (!atEnd() && !hasLineBreak(end, pos_)) {
        return fail(pos_,
                    "expected ',' or a new line, found " + describe(pos_));
      }
      if (peek() == '}' || peek() == ']') {
        return fail(pos_, describe(pos_) + " without an opening bracket");
      }
    }
    *out = Value(std::move(object));
    out->setPosition(source_, line, column);
    return true;
  }

  bool parseMember(Object *object, int depth) {
    const size_t keyStart = pos_;
    std::string key;
    if (!parseKey(&key)) return false;
    const size_t keyEnd = pos_;
    if (options_.duplicateKeys == DuplicateKeys::kReject) {
      if (const Value *first = object->find(key)) {
        return fail(keyStart, "duplicate key " + internal::excerpt(key) +
                                  " (first value is on line " +
                                  std::to_string(first->line()) + ")");
      }
    }
    if (!skipSpace()) return false;
    if (!accept(':')) return failMissingColon(key, keyEnd);
    if (!skipSpace()) return false;
    const size_t valueStart = pos_;
    Value value;
    if (!parseValue(&value, depth)) return false;
    if (!unquoted_.empty() && unquoted_.back().start == valueStart &&
        hasLineBreak(keyEnd, valueStart) &&
        internal::looksLikeMember(unquoted_.back().text)) {
      warn("the key " + internal::excerpt(key) + " on line " +
           std::to_string(lineOf(keyStart)) +
           " has no value on its line, so this line became its value");
    }
    object->set(std::move(key), std::move(value));
    return true;
  }

  bool failMissingColon(const std::string &key, size_t keyEnd) {
    const std::string expected =
        "expected ':' after the key " + internal::excerpt(key) + ", found ";
    if (!atEnd() && hasLineBreak(keyEnd, pos_)) {
      return fail(keyEnd, expected + "the end of the line");
    }
    const bool isSpaceInKey = hjson_ && !atEnd() && !isPunctuator(peek());
    return fail(pos_,
                expected + describe(pos_) +
                    (isSpaceInKey ? " (keys with spaces need quotes)" : ""));
  }

  std::string_view text_;
  const ParseOptions options_;
  const bool hjson_;
  const int maxDepth_;
  Error *error_;
  std::vector<Error> *const warnings_;
  const std::shared_ptr<const std::string> source_;
  size_t pos_ = 0;
  PositionTracker position_;
  std::vector<UnquotedString> unquoted_;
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
                           Error *error, std::vector<Error> *warnings) {
  Value value;
  if (!Parser(text, options, error, warnings).parseDocument(&value)) {
    return std::nullopt;
  }
  return value;
}

std::optional<Value> parseFile(const std::string &filename,
                               const ParseOptions &options, Error *error,
                               std::vector<Error> *warnings) {
  std::string text;
  if (!readFile(filename, &text)) {
    if (error) {
      *error = Error();
      error->source = filename;
      error->message = std::string("cannot read file: ") + strerror(errno);
    }
    return std::nullopt;
  }
  ParseOptions fileOptions = options;
  fileOptions.source = filename;
  return parse(text, fileOptions, error, warnings);
}

}  // namespace json
