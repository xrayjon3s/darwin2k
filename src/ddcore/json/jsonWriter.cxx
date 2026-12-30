#include "jsonWriter.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <cmath>
#include <string_view>

#include "jsonInternal.h"

namespace json {

namespace {

bool isContainer(const Value &v) { return v.isArray() || v.isObject(); }

/// Whether the value is an array or object without others inside.
bool isInnermost(const Value &v) {
  if (v.isArray()) {
    return std::none_of(v.asArray().begin(), v.asArray().end(), isContainer);
  }
  return v.isObject() &&
         std::none_of(v.asObject().begin(), v.asObject().end(),
                      [](const Member &m) { return isContainer(m.value); });
}

bool containsString(const Value &v) {
  if (v.isArray()) {
    return std::any_of(v.asArray().begin(), v.asArray().end(),
                       [](const Value &e) { return e.isString(); });
  }
  return std::any_of(v.asObject().begin(), v.asObject().end(),
                     [](const Member &m) { return m.value.isString(); });
}

bool isControl(char c) { return static_cast<unsigned char>(c) < 0x20; }

// The parser skips it at the start of a file.
constexpr std::string_view kByteOrderMark = "\xEF\xBB\xBF";

/// Comment characters inside a key are valid, but quotes make them clearer.
bool keyNeedsQuotes(std::string_view key) {
  return key.empty() || std::any_of(key.begin(), key.end(), isControl) ||
         key.find_first_of(" ,:[]{}#\"'") != std::string_view::npos ||
         key.find("//") != std::string_view::npos ||
         key.find("/*") != std::string_view::npos ||
         key.find(kByteOrderMark) != std::string_view::npos;
}

/// Also true for strings that the parser would warn about.
bool stringNeedsQuotes(std::string_view s) {
  return s.empty() || std::any_of(s.begin(), s.end(), isControl) ||
         s.front() == ' ' || s.back() == ' ' ||
         s.find_first_of(",:[]{}\"'") == 0 || internal::startsComment(s) ||
         internal::readsAsScalar(s) || internal::swallowedByString(s);
}

bool fitsMultilineString(std::string_view s) {
  return s.find('\n') != std::string_view::npos &&
         s.find_first_not_of(" \t\n") != std::string_view::npos &&
         s.find("'''") == std::string_view::npos &&
         std::none_of(s.begin(), s.end(), [](char c) {
           return isControl(c) && c != '\n' && c != '\t';
         });
}

/** Appends JSON text to a string. When a function fails, it returns false, and
 * its callers prepend their part of the path to error_.path. */
class Writer {
 public:
  explicit Writer(const WriteOptions &options)
      : options_(options), hjson_(options.syntax == Syntax::kHjson) {}

  bool writeDocument(const Value &v) {
    if (hjson_ && v.isObject() && !v.asObject().empty()) {
      return writeElements(v, 0, -1, Layout::kLines);
    }
    // Without quotes, it could be mistaken for the first member of an object.
    if (v.isString()) return writeQuoted(v.asString());
    return writeValue(v, 0, 0, false);
  }

  const std::string &text() const { return out_; }

  Error error() const {
    Error error = error_;
    error.path = internal::joinedPath(error.path);
    return error;
  }

 private:
  enum class Layout { kCompact, kOneLine, kLines };

  bool fail(const char *message) {
    error_.message = message;
    return false;
  }

  /** depth counts the containers around the value; level is the indentation of
   * the current line. */
  bool writeValue(const Value &v, int depth, int level, bool isMember) {
    switch (v.type()) {
      case Type::kNull:
        out_ += "null";
        return true;
      case Type::kBool:
        out_ += v.asBool() ? "true" : "false";
        return true;
      case Type::kInteger:
        out_ += std::to_string(v.asInteger());
        return true;
      case Type::kDouble:
        if (!std::isfinite(v.asDouble())) {
          return fail("JSON cannot represent infinity or NaN");
        }
        out_ += internal::doubleToText(v.asDouble());
        return true;
      case Type::kString:
        return writeString(v.asString(), level, isMember);
      case Type::kArray:
      case Type::kObject:
        return writeContainer(v, depth, level);
    }
    return false;
  }

  bool writeString(const std::string &s, int level, bool isMember) {
    if (!hjson_ || internal::findInvalidUtf8(s) != std::string::npos) {
      return writeQuoted(s);
    }
    if (!stringNeedsQuotes(s)) {
      out_ += s;
    } else if (fitsMultilineString(s)) {
      writeMultilineString(s, level, isMember);
    } else {
      return writeQuoted(s);
    }
    return true;
  }

  /// The opening quotes have to be in the column where the lines start.
  void writeMultilineString(std::string_view s, int level, bool isMember) {
    if (isMember) startLine(++level);
    out_ += "'''";
    size_t end;
    do {
      end = s.find('\n');
      const std::string_view line = s.substr(0, end);
      if (line.empty()) {
        out_ += '\n';  // no trailing spaces
      } else {
        startLine(level);
        out_ += line;
      }
      if (end != std::string_view::npos) s.remove_prefix(end + 1);
    } while (end != std::string_view::npos);
    startLine(level);
    out_ += "'''";
  }

  bool writeKey(const std::string &key) {
    if (!hjson_ || keyNeedsQuotes(key) ||
        internal::findInvalidUtf8(key) != std::string::npos) {
      return writeQuoted(key);
    }
    out_ += key;
    return true;
  }

  bool writeQuoted(const std::string &s) {
    if (internal::findInvalidUtf8(s) != std::string::npos) {
      return fail("string is not valid UTF-8");
    }
    internal::appendQuoted(s, &out_);
    return true;
  }

  bool writeContainer(const Value &v, int depth, int level) {
    if (depth >= internal::kNestingLimit) return fail("nested too deeply");
    if (!hjson_ && options_.indent <= 0) {
      return writeElements(v, depth, level, Layout::kCompact);
    }
    if (options_.lineWidth > 0 && isInnermost(v) &&
        !(hjson_ && containsString(v))) {
      const size_t start = out_.size();
      if (!writeElements(v, depth, level, Layout::kOneLine)) return false;
      const size_t newline = out_.rfind('\n');
      const size_t lineStart = newline == std::string::npos ? 0 : newline + 1;
      // Leaves room for a comma.
      if (out_.size() - lineStart < static_cast<size_t>(options_.lineWidth)) {
        return true;
      }
      out_.resize(start);
    }
    return writeElements(v, depth, level, Layout::kLines);
  }

  /// Level -1 is for the root object without braces.
  bool writeElements(const Value &v, int depth, int level, Layout layout) {
    const bool isArray = v.isArray();
    const size_t size = isArray ? v.asArray().size() : v.asObject().size();
    if (level >= 0) out_ += isArray ? '[' : '{';
    if (isArray) {
      for (size_t i = 0; i < size; i++) {
        startElement(i, level, layout);
        if (!writeValue(v.asArray()[i], depth + 1, level + 1, false)) {
          error_.path.insert(0, internal::indexSegment(i));
          return false;
        }
      }
    } else {
      size_t i = 0;
      for (const Member &m : v.asObject()) {
        startElement(i++, level, layout);
        if (!writeKey(m.key)) {
          error_.message = "key is not valid UTF-8";
          return false;
        }
        out_ += layout == Layout::kCompact ? ":" : ": ";
        if (!writeValue(m.value, depth + 1, level + 1, true)) {
          error_.path.insert(0, internal::keySegment(m.key));
          return false;
        }
      }
    }
    if (level >= 0) {
      if (layout == Layout::kLines && size > 0) startLine(level);
      out_ += isArray ? ']' : '}';
    }
    return true;
  }

  void startElement(size_t index, int level, Layout layout) {
    if (layout == Layout::kLines) {
      if (index > 0 && !hjson_) out_ += ',';
      if (index > 0 || level >= 0) startLine(level + 1);
    } else if (index > 0) {
      out_ += layout == Layout::kOneLine ? ", " : ",";
    }
  }

  void startLine(int level) {
    out_ += '\n';
    out_.append(static_cast<size_t>(level) * std::max(options_.indent, 0), ' ');
  }

  const WriteOptions options_;
  const bool hjson_;
  std::string out_;
  Error error_;
};

}  // namespace

std::optional<std::string> write(const Value &value,
                                 const WriteOptions &options, Error *error) {
  Writer writer(options);
  if (!writer.writeDocument(value)) {
    if (error) *error = writer.error();
    return std::nullopt;
  }
  return writer.text();
}

bool writeFile(const std::string &filename, const Value &value,
               const WriteOptions &options, Error *error) {
  std::optional<std::string> text = write(value, options, error);
  if (!text) {
    if (error) error->source = filename;
    return false;
  }
  *text += '\n';
  FILE *file = fopen(filename.c_str(), "wb");
  bool ok = file != nullptr;
  if (file) {
    ok = fwrite(text->data(), 1, text->size(), file) == text->size();
    const int writeErrno = errno;
    if (fclose(file) != 0) {
      ok = false;
    } else if (!ok) {
      errno = writeErrno;
    }
  }
  if (!ok && error) {
    *error = Error();
    error->source = filename;
    error->message = std::string("cannot write file: ") + strerror(errno);
  }
  return ok;
}

}  // namespace json
