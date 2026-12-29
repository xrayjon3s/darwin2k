#include "jsonWriter.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <cmath>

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

/** Appends JSON text to a string. When a function fails, it returns false, and
 * its callers prepend their part of the path to error_.path. */
class Writer {
 public:
  explicit Writer(const WriteOptions &options) : options_(options) {}

  bool writeValue(const Value &v, int depth) {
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
        return writeString(v.asString());
      case Type::kArray:
      case Type::kObject:
        return writeContainer(v, depth);
    }
    return false;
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

  bool writeString(const std::string &s) {
    if (internal::findInvalidUtf8(s) != std::string::npos) {
      return fail("string is not valid UTF-8");
    }
    internal::appendQuoted(s, &out_);
    return true;
  }

  bool writeContainer(const Value &v, int depth) {
    if (depth >= internal::kNestingLimit) return fail("nested too deeply");
    if (options_.indent <= 0) return writeElements(v, depth, Layout::kCompact);
    if (options_.lineWidth > 0 && isInnermost(v)) {
      const size_t start = out_.size();
      if (!writeElements(v, depth, Layout::kOneLine)) return false;
      const size_t newline = out_.rfind('\n');
      const size_t lineStart = newline == std::string::npos ? 0 : newline + 1;
      // Leaves room for a comma.
      if (out_.size() - lineStart < static_cast<size_t>(options_.lineWidth)) {
        return true;
      }
      out_.resize(start);
    }
    return writeElements(v, depth, Layout::kLines);
  }

  bool writeElements(const Value &v, int depth, Layout layout) {
    const bool isArray = v.isArray();
    const size_t size = isArray ? v.asArray().size() : v.asObject().size();
    out_ += isArray ? '[' : '{';
    if (isArray) {
      for (size_t i = 0; i < size; i++) {
        startElement(i, depth, layout);
        if (!writeValue(v.asArray()[i], depth + 1)) {
          error_.path.insert(0, internal::indexSegment(i));
          return false;
        }
      }
    } else {
      size_t i = 0;
      for (const Member &m : v.asObject()) {
        startElement(i++, depth, layout);
        if (!writeString(m.key)) {
          error_.message = "key is not valid UTF-8";
          return false;
        }
        out_ += layout == Layout::kCompact ? ":" : ": ";
        if (!writeValue(m.value, depth + 1)) {
          error_.path.insert(0, internal::keySegment(m.key));
          return false;
        }
      }
    }
    if (layout == Layout::kLines && size > 0) startLine(depth);
    out_ += isArray ? ']' : '}';
    return true;
  }

  void startElement(size_t index, int depth, Layout layout) {
    if (index > 0) out_ += layout == Layout::kOneLine ? ", " : ",";
    if (layout == Layout::kLines) startLine(depth + 1);
  }

  void startLine(int depth) {
    out_ += '\n';
    out_.append(static_cast<size_t>(depth) * options_.indent, ' ');
  }

  const WriteOptions options_;
  std::string out_;
  Error error_;
};

}  // namespace

std::optional<std::string> write(const Value &value,
                                 const WriteOptions &options, Error *error) {
  Writer writer(options);
  if (!writer.writeValue(value, 0)) {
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
