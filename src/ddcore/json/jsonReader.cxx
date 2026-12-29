#include "jsonReader.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "jsonInternal.h"

namespace json {

struct Reader::State {
  Error makeError(const Value *value, const std::string &segments,
                  const std::string &message) const {
    Error error;
    error.source = source;
    if (value) {
      error.line = value->line();
      error.column = value->column();
    }
    error.path = internal::joinedPath(segments);
    error.message = message;
    return error;
  }

  void findUnused(const Value &value, const std::string &segments,
                  std::vector<Error> *result) const {
    if (consumed.count(&value)) return;
    const auto check = [&](const Value &v, const std::string &path) {
      if (visited.count(&v)) {
        findUnused(v, path, result);
      } else {
        result->push_back(makeError(&v, path, "unknown or unused value"));
      }
    };
    if (value.isObject()) {
      for (const Member &m : value.asObject()) {
        check(m.value, segments + internal::keySegment(m.key));
      }
    } else if (value.isArray()) {
      const Array &array = value.asArray();
      for (size_t i = 0; i < array.size(); i++) {
        check(array[i], segments + internal::indexSegment(i));
      }
    }
  }

  std::string source;
  std::vector<Error> errors;
  // Values that a Reader was made for, and ones that were read completely.
  std::unordered_set<const Value *> visited;
  std::unordered_set<const Value *> consumed;
  // Values with an error from expected().
  std::unordered_set<const Value *> mistyped;
};

Reader::Reader(const Value &root, std::string source)
    : state_(std::make_shared<State>()), value_(&root) {
  state_->source = std::move(source);
}

Reader::Reader(std::shared_ptr<State> state, const Value *value,
               std::string segments)
    : state_(std::move(state)), value_(value), segments_(std::move(segments)) {}

std::string Reader::path() const { return internal::joinedPath(segments_); }

Reader Reader::visit(const Value &value, const std::string &segment) const {
  state_->visited.insert(&value);
  return Reader(state_, &value, segments_ + segment);
}

Reader Reader::child(std::string_view key) const {
  Reader result = optionalChild(key);
  if (!result.exists() && value_ && value_->isObject()) {
    state_->errors.push_back(state_->makeError(value_, result.segments_,
                                               "required value is missing"));
  }
  return result;
}

Reader Reader::optionalChild(std::string_view key) const {
  const std::string segment = internal::keySegment(key);
  if (value_ && !value_->isObject()) {
    expected("object");
  } else if (value_) {
    if (const Value *v = value_->asObject().find(key)) {
      return visit(*v, segment);
    }
  }
  return Reader(state_, nullptr, segments_ + segment);
}

std::vector<Reader> Reader::elements() const {
  std::vector<Reader> result;
  readArray(&result);
  return result;
}

std::vector<std::pair<std::string, Reader>> Reader::members() const {
  std::vector<std::pair<std::string, Reader>> result;
  if (!value_) return result;
  if (!value_->isObject()) {
    expected("object");
    return result;
  }
  for (const Member &m : value_->asObject()) {
    result.emplace_back(m.key, visit(m.value, internal::keySegment(m.key)));
  }
  return result;
}

void Reader::addError(const std::string &message) const {
  state_->errors.push_back(state_->makeError(value_, segments_, message));
}

bool Reader::ok() const { return state_->errors.empty(); }

const std::vector<Error> &Reader::errors() const { return state_->errors; }

std::vector<Error> Reader::unused() const {
  std::vector<Error> result;
  if (value_) state_->findUnused(*value_, segments_, &result);
  return result;
}

void Reader::markUsed() const {
  if (value_) state_->consumed.insert(value_);
}

bool Reader::expected(const char *what) const {
  if (!value_) return false;
  markUsed();
  // Looking for several members of something that is not an object is still
  // one mistake.
  if (state_->mistyped.insert(value_).second) {
    addError(std::string("expected ") + what + ", found " +
             typeName(value_->type()));
  }
  return false;
}

bool Reader::readBool(bool *out) const {
  if (!value_ || !value_->isBool()) return expected("boolean");
  markUsed();
  *out = value_->asBool();
  return true;
}

bool Reader::readInteger(int64_t min, int64_t max, int64_t *out) const {
  if (!value_ || !value_->isNumber()) return expected("integer");
  markUsed();
  if (value_->isDouble()) {
    addError("expected integer, found " +
             internal::doubleToText(value_->asDouble()));
    return false;
  }
  const int64_t i = value_->asInteger();
  if (i < min || i > max) {
    addError(std::to_string(i) + " is out of range (" + std::to_string(min) +
             " to " + std::to_string(max) + ")");
    return false;
  }
  *out = i;
  return true;
}

bool Reader::readDouble(double max, double *out) const {
  if (!value_ || !value_->isNumber()) return expected("number");
  markUsed();
  const double d = value_->asDouble();
  if (std::fabs(d) > max) {
    addError(internal::doubleToText(d) + " is out of range");
    return false;
  }
  *out = d;
  return true;
}

bool Reader::readString(std::string *out) const {
  if (!value_ || !value_->isString()) return expected("string");
  markUsed();
  *out = value_->asString();
  return true;
}

bool Reader::readValue(Value *out) const {
  if (!value_) return false;
  markUsed();
  *out = *value_;
  return true;
}

bool Reader::readArray(std::vector<Reader> *out) const {
  if (!value_ || !value_->isArray()) return expected("array");
  const Array &array = value_->asArray();
  out->reserve(array.size());
  for (size_t i = 0; i < array.size(); i++) {
    out->push_back(visit(array[i], internal::indexSegment(i)));
  }
  return true;
}

}  // namespace json
