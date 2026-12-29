#include "jsonReader.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "jsonInternal.h"
#include "jsonUnits.h"

namespace json {

struct Reader::State {
  Error makeError(const Value *value, const std::string &segments,
                  const std::string &message) const {
    Error error;
    error.source = (value ? value : root)->source();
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
        const auto hint = hints.find(&v);
        result->push_back(makeError(
            &v, path,
            "unknown or unused value" +
                (hint == hints.end() ? "" : " (" + hint->second + ")")));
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

  const Value *root;
  std::vector<Error> errors;
  // Values that a Reader was made for, and ones that were read completely.
  std::unordered_set<const Value *> visited;
  std::unordered_set<const Value *> consumed;
  // Values with an error from expected().
  std::unordered_set<const Value *> mistyped;
  // Why a value was not used although its name resembles a quantity.
  std::unordered_map<const Value *, std::string> hints;
};

Reader::Reader(const Value &root)
    : state_(std::make_shared<State>()), value_(&root) {
  state_->root = &root;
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
  if (!result.exists()) failMissing(result.segments_, "");
  return result;
}

bool Reader::failMissing(const std::string &segments,
                         const std::string &detail) const {
  // Otherwise there is an error about this value already.
  if (value_ ? value_->isObject() : hasGlobals_) {
    state_->errors.push_back(state_->makeError(
        value_, segments, "required value is missing" + detail));
  }
  return false;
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
  if (hasGlobals_ && (!value_ || value_->isObject())) {
    const Value *v = state_->root->find(key);
    if (v && !v->isObject()) {
      return Reader(state_, state_->root, "").visit(*v, segment);
    }
  }
  return Reader(state_, nullptr, segments_ + segment);
}

Reader Reader::withGlobals() const {
  Reader result = *this;
  result.hasGlobals_ = true;
  return result;
}

Reader Reader::section(std::string_view key) const {
  const Reader result = child(key);
  // Without the section, there is one error, and not one for every member.
  return result.exists() ? result.withGlobals() : result;
}

Reader Reader::optionalSection(std::string_view key) const {
  return optionalChild(key).withGlobals();
}

Reader Reader::quantity(std::string_view name, std::string_view unit,
                        double *scale) const {
  return findQuantity(name, unit, scale, true);
}

Reader Reader::optionalQuantity(std::string_view name, std::string_view unit,
                                double *scale) const {
  return findQuantity(name, unit, scale, false);
}

Reader Reader::findQuantity(std::string_view name, std::string_view unitName,
                            double *scale, bool isRequired) const {
  const internal::Unit *wanted = internal::findUnit(unitName);
  if (!wanted) {
    throw std::invalid_argument("json::Reader: unknown unit " +
                                std::string(unitName));
  }
  *scale = 1;
  const Reader missing(
      state_, nullptr,
      segments_ + internal::keySegment(std::string(name) + "_" +
                                       std::string(unitName)));
  if (value_ && !value_->isObject()) {
    expected("object");
    return missing;
  }

  // Names that look like the quantity, but have no suitable unit.
  std::vector<Reader> similar;
  const std::string keys = internal::quantityKeys(name, wanted->dimension);
  const auto search = [&](const Reader &where, bool isGlobal) {
    Reader found = missing;
    const internal::Unit *foundUnit = nullptr;
    for (const Member &m : where.value_->asObject()) {
      const std::string_view key = m.key;
      if (key.substr(0, name.size()) != name) continue;
      if (isGlobal && m.value.isObject()) continue;
      const std::string_view rest = key.substr(name.size());
      if (!rest.empty() && rest[0] != '_') continue;
      const internal::Unit *unit =
          rest.empty() ? nullptr : internal::findUnit(rest.substr(1));
      if (unit && unit->dimension == wanted->dimension) {
        const Reader value = where.visit(m.value, internal::keySegment(key));
        if (foundUnit) {
          value.addError("same quantity as " + found.path() + " on line " +
                         std::to_string(found.value_->line()));
          value.markUsed();
          continue;
        }
        found = value;
        foundUnit = unit;
        *scale = unit == wanted ? 1 : unit->toSi / wanted->toSi;
      } else if (rest.find('_', 1) == std::string_view::npos ||
                 rest.find("_per_") != std::string_view::npos) {
        // Others are probably different names, such as angle_limit_deg.
        state_->hints[&m.value] =
            (rest.empty() ? "needs a unit"
                          : "\"" + std::string(rest.substr(1)) +
                                "\" is not a suitable unit") +
            (", expected " + keys);
        similar.push_back(Reader(state_, &m.value,
                                 where.segments_ + internal::keySegment(key)));
      }
    }
    return found;
  };

  Reader result = value_ ? search(*this, false) : missing;
  if (!result.exists() && hasGlobals_ && state_->root->isObject()) {
    result = search(Reader(state_, state_->root, ""), true);
  }
  if (!result.exists() && isRequired) {
    if (similar.empty()) {
      const bool hasChoice = keys.find(',') != std::string::npos;
      failMissing(missing.segments_,
                  hasChoice ? " (expected one of: " + keys + ")" : "");
    } else {
      similar[0].addError(state_->hints[similar[0].value_]);
      similar[0].markUsed();
      state_->visited.insert(similar[0].value_);
    }
  }
  return result;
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

bool Reader::reportUnused(UnusedValues how,
                          std::vector<Error> *warnings) const {
  const std::vector<Error> found = unused();
  if (how == UnusedValues::kError) {
    state_->errors.insert(state_->errors.end(), found.begin(), found.end());
  } else if (warnings) {
    warnings->insert(warnings->end(), found.begin(), found.end());
  }
  return ok();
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
    // The text shows why something like 0.5x is a string in Hjson.
    addError(std::string("expected ") + what + ", found " +
             typeName(value_->type()) +
             (value_->isString() ? " " + internal::excerpt(value_->asString())
                                 : ""));
  }
  return false;
}

void Reader::addUnknownName(const std::string &name,
                            const std::vector<std::string_view> &known) const {
  constexpr size_t kMaxNames = 10;
  std::string list;
  for (size_t i = 0; i < std::min(known.size(), kMaxNames); i++) {
    if (i > 0) list += ", ";
    list += known[i];
  }
  if (known.size() > kMaxNames) list += ", ...";
  addError("unknown name " + internal::excerpt(name) +
           ", expected one of: " + list);
}

bool Reader::readNameOrIndex(const std::vector<std::string> &names,
                             size_t *out) const {
  if (!value_) return false;
  if (!value_->isString() && !value_->isInteger()) {
    return expected("name or index");
  }
  markUsed();
  if (value_->isInteger()) {
    const int64_t i = value_->asInteger();
    if (i >= 0 && static_cast<uint64_t>(i) < names.size()) {
      *out = static_cast<size_t>(i);
      return true;
    }
    addError("index " + std::to_string(i) + " is out of range (there are " +
             std::to_string(names.size()) + ", counted from 0)");
    return false;
  }
  const auto it = std::find(names.begin(), names.end(), value_->asString());
  if (it == names.end()) {
    addUnknownName(value_->asString(),
                   std::vector<std::string_view>(names.begin(), names.end()));
    return false;
  }
  *out = static_cast<size_t>(it - names.begin());
  return true;
}

bool Reader::readBool(bool *out) const {
  if (!value_ || !(value_->isBool() || value_->isNumber())) {
    return expected("boolean");
  }
  markUsed();
  if (value_->isBool()) {
    *out = value_->asBool();
    return true;
  }
  if (*value_ == Value(0) || *value_ == Value(1)) {
    *out = value_->asInteger() == 1;
    return true;
  }
  addError("expected true, false, 1, or 0, found " +
           (value_->isInteger() ? std::to_string(value_->asInteger())
                                : internal::doubleToText(value_->asDouble())));
  return false;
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
