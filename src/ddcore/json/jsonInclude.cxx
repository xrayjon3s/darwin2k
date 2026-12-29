#include "jsonInclude.h"

#include <algorithm>
#include <filesystem>
#include <map>
#include <system_error>
#include <utility>

#include "jsonInternal.h"
#include "jsonReader.h"
#include "jsonUnits.h"

namespace json {

namespace {

namespace fs = std::filesystem;

/// Removes the same quantity in other units.
void eraseOtherUnits(std::string_view key, Object *object) {
  std::string_view quantity;
  const internal::Unit *unit = internal::splitUnit(key, &quantity);
  if (!unit) return;
  std::vector<std::string> others;
  for (const Member &m : *object) {
    std::string_view otherQuantity;
    const internal::Unit *other = internal::splitUnit(m.key, &otherQuantity);
    if (other && other != unit && otherQuantity == quantity &&
        other->dimension == unit->dimension) {
      others.push_back(m.key);
    }
  }
  for (const std::string &other : others) object->erase(other);
}

void merge(const Object &from, Object *into) {
  // First, so that a file which has two units itself keeps both, for the
  // Reader to complain about.
  for (const Member &m : from) eraseOtherUnits(m.key, into);
  for (const Member &m : from) {
    Value *old = into->find(m.key);
    if (old && old->isObject() && m.value.isObject()) {
      Object merged = std::move(old->asObject());
      merge(m.value.asObject(), &merged);
      Value value(std::move(merged));
      value.copyPosition(m.value);
      *old = std::move(value);
    } else {
      into->set(m.key, m.value);
    }
  }
}

class Loader {
 public:
  Loader(const ParseOptions &options, Error *error,
         std::vector<Error> *warnings)
      : options_(options), error_(error), warnings_(warnings) {}

  std::optional<Value> load(const std::string &filename) {
    const std::string id = canonicalName(filename);
    const auto done = loaded_.find(id);
    if (done != loaded_.end()) return done->second;

    std::optional<Value> own = parseFile(filename, options_, error_, warnings_);
    if (!own) return std::nullopt;
    const Reader reader(*own);
    std::vector<std::string> names;
    reader.getOptional("include", &names);
    if (!reader.ok()) return fail(reader.errors()[0]);

    if (own->find("include")) {
      active_.push_back({id, filename});
      Object result;
      const Array &entries = own->find("include")->asArray();
      for (size_t i = 0; i < names.size(); i++) {
        const std::optional<Value> included =
            loadIncluded(filename, names[i], entries[i], i);
        if (!included) return std::nullopt;
        merge(included->asObject(), &result);
      }
      active_.pop_back();
      own->asObject().erase("include");
      merge(own->asObject(), &result);
      own->asObject() = std::move(result);
    }
    loaded_[id] = *own;
    return own;
  }

 private:
  struct ActiveFile {
    std::string id;
    std::string filename;
  };

  static std::string canonicalName(const std::string &filename) {
    std::error_code failure;
    const fs::path path = fs::weakly_canonical(filename, failure);
    return failure ? filename : path.string();
  }

  std::nullopt_t fail(const Error &error) {
    if (error_) *error_ = error;
    return std::nullopt;
  }

  std::nullopt_t failEntry(const Value &entry, size_t index,
                           const std::string &message) {
    Error error;
    error.source = entry.source();
    error.line = entry.line();
    error.column = entry.column();
    error.path = "include" + internal::indexSegment(index);
    error.message = message;
    return fail(error);
  }

  std::optional<Value> loadIncluded(const std::string &from,
                                    const std::string &name, const Value &entry,
                                    size_t index) {
    if (name.empty()) return failEntry(entry, index, "empty file name");
    const std::string filename =
        (fs::path(from).parent_path() / name).lexically_normal().string();

    const std::string id = canonicalName(filename);
    const auto start =
        std::find_if(active_.begin(), active_.end(),
                     [&](const ActiveFile &f) { return f.id == id; });
    if (start != active_.end()) {
      std::string cycle;
      for (auto f = start; f != active_.end(); ++f)
        cycle += f->filename + " -> ";
      return failEntry(entry, index,
                       "files include each other: " + cycle + filename);
    }

    std::error_code failure;
    if (!fs::is_regular_file(filename, failure)) {
      return failEntry(entry, index, "cannot find file " + filename);
    }
    return load(filename);
  }

  const ParseOptions options_;
  Error *const error_;
  std::vector<Error> *const warnings_;
  std::vector<ActiveFile> active_;
  std::map<std::string, Value> loaded_;
};

}  // namespace

std::optional<Value> loadFile(const std::string &filename,
                              const ParseOptions &options, Error *error,
                              std::vector<Error> *warnings) {
  return Loader(options, error, warnings).load(filename);
}

}  // namespace json
