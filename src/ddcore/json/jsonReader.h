#ifndef jsonReaderh
#define jsonReaderh

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "jsonError.h"
#include "jsonValue.h"

namespace json {

/// Names of enumerators in a file, e.g. {{"MIN", MIN}, {"MAX", MAX}}.
template <typename E>
using EnumNames = std::vector<std::pair<std::string_view, E>>;

/** Typed access to a parsed file that collects errors.
 *
 * A Reader refers to one value of a document. Problems do not stop the
 * reading; they are added to a list shared by all Readers of the document, so
 * a user sees all of them at once, with line and path. It also remembers which
 * values were used, to find misspelled names.
 * <pre>

 json::Reader file(value, "rover.json");
 file.get("timeStep", &timeStep);                // has to be there
 file.getOptional("verboseLevel", &verboseLevel);  // keeps its value if not
 for (const json::Reader &c : file.child("components").elements()) {
   std::string className;
   c.get("class", &className);
   ...
 }
 for (const json::Error &e : file.unused()) ...  // warn about these
 if (!file.ok()) for (const json::Error &e : file.errors()) ...
 </pre>
 *
 * A Reader for a value that is missing or has the wrong type can still be
 * used: everything read from it fails, without further errors.
 *
 * read(), get(), and getOptional() accept bool, integer types (values that are
 * out of range are errors, and so are numbers with fraction or exponent),
 * float and double (from any number), std::string, json::Value, and
 * std::vector and std::array of these. They leave *out alone if they fail.
 */
class Reader {
 public:
  /// Refers to the value, which has to outlive all Readers made from this one.
  explicit Reader(const Value &root, std::string source = "");
  explicit Reader(Value &&, std::string = "") = delete;

  bool exists() const { return value_ != nullptr; }
  std::string path() const;

  /// Reads this value itself.
  template <typename T>
  bool read(T *out) const;

  /// Reads a member of an object; it is an error if it is missing.
  template <typename T>
  bool get(std::string_view key, T *out) const {
    return child(key).read(out);
  }

  /// Returns false, without an error, if the member is missing.
  template <typename T>
  bool getOptional(std::string_view key, T *out) const {
    return optionalChild(key).read(out);
  }

  template <typename T>
  T getOr(std::string_view key, T defaultValue) const {
    getOptional(key, &defaultValue);
    return defaultValue;
  }

  /// Reads a string that has to be one of the names.
  template <typename E>
  bool getEnum(std::string_view key, const EnumNames<E> &names, E *out) const {
    return child(key).readEnum(names, out);
  }
  template <typename E>
  bool getOptionalEnum(std::string_view key, const EnumNames<E> &names,
                       E *out) const {
    return optionalChild(key).readEnum(names, out);
  }
  template <typename E>
  bool readEnum(const EnumNames<E> &names, E *out) const;

  /// Member of an object; it is an error if it is missing.
  Reader child(std::string_view key) const;
  /// Member of an object, or a Reader that does not exist().
  Reader optionalChild(std::string_view key) const;
  /// Elements of an array.
  std::vector<Reader> elements() const;
  /// Keys and values of an object, for objects with arbitrary keys.
  std::vector<std::pair<std::string, Reader>> members() const;

  /// Adds an error about this value, e.g. for a name that does not exist.
  void addError(const std::string &message) const;
  bool ok() const;
  const std::vector<Error> &errors() const;

  /** Lists the values from here down that nobody has asked for: most likely
   * misspelled or obsolete names. */
  std::vector<Error> unused() const;
  /// Leaves this value and everything below it out of unused().
  void markUsed() const;

 private:
  struct State;

  Reader(std::shared_ptr<State> state, const Value *value,
         std::string segments);

  Reader visit(const Value &value, const std::string &segment) const;
  /// Adds "expected ..., found ..." unless the value is missing.
  bool expected(const char *what) const;
  bool readBool(bool *out) const;
  bool readInteger(int64_t min, int64_t max, int64_t *out) const;
  bool readDouble(double max, double *out) const;
  bool readString(std::string *out) const;
  bool readValue(Value *out) const;
  bool readArray(std::vector<Reader> *out) const;

  template <typename T>
  struct AlwaysFalse : std::false_type {};
  template <typename T>
  struct IsVector : std::false_type {};
  template <typename T>
  struct IsVector<std::vector<T>> : std::true_type {};
  template <typename T>
  struct IsStdArray : std::false_type {};
  template <typename T, size_t N>
  struct IsStdArray<std::array<T, N>> : std::true_type {};

  std::shared_ptr<State> state_;
  const Value *value_;    // null if missing
  std::string segments_;  // path, see jsonInternal.h
};

template <typename T>
bool Reader::read(T *out) const {
  if constexpr (std::is_same<T, bool>::value) {
    return readBool(out);
  } else if constexpr (std::is_integral<T>::value) {
    using Limits = std::numeric_limits<T>;
    constexpr int64_t kMax =
        static_cast<uint64_t>(Limits::max()) >
                static_cast<uint64_t>(std::numeric_limits<int64_t>::max())
            ? std::numeric_limits<int64_t>::max()
            : static_cast<int64_t>(Limits::max());
    int64_t i;
    if (!readInteger(static_cast<int64_t>(Limits::min()), kMax, &i)) {
      return false;
    }
    *out = static_cast<T>(i);
    return true;
  } else if constexpr (std::is_floating_point<T>::value) {
    double d;
    const double max = sizeof(T) < sizeof(double)
                           ? static_cast<double>(std::numeric_limits<T>::max())
                           : std::numeric_limits<double>::max();
    if (!readDouble(max, &d)) return false;
    *out = static_cast<T>(d);
    return true;
  } else if constexpr (std::is_same<T, std::string>::value) {
    return readString(out);
  } else if constexpr (std::is_same<T, Value>::value) {
    return readValue(out);
  } else if constexpr (IsVector<T>::value) {
    std::vector<Reader> readers;
    if (!readArray(&readers)) return false;
    T result;
    result.reserve(readers.size());
    bool good = true;
    for (const Reader &r : readers) {
      typename T::value_type element{};
      if (r.read(&element)) {
        result.push_back(std::move(element));
      } else {
        good = false;
      }
    }
    if (good) *out = std::move(result);
    return good;
  } else if constexpr (IsStdArray<T>::value) {
    std::vector<Reader> readers;
    if (!readArray(&readers)) return false;
    T result{};
    if (readers.size() != result.size()) {
      addError("expected " + std::to_string(result.size()) +
               " elements, found " + std::to_string(readers.size()));
      return false;
    }
    bool good = true;
    for (size_t i = 0; i < readers.size(); i++) {
      good &= readers[i].read(&result[i]);
    }
    if (good) *out = std::move(result);
    return good;
  } else {
    static_assert(AlwaysFalse<T>::value, "json::Reader cannot read this type");
  }
}

template <typename E>
bool Reader::readEnum(const EnumNames<E> &names, E *out) const {
  std::string name;
  if (!readString(&name)) return false;
  std::string known;
  for (const auto &entry : names) {
    if (entry.first == name) {
      *out = entry.second;
      return true;
    }
    if (!known.empty()) known += ", ";
    known += entry.first;
  }
  addError("unknown name \"" + name + "\", expected one of: " + known);
  return false;
}

}  // namespace json

#endif
