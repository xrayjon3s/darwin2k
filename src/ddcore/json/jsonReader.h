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

/// What to do about values that nothing has asked for.
enum class UnusedValues { kWarn, kError };

/** Typed access to a parsed file that collects errors.
 *
 * A Reader refers to one value of a document. Problems do not stop the
 * reading; they are added to a list shared by all Readers of the document, so
 * a user sees all of them at once, with line and path. It also remembers which
 * values were used, to find misspelled names.
 * <pre>

 json::Reader file(value);
 json::Reader sim = file.section("d2kSimulator");
 sim.getQuantity("dt", "s", &dt);                 // has to be there
 sim.getOptional("verboseLevel", &verboseLevel);  // keeps its value if not
 for (const json::Reader &c : file.child("components").elements()) {
   std::string className;
   c.get("class", &className);
   c.withGlobals().getOptional("verboseLevel", &level);
   ...
 }
 file.reportUnused(json::UnusedValues::kWarn, &warnings);
 if (!file.ok()) for (const json::Error &e : file.errors()) ...
 </pre>
 *
 * A Reader for a value that is missing or has the wrong type can still be
 * used: everything read from it fails, without further errors.
 *
 * read(), get(), and getOptional() accept bool (true, false, 1, or 0), integer
 * types (values that are out of range are errors, and so are numbers with
 * fraction or exponent), float and double (from any number), std::string,
 * json::Value, and std::vector and std::array of these. They leave *out alone
 * if they fail.
 */
class Reader {
 public:
  /// Refers to the value, which has to outlive all Readers made from this one.
  explicit Reader(const Value &root);
  explicit Reader(Value &&) = delete;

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

  /** Reads a value whose name ends with its unit, and converts it.
   * getQuantity("angle", "rad", &a) accepts angle_rad or angle_deg, but not
   * both. T is a floating-point type, or a vector or array of one. For the
   * known units, see jsonUnits.cxx. */
  template <typename T>
  bool getQuantity(std::string_view name, std::string_view unit, T *out) const {
    double scale;
    const Reader value = quantity(name, unit, &scale);
    return value.readScaled(scale, out);
  }
  template <typename T>
  bool getOptionalQuantity(std::string_view name, std::string_view unit,
                           T *out) const {
    double scale;
    const Reader value = optionalQuantity(name, unit, &scale);
    return value.readScaled(scale, out);
  }

  /** The value of a quantity as it is in the file, for objects such as
   * length_m: {min: 0.5, max: 2}. Its numbers have to be multiplied by *scale
   * to get the wanted unit. */
  Reader quantity(std::string_view name, std::string_view unit,
                  double *scale) const;
  Reader optionalQuantity(std::string_view name, std::string_view unit,
                          double *scale) const;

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

  /// Reads one of the names, or its position in the list, counted from 0.
  bool readNameOrIndex(const std::vector<std::string> &names,
                       size_t *out) const;

  /// Member of an object; it is an error if it is missing.
  Reader child(std::string_view key) const;
  /// Member of an object, or a Reader that does not exist().
  Reader optionalChild(std::string_view key) const;

  /** The same value, but members that are missing are looked up among the
   * globals: the members of the root that are not objects. This does not extend
   * to objects inside. */
  Reader withGlobals() const;
  /// child(key).withGlobals()
  Reader section(std::string_view key) const;
  /// If the section is missing, everything comes from the globals.
  Reader optionalSection(std::string_view key) const;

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
  /** Adds unused() to the warnings, or to errors() to make it a failure.
   * Returns ok(). */
  bool reportUnused(UnusedValues how, std::vector<Error> *warnings) const;
  /// Leaves this value and everything below it out of unused().
  void markUsed() const;

 private:
  struct State;

  Reader(std::shared_ptr<State> state, const Value *value,
         std::string segments);

  Reader findQuantity(std::string_view name, std::string_view unit,
                      double *scale, bool isRequired) const;
  bool failMissing(const std::string &segments,
                   const std::string &detail) const;

  Reader visit(const Value &value, const std::string &segment) const;
  /// Adds "expected ..., found ..." unless the value is missing.
  bool expected(const char *what) const;
  void addUnknownName(const std::string &name,
                      const std::vector<std::string_view> &known) const;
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

  template <typename T>
  bool readScaled(double scale, T *out) const {
    T value{};
    if (!read(&value)) return false;
    if (scale != 1) multiply(scale, &value);
    *out = std::move(value);
    return true;
  }
  template <typename T>
  static void multiply(double scale, T *value) {
    if constexpr (std::is_floating_point<T>::value) {
      *value = static_cast<T>(*value * scale);
    } else {
      for (auto &element : *value) multiply(scale, &element);
    }
  }

  std::shared_ptr<State> state_;
  const Value *value_;  // null if missing
  bool hasGlobals_ = false;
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
  std::vector<std::string_view> known;
  for (const auto &entry : names) {
    if (entry.first == name) {
      *out = entry.second;
      return true;
    }
    known.push_back(entry.first);
  }
  addUnknownName(name, known);
  return false;
}

}  // namespace json

#endif
