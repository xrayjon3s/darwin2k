#ifndef jsonValueh
#define jsonValueh

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace json {

class Value;
struct Member;

using Array = std::vector<Value>;

/** The members of a JSON object, in the order in which they were added. Keys
 * are unique. */
class Object {
 public:
  using const_iterator = std::vector<Member>::const_iterator;

  Object();
  /// Later duplicates replace the value of earlier ones.
  Object(std::initializer_list<Member> members);
  Object(const Object &other);
  Object(Object &&other) noexcept;
  Object &operator=(const Object &other);
  Object &operator=(Object &&other) noexcept;
  ~Object();

  size_t size() const;
  bool empty() const;
  const_iterator begin() const;
  const_iterator end() const;

  /// Returns nullptr if there is no such key.
  const Value *find(std::string_view key) const;
  Value *find(std::string_view key);
  bool contains(std::string_view key) const { return find(key) != nullptr; }

  /// Adds a member at the end, or replaces the value of an existing one.
  void set(std::string key, Value value);

  /// Returns false if there is no such key.
  bool erase(std::string_view key);

 private:
  static constexpr size_t kNotFound = static_cast<size_t>(-1);

  size_t indexOf(std::string_view key) const;
  void rebuildIndex();

  std::vector<Member> members_;
  // Positions by key; only used for objects with many members.
  std::unordered_map<std::string, size_t> index_;
};

enum class Type { kNull, kBool, kInteger, kDouble, kString, kArray, kObject };

/// "null", "boolean", "number" (for both kinds), "string", "array", "object"
const char *typeName(Type type);

/** Any JSON value. Owns everything below it, and is copied deeply.
 *
 * The as...() functions throw std::bad_variant_access if the value has another
 * type; to read input files, use Reader (jsonReader.h) instead. */
class Value {
 public:
  Value() = default;
  Value(std::nullptr_t) {}
  // A template, since pointers would convert to a plain bool parameter.
  template <typename T, std::enable_if_t<std::is_same<T, bool>::value, int> = 0>
  Value(T b) : data_(b) {}
  /// Throws std::out_of_range for unsigned values that do not fit in int64_t.
  template <typename T, std::enable_if_t<std::is_integral<T>::value &&
                                             !std::is_same<T, bool>::value &&
                                             !std::is_same<T, char>::value,
                                         int> = 0>
  Value(T i) : data_(static_cast<int64_t>(i)) {
    if (i > 0 && static_cast<uint64_t>(i) >
                     static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
      throw std::out_of_range("json::Value: integer does not fit in 64 bits");
  }
  Value(char) = delete;
  Value(double d) : data_(d) {}
  Value(const char *s) : data_(std::string(s)) {}
  Value(std::string_view s) : data_(std::string(s)) {}
  Value(std::string s) : data_(std::move(s)) {}
  Value(Array a) : data_(std::move(a)) {}
  Value(Object o) : data_(std::move(o)) {}

  Value(const Value &other) = default;
  Value(Value &&other) noexcept = default;
  // By value, so that a value can be replaced by a part of itself.
  Value &operator=(Value other) noexcept {
    swap(other);
    return *this;
  }
  ~Value() = default;

  void swap(Value &other) noexcept {
    data_.swap(other.data_);
    source_.swap(other.source_);
    std::swap(line_, other.line_);
    std::swap(column_, other.column_);
  }

  Type type() const { return static_cast<Type>(data_.index()); }
  bool isNull() const { return type() == Type::kNull; }
  bool isBool() const { return type() == Type::kBool; }
  bool isInteger() const { return type() == Type::kInteger; }
  bool isDouble() const { return type() == Type::kDouble; }
  bool isNumber() const { return isInteger() || isDouble(); }
  bool isString() const { return type() == Type::kString; }
  bool isArray() const { return type() == Type::kArray; }
  bool isObject() const { return type() == Type::kObject; }

  bool asBool() const { return std::get<bool>(data_); }
  int64_t asInteger() const { return std::get<int64_t>(data_); }
  /// Also accepts integers.
  double asDouble() const {
    return isInteger() ? static_cast<double>(asInteger())
                       : std::get<double>(data_);
  }
  const std::string &asString() const { return std::get<std::string>(data_); }
  const Array &asArray() const { return std::get<Array>(data_); }
  Array &asArray() { return std::get<Array>(data_); }
  const Object &asObject() const { return std::get<Object>(data_); }
  Object &asObject() { return std::get<Object>(data_); }

  /// Member of an object; nullptr if it is missing or this is not an object.
  const Value *find(std::string_view key) const {
    return isObject() ? asObject().find(key) : nullptr;
  }

  /** Where the parser found the value: the name of the file, or an empty
   * string, and the position, counted from 1. 0 for other values. */
  std::string source() const { return source_ ? *source_ : ""; }
  int line() const { return line_; }
  int column() const { return column_; }
  void setPosition(std::shared_ptr<const std::string> source, int line,
                   int column) {
    source_ = std::move(source);
    line_ = line;
    column_ = column;
  }
  void copyPosition(const Value &other) {
    setPosition(other.source_, other.line_, other.column_);
  }

  /** Compares types and contents, including the order of object members, but
   * not positions. The integer 1 and the double 1.0 are different. */
  friend bool operator==(const Value &a, const Value &b);
  friend bool operator!=(const Value &a, const Value &b) { return !(a == b); }

 private:
  // In the order of Type.
  std::variant<std::monostate, bool, int64_t, double, std::string, Array,
               Object>
      data_;
  std::shared_ptr<const std::string> source_;  // shared by a whole file
  int line_ = 0;
  int column_ = 0;
};

struct Member {
  std::string key;
  Value value;
};

bool operator==(const Object &a, const Object &b);
inline bool operator!=(const Object &a, const Object &b) { return !(a == b); }

}  // namespace json

#endif
