#include "jsonValue.h"

#include <algorithm>

namespace json {

namespace {
// Smaller objects are searched linearly.
constexpr size_t kIndexThreshold = 16;
}  // namespace

Object::Object() = default;
Object::Object(const Object &other) = default;
Object::Object(Object &&other) noexcept = default;
Object &Object::operator=(const Object &other) = default;
Object &Object::operator=(Object &&other) noexcept = default;
Object::~Object() = default;

Object::Object(std::initializer_list<Member> members) {
  for (const Member &m : members) set(m.key, m.value);
}

size_t Object::size() const { return members_.size(); }
bool Object::empty() const { return members_.empty(); }
Object::const_iterator Object::begin() const { return members_.begin(); }
Object::const_iterator Object::end() const { return members_.end(); }

size_t Object::indexOf(std::string_view key) const {
  if (members_.size() > kIndexThreshold) {
    const auto it = index_.find(std::string(key));
    return it == index_.end() ? kNotFound : it->second;
  }
  for (size_t i = 0; i < members_.size(); i++) {
    if (members_[i].key == key) return i;
  }
  return kNotFound;
}

void Object::rebuildIndex() {
  index_.clear();
  if (members_.size() <= kIndexThreshold) return;
  for (size_t i = 0; i < members_.size(); i++) index_[members_[i].key] = i;
}

const Value *Object::find(std::string_view key) const {
  const size_t i = indexOf(key);
  return i == kNotFound ? nullptr : &members_[i].value;
}

Value *Object::find(std::string_view key) {
  const size_t i = indexOf(key);
  return i == kNotFound ? nullptr : &members_[i].value;
}

void Object::set(std::string key, Value value) {
  if (Value *old = find(key)) {
    *old = std::move(value);
    return;
  }
  members_.push_back({std::move(key), std::move(value)});
  if (members_.size() == kIndexThreshold + 1) {
    rebuildIndex();
  } else if (members_.size() > kIndexThreshold) {
    index_[members_.back().key] = members_.size() - 1;
  }
}

bool Object::erase(std::string_view key) {
  const size_t i = indexOf(key);
  if (i == kNotFound) return false;
  members_.erase(members_.begin() + i);
  rebuildIndex();
  return true;
}

const char *typeName(Type type) {
  switch (type) {
    case Type::kNull:
      return "null";
    case Type::kBool:
      return "boolean";
    case Type::kInteger:
    case Type::kDouble:
      return "number";
    case Type::kString:
      return "string";
    case Type::kArray:
      return "array";
    case Type::kObject:
      return "object";
  }
  return "unknown";
}

bool operator==(const Value &a, const Value &b) { return a.data_ == b.data_; }

bool operator==(const Object &a, const Object &b) {
  return a.size() == b.size() &&
         std::equal(a.begin(), a.end(), b.begin(),
                    [](const Member &x, const Member &y) {
                      return x.key == y.key && x.value == y.value;
                    });
}

}  // namespace json
