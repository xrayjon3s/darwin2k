#include <gtest/gtest.h>
#include <jsonValue.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace {

using json::Array;
using json::Object;
using json::Type;
using json::Value;

std::vector<std::string> keysOf(const Object &object) {
  std::vector<std::string> keys;
  for (const json::Member &m : object) keys.push_back(m.key);
  return keys;
}

TEST(JsonValueTest, ConstructorsChooseTheType) {
  EXPECT_EQ(Value().type(), Type::kNull);
  EXPECT_EQ(Value(nullptr).type(), Type::kNull);
  EXPECT_EQ(Value(true).type(), Type::kBool);
  EXPECT_EQ(Value(1).type(), Type::kInteger);
  EXPECT_EQ(Value(1ul).type(), Type::kInteger);
  EXPECT_EQ(Value(1.0).type(), Type::kDouble);
  EXPECT_EQ(Value(1.0f).type(), Type::kDouble);
  EXPECT_EQ(Value("text").type(), Type::kString);
  EXPECT_EQ(Value(std::string("text")).type(), Type::kString);
  EXPECT_EQ(Value(Array()).type(), Type::kArray);
  EXPECT_EQ(Value(Object()).type(), Type::kObject);
  EXPECT_FALSE((std::is_constructible<Value, int *>::value));
  EXPECT_FALSE((std::is_constructible<Value, char>::value));
}

TEST(JsonValueTest, UnsignedIntegersHaveToFit) {
  EXPECT_EQ(Value(uint64_t{INT64_MAX}).asInteger(), INT64_MAX);
  EXPECT_THROW(Value(uint64_t{INT64_MAX} + 1), std::out_of_range);
}

TEST(JsonValueTest, AccessChecksTheType) {
  EXPECT_EQ(Value(3).asInteger(), 3);
  EXPECT_EQ(Value(3).asDouble(), 3.0);
  EXPECT_THROW(Value(3.0).asInteger(), std::bad_variant_access);
  EXPECT_THROW(Value("3").asDouble(), std::bad_variant_access);
  EXPECT_EQ(Value(3).find("key"), nullptr);
}

TEST(JsonValueTest, CopiesAreIndependent) {
  Value a(Object{{"list", Array{1, 2}}});
  Value b = a;
  b.asObject().find("list")->asArray().push_back(3);
  EXPECT_EQ(a.find("list")->asArray().size(), 2u);
  EXPECT_EQ(b.find("list")->asArray().size(), 3u);
}

TEST(JsonValueTest, ValueCanBeReplacedByItsOwnPart) {
  Value v(Array{Array{1, 2}, "other"});
  v = v.asArray()[0];
  EXPECT_EQ(v, Value(Array{1, 2}));

  v = Value(Object{{"a", Object{{"b", 1}}}});
  v = std::move(*v.asObject().find("a"));
  EXPECT_EQ(v, Value(Object{{"b", 1}}));
}

TEST(JsonValueTest, EqualityIncludesTypeAndOrderButNotPosition) {
  EXPECT_NE(Value(1), Value(1.0));
  EXPECT_NE(Value(Object{{"a", 1}, {"b", 2}}),
            Value(Object{{"b", 2}, {"a", 1}}));
  Value moved(1);
  moved.setPosition(nullptr, 3, 4);
  EXPECT_EQ(moved, Value(1));
}

TEST(JsonObjectTest, KeepsInsertionOrder) {
  Object object;
  object.set("zebra", 1);
  object.set("ant", 2);
  object.set("mouse", 3);
  object.set("zebra", 4);
  EXPECT_EQ(keysOf(object),
            (std::vector<std::string>{"zebra", "ant", "mouse"}));
  EXPECT_EQ(*object.find("zebra"), Value(4));
}

// Large objects use an index, so everything is tried on both sides of the
// switch.
TEST(JsonObjectTest, FindSetAndEraseWorkForAllSizes) {
  for (int size = 0; size < 40; size++) {
    Object object;
    for (int i = 0; i < size; i++) object.set("k" + std::to_string(i), i);
    ASSERT_EQ(object.size(), static_cast<size_t>(size));
    for (int i = 0; i < size; i++) {
      ASSERT_TRUE(object.contains("k" + std::to_string(i)));
      EXPECT_EQ(object.find("k" + std::to_string(i))->asInteger(), i);
    }
    EXPECT_FALSE(object.contains("missing"));
    EXPECT_FALSE(object.erase("missing"));

    const Object copy = object;
    for (int i = 0; i < size; i += 2) {
      EXPECT_TRUE(object.erase("k" + std::to_string(i)));
    }
    for (int i = 0; i < size; i++) {
      const Value *v = object.find("k" + std::to_string(i));
      EXPECT_EQ(v != nullptr, i % 2 == 1);
      if (v) EXPECT_EQ(v->asInteger(), i);
    }
    EXPECT_EQ(copy.size(), static_cast<size_t>(size));
  }
}

}  // namespace
