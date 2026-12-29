#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>
#include <jsonReader.h>

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace {

using json::Error;
using json::Reader;
using json::Value;
using ::testing::ElementsAre;
using ::testing::IsEmpty;

Value parseOk(std::string_view text) {
  Error error;
  const auto v = json::parse(text, {}, &error);
  EXPECT_TRUE(v.has_value()) << text << "\n" << error.toString();
  return v.value_or(Value());
}

std::vector<std::string> texts(const std::vector<Error> &errors) {
  std::vector<std::string> result;
  for (const Error &e : errors) result.push_back(e.toString());
  return result;
}

std::vector<std::string> unusedPaths(const Reader &reader) {
  std::vector<std::string> result;
  for (const Error &e : reader.unused()) result.push_back(e.path);
  return result;
}

TEST(JsonReaderTest, ReadsAllTypes) {
  const Value v = parseOk(R"({
    "flag": true, "count": 3, "dt": 0.25, "mass": 2, "name": "rover",
    "gravity": [0, 0, -3.68], "steps": [1, 2], "names": ["a", "b"],
    "any": {"x": 1}})");
  const Reader r(v);

  bool flag = false;
  int count = 0;
  double dt = 0;
  float mass = 0;
  std::string name;
  std::array<double, 3> gravity{};
  std::vector<int> steps;
  std::vector<std::string> names;
  Value any;
  EXPECT_TRUE(r.get("flag", &flag));
  EXPECT_TRUE(r.get("count", &count));
  EXPECT_TRUE(r.get("dt", &dt));
  EXPECT_TRUE(r.get("mass", &mass));
  EXPECT_TRUE(r.get("name", &name));
  EXPECT_TRUE(r.get("gravity", &gravity));
  EXPECT_TRUE(r.get("steps", &steps));
  EXPECT_TRUE(r.get("names", &names));
  EXPECT_TRUE(r.get("any", &any));

  EXPECT_TRUE(flag);
  EXPECT_EQ(count, 3);
  EXPECT_EQ(dt, 0.25);
  EXPECT_EQ(mass, 2.0f);
  EXPECT_EQ(name, "rover");
  EXPECT_THAT(gravity, ElementsAre(0, 0, -3.68));
  EXPECT_THAT(steps, ElementsAre(1, 2));
  EXPECT_THAT(names, ElementsAre("a", "b"));
  EXPECT_EQ(any, Value(json::Object{{"x", 1}}));
  EXPECT_TRUE(r.ok());
  EXPECT_THAT(unusedPaths(r), IsEmpty());
}

TEST(JsonReaderTest, TypeErrorsNamePathAndPosition) {
  const Value v = parseOk(R"({"components": [
  {"class": "a"},
  {"class": "b"},
  {"class": 7, "gravity": [0, "x", 1]}]})");
  const Reader file(v, "rover.json");
  std::string name = "unchanged";
  std::array<double, 3> gravity{{1, 2, 3}};
  for (const Reader &c : file.child("components").elements()) {
    c.get("class", &name);
    c.getOptional("gravity", &gravity);
  }
  EXPECT_THAT(
      texts(file.errors()),
      ElementsAre("rover.json:4:13: components[2].class: expected string, "
                  "found number",
                  "rover.json:4:31: components[2].gravity[1]: expected number, "
                  "found string"));
  EXPECT_EQ(name, "b");
  EXPECT_THAT(gravity, ElementsAre(1, 2, 3));
}

TEST(JsonReaderTest, EveryTypeIsCheckedStrictly) {
  const Value v = parseOk(
      R"({"one": 1, "real": 1.5, "whole": 2.0, "text": "1", "null": null})");
  const Reader r(v);
  bool b;
  int i;
  double d;
  std::vector<int> list;
  EXPECT_FALSE(r.get("one", &b));
  EXPECT_FALSE(r.get("real", &i));
  EXPECT_FALSE(r.get("whole", &i));
  EXPECT_FALSE(r.get("text", &d));
  EXPECT_FALSE(r.get("null", &list));
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("line 1:9: one: expected boolean, found number",
                          "line 1:20: real: expected integer, found 1.5",
                          "line 1:34: whole: expected integer, found 2.0",
                          "line 1:47: text: expected number, found string",
                          "line 1:60: null: expected array, found null"));
}

TEST(JsonReaderTest, NumbersHaveToBeInRange) {
  const Value v = parseOk(
      R"({"big": 3000000000, "negative": -1, "huge": 1e300,
          "max": 9223372036854775807})");
  const Reader r(v);
  int i;
  unsigned u;
  float f;
  unsigned long ul;
  int64_t i64;
  EXPECT_FALSE(r.get("big", &i));
  EXPECT_TRUE(r.get("big", &u));
  EXPECT_FALSE(r.get("negative", &u));
  EXPECT_FALSE(r.get("negative", &ul));
  EXPECT_FALSE(r.get("huge", &f));
  EXPECT_TRUE(r.get("max", &ul));
  EXPECT_TRUE(r.get("max", &i64));
  EXPECT_EQ(u, 3000000000u);
  EXPECT_EQ(i64, INT64_MAX);
  ASSERT_EQ(r.errors().size(), 4u);
  EXPECT_EQ(r.errors()[0].message,
            "3000000000 is out of range (-2147483648 to 2147483647)");
  EXPECT_EQ(r.errors()[3].message, "1e+300 is out of range");
}

TEST(JsonReaderTest, FixedSizeArraysCheckTheLength) {
  const Value v = parseOk(R"({"gravity": [0, 1]})");
  const Reader r(v);
  std::array<double, 3> gravity;
  EXPECT_FALSE(r.get("gravity", &gravity));
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("line 1:13: gravity: expected 3 elements, found 2"));
}

TEST(JsonReaderTest, OptionalValuesKeepTheirDefault) {
  const Value v = parseOk(R"({"a": 1, "bad": "x"})");
  const Reader r(v);
  int value = 5;
  EXPECT_FALSE(r.getOptional("missing", &value));
  EXPECT_EQ(value, 5);
  EXPECT_TRUE(r.getOptional("a", &value));
  EXPECT_EQ(value, 1);
  EXPECT_EQ(r.getOr("missing", 0.5), 0.5);
  EXPECT_FALSE(r.optionalChild("missing").exists());
  EXPECT_TRUE(r.ok());
  // A wrong type is an error all the same.
  EXPECT_EQ(r.getOr("bad", 7), 7);
  EXPECT_FALSE(r.ok());
}

TEST(JsonReaderTest, MissingValuesAreReportedOnce) {
  const Value v = parseOk(R"({"sim": {"dt": 1}})");
  const Reader r(v, "a.json");
  double d;
  EXPECT_FALSE(r.child("sim").get("endTime", &d));
  const Reader missing = r.child("solver");
  EXPECT_FALSE(missing.exists());
  EXPECT_FALSE(missing.get("tol", &d));
  EXPECT_FALSE(missing.child("deeper").get("tol", &d));
  EXPECT_THAT(missing.elements(), IsEmpty());
  EXPECT_THAT(missing.members(), IsEmpty());
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("a.json:1:9: sim.endTime: required value is missing",
                          "a.json:1:1: solver: required value is missing"));
}

TEST(JsonReaderTest, WrongContainersAreReportedOnce) {
  const Value v = parseOk(R"({"sim": [1], "list": {"a": 1}})");
  const Reader r(v);
  int i;
  const Reader sim = r.child("sim");
  EXPECT_FALSE(sim.get("dt", &i));
  EXPECT_FALSE(sim.getOptional("endTime", &i));
  EXPECT_THAT(r.child("list").elements(), IsEmpty());
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("line 1:9: sim: expected object, found array",
                          "line 1:22: list: expected array, found object"));
  EXPECT_THAT(unusedPaths(r), IsEmpty());
}

TEST(JsonReaderTest, WrongTypeIsAnErrorEvenAfterASuccessfulRead) {
  const Value v = parseOk(R"({"a": 1})");
  const Reader r(v);
  int i;
  std::string s;
  EXPECT_TRUE(r.get("a", &i));
  EXPECT_FALSE(r.get("a", &s));
  EXPECT_FALSE(r.ok());
}

TEST(JsonReaderTest, Enums) {
  enum Mode { MIN, MAX, AVG };
  const json::EnumNames<Mode> names{{"MIN", MIN}, {"MAX", MAX}, {"AVG", AVG}};
  const Value v = parseOk(R"({"good": "MAX", "bad": "MXA", "number": 1})");
  const Reader r(v);
  Mode mode = AVG;
  EXPECT_FALSE(r.getOptionalEnum("missing", names, &mode));
  EXPECT_EQ(mode, AVG);
  EXPECT_TRUE(r.getEnum("good", names, &mode));
  EXPECT_EQ(mode, MAX);
  EXPECT_FALSE(r.getEnum("bad", names, &mode));
  EXPECT_FALSE(r.getEnum("number", names, &mode));
  EXPECT_THAT(
      texts(r.errors()),
      ElementsAre("line 1:24: bad: unknown name \"MXA\", expected one of: "
                  "MIN, MAX, AVG",
                  "line 1:41: number: expected string, found number"));
  // Most of darwin2k keeps enum values in an int.
  int i = -1;
  EXPECT_TRUE(r.getEnum("good", {{"MIN", MIN}, {"MAX", MAX}}, &i));
  EXPECT_EQ(i, MAX);
}

TEST(JsonReaderTest, UnusedFindsMisspelledNames) {
  const Value v = parseOk(R"({
    "dt": 0.1,
    "startPuased": true,
    "sections": {"a": {"kp": 1, "odd key": 2}, "b": {"x": 1}},
    "components": [{"class": "c", "driveKpp": 8}],
    "whole": {"any": [1, 2]}
  })");
  const Reader r(v, "a.json");
  double d;
  std::string s;
  Value whole;
  r.get("dt", &d);
  r.getOptional("startPaused", &d);
  r.child("sections").child("a").get("kp", &d);
  for (const Reader &c : r.child("components").elements()) c.get("class", &s);
  r.get("whole", &whole);
  EXPECT_THAT(unusedPaths(r),
              ElementsAre("startPuased", "sections.a[\"odd key\"]",
                          "sections.b", "components[0].driveKpp"));
  EXPECT_EQ(texts(r.unused())[0],
            "a.json:3:20: startPuased: unknown or unused value");
  EXPECT_THAT(unusedPaths(r.child("components")),
              ElementsAre("components[0].driveKpp"));
  // Only information, until the caller decides that it is an error.
  EXPECT_TRUE(r.ok());

  r.child("sections").markUsed();
  EXPECT_THAT(unusedPaths(r),
              ElementsAre("startPuased", "components[0].driveKpp"));
}

TEST(JsonReaderTest, MembersGiveKeysInOrder) {
  const Value v = parseOk(R"({"z": 1, "a": 2, "m m": "x"})");
  const Reader r(v);
  std::vector<std::string> keys;
  for (const auto &[key, reader] : r.members()) {
    keys.push_back(key);
    int i;
    reader.read(&i);
  }
  EXPECT_THAT(keys, ElementsAre("z", "a", "m m"));
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("line 1:25: [\"m m\"]: expected integer, found "
                          "string"));
}

TEST(JsonReaderTest, CallersCanAddErrors) {
  const Value v = parseOk(R"({"components": [{"class": "roverControler"}]})");
  const Reader r(v, "a.json");
  r.child("components").elements()[0].child("class").addError("unknown class");
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("a.json:1:27: components[0].class: unknown class"));
}

}  // namespace
