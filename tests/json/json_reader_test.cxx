#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>
#include <jsonReader.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

using json::Error;
using json::Reader;
using json::Value;
using ::testing::ElementsAre;
using ::testing::IsEmpty;

Value parseOk(std::string_view text, const std::string &source = "") {
  Error error;
  json::ParseOptions options;
  options.source = source;
  const auto v = json::parse(text, options, &error);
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
  {"class": 7, "gravity": [0, "x", 1]}]})",
                          "rover.json");
  const Reader file(v);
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
                  "found string \"x\""));
  EXPECT_EQ(name, "b");
  EXPECT_THAT(gravity, ElementsAre(1, 2, 3));
}

TEST(JsonReaderTest, EveryTypeIsCheckedStrictly) {
  const Value v = parseOk(
      R"({"two": 2, "real": 1.5, "whole": 2.0, "text": "1", "null": null})");
  const Reader r(v);
  bool b;
  int i;
  double d;
  std::vector<int> list;
  EXPECT_FALSE(r.get("two", &b));
  EXPECT_FALSE(r.get("real", &i));
  EXPECT_FALSE(r.get("whole", &i));
  EXPECT_FALSE(r.get("text", &d));
  EXPECT_FALSE(r.get("null", &list));
  EXPECT_THAT(
      texts(r.errors()),
      ElementsAre("line 1:9: two: expected true, false, 1, or 0, found 2",
                  "line 1:20: real: expected integer, found 1.5",
                  "line 1:34: whole: expected integer, found 2.0",
                  "line 1:47: text: expected number, found string \"1\"",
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
  const Value v = parseOk(R"({"sim": {"dt": 1}})", "a.json");
  const Reader r(v);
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
  })",
                          "a.json");
  const Reader r(v);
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
                          "string \"x\""));
}

TEST(JsonReaderTest, CallersCanAddErrors) {
  const Value v =
      parseOk(R"({"components": [{"class": "roverControler"}]})", "a.json");
  const Reader r(v);
  r.child("components").elements()[0].child("class").addError("unknown class");
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("a.json:1:27: components[0].class: unknown class"));
}

TEST(JsonReaderTest, FlagsMayBeZeroOrOne) {
  const Value v = parseOk("a: 1, b: 0, c: true, d: 1.0, e: -1, f: yes\ng: 01");
  const Reader r(v);
  bool a = false, b = true, c = false, other = false;
  EXPECT_TRUE(r.get("a", &a));
  EXPECT_TRUE(r.get("b", &b));
  EXPECT_TRUE(r.get("c", &c));
  EXPECT_TRUE(a);
  EXPECT_FALSE(b);
  EXPECT_TRUE(c);
  for (const char *key : {"d", "e", "f", "g"}) {
    EXPECT_FALSE(r.get(key, &other)) << key;
  }
  EXPECT_THAT(
      texts(r.errors()),
      ElementsAre("line 1:25: d: expected true, false, 1, or 0, found 1.0",
                  "line 1:33: e: expected true, false, 1, or 0, found -1",
                  "line 1:40: f: expected boolean, found string \"yes\"",
                  "line 2:4: g: expected boolean, found string \"01\""));
}

TEST(JsonReaderTest, TypeErrorsShowMistypedNumbers) {
  const Value v =
      parseOk("dt: 0.0.3\nlong: " + std::string(39, 'x') + "\u00e9 and more");
  const Reader r(v);
  double d;
  r.get("dt", &d);
  r.get("long", &d);
  ASSERT_EQ(r.errors().size(), 2u);
  EXPECT_EQ(r.errors()[0].message, "expected number, found string \"0.0.3\"");
  EXPECT_EQ(r.errors()[1].message, "expected number, found string \"" +
                                       std::string(39, 'x') + "...\"");
}

TEST(JsonReaderTest, SectionsFallBackToGlobals) {
  const Value v = parseOk(R"(
    kp: 1
    verboseLevel: 2
    unusedGlobal: 3
    shadowed: 4
    sim: { shadowed: 5 }
    components: [ {class: "a"} ]
  )");
  const Reader r(v);
  int i = 0;
  const Reader sim = r.section("sim");
  EXPECT_TRUE(sim.get("kp", &i));
  EXPECT_EQ(i, 1);
  EXPECT_TRUE(sim.get("shadowed", &i));
  EXPECT_EQ(i, 5);
  // Without withGlobals(), only the object itself counts.
  EXPECT_FALSE(r.child("sim").getOptional("kp", &i));
  const Reader component = r.child("components").elements()[0];
  EXPECT_FALSE(component.getOptional("verboseLevel", &i));
  EXPECT_TRUE(component.withGlobals().getOptional("verboseLevel", &i));
  EXPECT_EQ(i, 2);
  // Sections are not globals.
  EXPECT_FALSE(component.withGlobals().optionalChild("sim").exists());
  EXPECT_TRUE(r.ok());

  EXPECT_THAT(unusedPaths(r),
              ElementsAre("unusedGlobal", "shadowed", "components[0].class"));
}

TEST(JsonReaderTest, MissingSections) {
  const Value v = parseOk("kp: 1");
  const Reader r(v);
  int i = 0;
  const Reader optional = r.optionalSection("cfg0");
  EXPECT_FALSE(optional.exists());
  EXPECT_TRUE(optional.get("kp", &i));
  EXPECT_FALSE(optional.get("kv", &i));
  const Reader required = r.section("sim");
  EXPECT_FALSE(required.get("kp", &i));
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("cfg0.kv: required value is missing",
                          "line 1:1: sim: required value is missing"));
}

TEST(JsonReaderTest, QuantitiesAreConverted) {
  const Value v = parseOk(R"(
    a_deg: 90, b_rad: 0.1, speed_rpm: 60, runTime_h: 0.5
    gravity_m_per_s2: [0, 0, -3.68]
    torque_Nm: 2
  )");
  const Reader r(v);
  double x = 0;
  EXPECT_TRUE(r.getQuantity("a", "rad", &x));
  EXPECT_DOUBLE_EQ(x, M_PI / 2);
  EXPECT_TRUE(r.getQuantity("a", "deg", &x));
  EXPECT_EQ(x, 90);
  EXPECT_TRUE(r.getQuantity("b", "rad", &x));
  EXPECT_EQ(x, 0.1);
  EXPECT_TRUE(r.getQuantity("speed", "rad_per_s", &x));
  EXPECT_DOUBLE_EQ(x, 2 * M_PI);
  EXPECT_TRUE(r.getQuantity("speed", "deg_per_s", &x));
  EXPECT_DOUBLE_EQ(x, 360);
  EXPECT_TRUE(r.getOptionalQuantity("runTime", "s", &x));
  EXPECT_EQ(x, 1800);
  std::array<double, 3> gravity{};
  EXPECT_TRUE(r.getQuantity("gravity", "m_per_s2", &gravity));
  EXPECT_THAT(gravity, ElementsAre(0, 0, -3.68));
  float torque = 0;
  EXPECT_TRUE(r.getQuantity("torque", "Nm", &torque));
  EXPECT_EQ(torque, 2.0f);
  EXPECT_FALSE(r.getOptionalQuantity("missing", "s", &x));
  EXPECT_TRUE(r.ok());
  EXPECT_THAT(unusedPaths(r), IsEmpty());
  EXPECT_THROW(r.getQuantity("a", "furlong", &x), std::invalid_argument);
}

TEST(JsonReaderTest, QuantityInTwoUnitsIsAnError) {
  const Value v = parseOk("angle_deg: 90\nangle_rad: 1.57\nsim: {}");
  double x = 0;
  const Reader r(v);
  EXPECT_TRUE(r.getOptionalQuantity("angle", "rad", &x));
  EXPECT_THAT(texts(r.errors()),
              ElementsAre("line 2:12: angle_rad: same quantity as angle_deg on "
                          "line 1"));
}

TEST(JsonReaderTest, QuantitiesFallBackToGlobalsInAnyUnit) {
  const Value v = parseOk(R"(
    limit_deg: 180
    tol_deg: 1
    sim: {limit_rad: 1}
  )");
  const Reader r(v);
  double x = 0;
  EXPECT_TRUE(r.section("sim").getQuantity("limit", "rad", &x));
  EXPECT_EQ(x, 1);
  EXPECT_TRUE(r.section("sim").getQuantity("tol", "deg", &x));
  EXPECT_EQ(x, 1);
  EXPECT_TRUE(r.ok());
  EXPECT_THAT(unusedPaths(r), ElementsAre("limit_deg"));
}

TEST(JsonReaderTest, UnsuitableUnitsAreExplained) {
  const Value v = parseOk(R"(
    a_degrees: 90
    b: 1
    c_kg: 2
    d_grad: 3
    d_limit_deg: 4
  )");
  const Reader r(v);
  double x = 0;
  EXPECT_FALSE(r.getQuantity("a", "rad", &x));
  EXPECT_FALSE(r.getQuantity("b", "s", &x));
  EXPECT_FALSE(r.getQuantity("c", "m", &x));
  EXPECT_FALSE(r.getOptionalQuantity("d", "rad", &x));
  EXPECT_FALSE(r.getQuantity("e", "rad", &x));
  EXPECT_FALSE(r.getQuantity("f", "m", &x));
  EXPECT_THAT(
      texts(r.errors()),
      ElementsAre(
          "line 2:16: a_degrees: \"degrees\" is not a suitable unit, expected "
          "a_rad, a_deg",
          "line 3:8: b: needs a unit, expected b_s, b_h",
          "line 4:11: c_kg: \"kg\" is not a suitable unit, expected c_m",
          "line 2:5: e_rad: required value is missing (expected one of: e_rad, "
          "e_deg)",
          "line 2:5: f_m: required value is missing"));
  EXPECT_THAT(texts(r.unused()),
              ElementsAre("line 5:13: d_grad: unknown or unused value "
                          "(\"grad\" is not a suitable unit, expected d_rad, "
                          "d_deg)",
                          "line 6:18: d_limit_deg: unknown or unused value"));
}

TEST(JsonReaderTest, QuantityOfAnObject) {
  const Value v = parseOk("twist_deg: {min: 0, max: 180}");
  const Reader r(v);
  double scale = 0;
  double max = 0;
  const Reader twist = r.quantity("twist", "rad", &scale);
  EXPECT_TRUE(twist.get("max", &max));
  EXPECT_DOUBLE_EQ(max * scale, M_PI);
  EXPECT_THAT(unusedPaths(r), ElementsAre("twist_deg.min"));
}

TEST(JsonReaderTest, NameOrIndex) {
  const Value v = parseOk("[1, \"c\", 3, -1, \"x\", 1.0, true]");
  const Reader r(v);
  const std::vector<std::string> names{"a", "b", "c"};
  std::vector<size_t> found;
  for (const Reader &e : r.elements()) {
    size_t i;
    if (e.readNameOrIndex(names, &i)) found.push_back(i);
  }
  EXPECT_THAT(found, ElementsAre(1, 2));
  EXPECT_THAT(
      texts(r.errors()),
      ElementsAre(
          "line 1:10: [2]: index 3 is out of range (there are 3, counted from "
          "0)",
          "line 1:13: [3]: index -1 is out of range (there are 3, counted from "
          "0)",
          "line 1:17: [4]: unknown name \"x\", expected one of: a, b, c",
          "line 1:22: [5]: expected name or index, found number",
          "line 1:27: [6]: expected name or index, found boolean"));
}

TEST(JsonReaderTest, UnusedValuesAreWarningsOrErrors) {
  const Value v = parseOk("typo: 1");
  std::vector<Error> warnings;
  const Reader lenient(v);
  EXPECT_TRUE(lenient.reportUnused(json::UnusedValues::kWarn, &warnings));
  EXPECT_THAT(texts(warnings),
              ElementsAre("line 1:7: typo: unknown or unused value"));
  const Reader strict(v);
  EXPECT_FALSE(strict.reportUnused(json::UnusedValues::kError, &warnings));
  EXPECT_EQ(warnings.size(), 1u);
  EXPECT_EQ(texts(strict.errors()), texts(warnings));
}

}  // namespace
