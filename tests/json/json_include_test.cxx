#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonInclude.h>
#include <jsonReader.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

using json::Array;
using json::Error;
using json::Object;
using json::Value;
using ::testing::EndsWith;
using ::testing::HasSubstr;

/// Every test has a directory of its own.
class JsonIncludeTest : public testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::path(testing::TempDir()) /
           (std::string("d2k_json_") +
            testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_ / "sub");
  }
  void TearDown() override { fs::remove_all(dir_); }

  std::string path(const std::string &name) const {
    return (dir_ / name).string();
  }
  void write(const std::string &name, const std::string &text) const {
    std::ofstream(path(name)) << text;
  }

  Value loadOk(const std::string &name) {
    Error error;
    const std::optional<Value> v =
        json::loadFile(path(name), {}, &error, &warnings_);
    EXPECT_TRUE(v.has_value()) << error.toString();
    return v.value_or(Value());
  }
  Error loadError(const std::string &name) {
    Error error;
    EXPECT_FALSE(json::loadFile(path(name), {}, &error).has_value());
    return error;
  }

  fs::path dir_;
  std::vector<Error> warnings_;
};

TEST_F(JsonIncludeTest, FileWithoutIncludes) {
  write("a.hjson", "x: 1");
  EXPECT_EQ(loadOk("a.hjson"), Value(Object{{"x", 1}}));
}

TEST_F(JsonIncludeTest, OwnValuesOverrideIncludedOnes) {
  write("base.hjson", R"(
    dt_s: 0.1
    sim: {level: 1, solver: {tol: 1, steps: 2}, list: [1, 2, 3]}
    other: {a: 1}
    kind: 1
  )");
  write("main.hjson", R"(
    include: ["base.hjson"]
    sim: {solver: {tol: 5}, list: [9], extra: true}
    kind: {now: "an object"}
  )");
  EXPECT_EQ(loadOk("main.hjson"),
            Value(Object{
                {"dt_s", 0.1},
                {"sim", Object{{"level", 1},
                               {"solver", Object{{"tol", 5}, {"steps", 2}}},
                               {"list", Array{9}},
                               {"extra", true}}},
                {"other", Object{{"a", 1}}},
                {"kind", Object{{"now", "an object"}}},
            }));
}

TEST_F(JsonIncludeTest, LaterIncludesOverrideEarlierOnes) {
  write("a.hjson", "x: 1, y: 1, z: 1");
  write("b.hjson", "y: 2, z: 2");
  write("main.hjson", "z: 3\ninclude: [\n  a.hjson\n  b.hjson\n]");
  EXPECT_EQ(loadOk("main.hjson"), Value(Object{{"x", 1}, {"y", 2}, {"z", 3}}));
}

TEST_F(JsonIncludeTest, OverrideWorksAcrossUnits) {
  write("base.hjson", "o: {angle_deg: 90, angle_m: 1, angle_limit_deg: 5}");
  write("main.hjson", "include: ['base.hjson'], o: {angle_rad: 1.5}");
  EXPECT_EQ(loadOk("main.hjson"),
            Value(Object{{"o", Object{{"angle_m", 1},
                                      {"angle_limit_deg", 5},
                                      {"angle_rad", 1.5}}}}));

  // Two units in one file stay an error for the Reader.
  write("both.hjson",
        "include: ['base.hjson'], o: {angle_rad: 1.5, angle_deg: 80}");
  const Value both = loadOk("both.hjson");
  const json::Reader reader(both);
  double x = 0;
  reader.child("o").getQuantity("angle", "rad", &x);
  EXPECT_FALSE(reader.ok());
}

TEST_F(JsonIncludeTest, PathsAreRelativeToTheIncludingFile) {
  write("main.hjson", "include: ['sub/a.hjson']");
  write("sub/a.hjson", "include: ['b.hjson', '../c.hjson']");
  write("sub/b.hjson", "b: 1");
  write("c.hjson", "include: ['" + path("d.hjson") + "'], c: 1");
  write("d.hjson", "d: 1");
  EXPECT_EQ(loadOk("main.hjson"), Value(Object{{"b", 1}, {"d", 1}, {"c", 1}}));
}

TEST_F(JsonIncludeTest, SameFileMayBeIncludedTwice) {
  write("main.hjson", "include: ['a.hjson', 'b.hjson']");
  write("a.hjson", "include: ['common.hjson'], a: 1");
  write("b.hjson", "include: ['common.hjson'], b: 1");
  write("common.hjson", "x: text,");
  EXPECT_EQ(loadOk("main.hjson"),
            Value(Object{{"x", "text,"}, {"a", 1}, {"b", 1}}));
  EXPECT_EQ(warnings_.size(), 1u);
}

TEST_F(JsonIncludeTest, ManyDiamondsDoNotTakeForever) {
  for (int i = 0; i < 60; i++) {
    const std::string next = std::to_string(i + 1) + ".hjson";
    write(std::to_string(i) + ".hjson",
          "include: ['" + next + "', 'sub/../" + next + "']");
  }
  write("60.hjson", "x: 1");
  EXPECT_EQ(loadOk("0.hjson"), Value(Object{{"x", 1}}));
}

TEST_F(JsonIncludeTest, CyclesAreErrors) {
  write("a.hjson", "x: 1\ninclude: ['sub/b.hjson']");
  write("sub/b.hjson", "include: ['../a.hjson']");
  const Error e = loadError("a.hjson");
  EXPECT_EQ(e.source, path("sub/b.hjson"));
  EXPECT_EQ(e.line, 1);
  EXPECT_EQ(e.path, "include[0]");
  EXPECT_EQ(e.message, "files include each other: " + path("a.hjson") + " -> " +
                           path("sub/b.hjson") + " -> " + path("a.hjson"));

  write("self.hjson", "include: ['./self.hjson']");
  EXPECT_THAT(loadError("self.hjson").message, HasSubstr("include each other"));
}

TEST_F(JsonIncludeTest, ErrorsNameTheRightFile) {
  write("missing.hjson", "x: 1\ninclude: ['nope.hjson']");
  EXPECT_EQ(loadError("missing.hjson").toString(),
            path("missing.hjson") + ":2:11: include[0]: cannot find file " +
                path("nope.hjson"));

  write("bad.hjson", "x: 1\ny");
  write("main.hjson", "include: ['bad.hjson']");
  EXPECT_THAT(loadError("main.hjson").toString(),
              HasSubstr(path("bad.hjson") + ":2:2: expected ':'"));

  write("array.hjson", "[1]");
  write("main2.hjson", "include: ['array.hjson']");
  EXPECT_THAT(loadError("main2.hjson").toString(),
              EndsWith("array.hjson:1:1: expected object, found array"));

  write("string.hjson", "include: bad.hjson");
  EXPECT_THAT(
      loadError("string.hjson").toString(),
      EndsWith("1:10: include: expected array, found string \"bad.hjson\""));
  write("number.hjson", "include: [1]");
  EXPECT_THAT(loadError("number.hjson").message, HasSubstr("expected string"));
  write("empty.hjson", "include: ['']");
  EXPECT_EQ(loadError("empty.hjson").message, "empty file name");
  EXPECT_THAT(loadError("does_not_exist.hjson").message,
              HasSubstr("cannot read file"));
}

TEST_F(JsonIncludeTest, ReaderMessagesNameTheRightFile) {
  write("base.hjson", "sim: {\n  dt: x\n  typo: 1\n}");
  write("main.hjson", "include: ['base.hjson']\nsim: {level: 1.5}\nother: 2");
  const Value v = loadOk("main.hjson");
  const json::Reader reader(v);
  double dt;
  int level;
  reader.section("sim").get("dt", &dt);
  reader.section("sim").get("level", &level);
  ASSERT_EQ(reader.errors().size(), 2u);
  EXPECT_THAT(reader.errors()[0].toString(),
              HasSubstr("base.hjson:2:7: sim.dt: expected number"));
  EXPECT_THAT(reader.errors()[1].toString(),
              HasSubstr("main.hjson:2:14: sim.level: expected integer"));
  const std::vector<Error> unused = reader.unused();
  ASSERT_EQ(unused.size(), 2u);
  EXPECT_THAT(unused[0].toString(), HasSubstr("base.hjson:3:9: sim.typo"));
  EXPECT_THAT(unused[1].toString(), HasSubstr("main.hjson:3:8: other"));
}

}  // namespace
