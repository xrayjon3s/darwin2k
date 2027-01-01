#include <gtest/gtest.h>
#include <math.h>

#include <fstream>
#include <string>
#include <vector>

#define D2K_INTERNAL
#include <jsonReader.h>
#include <paramParser.h>
#include <matrix.h>

namespace {

class ParamParserTest : public testing::Test {
 protected:
  int parse(const std::string &text) {
    const std::string name = path(".hjson");
    std::ofstream(name) << text;
    const int result = parser_.parseFile(name.c_str());
    remove(name.c_str());
    return result;
  }

  // Tests can run at the same time, so each needs files of its own.
  static std::string path(const std::string &suffix) {
    return testing::TempDir() + "param_parser_test_" +
           testing::UnitTest::GetInstance()->current_test_info()->name() +
           suffix;
  }

  /// Text that is printed by the function
  template <class F>
  static std::string output(F f) {
    testing::internal::CaptureStdout();
    testing::internal::CaptureStderr();
    f();
    fflush(stdout);
    return testing::internal::GetCapturedStdout() +
           testing::internal::GetCapturedStderr();
  }

  paramParser parser_;
};

TEST_F(ParamParserTest, ReadsEachType) {
  ASSERT_TRUE(
      parse("i: 3\n"
            "yes: true\n"
            "d: 2.5\n"
            "whole: 4\n"
            "s: some text\n"
            "mode: second\n"
            "t: [1, 2, 3]\n"
            "q: [2, 0, 0, 0]\n"
            "ints: [1, 5]\n"
            "strings: [\"a\", \"b\"]\n"));
  int i = 0;
  EXPECT_TRUE(parser_.getInt("i", i));
  EXPECT_EQ(i, 3);
  EXPECT_TRUE(parser_.getInt("yes", i));
  EXPECT_EQ(i, 1);
  double d = 0;
  EXPECT_TRUE(parser_.getDouble("d", d));
  EXPECT_EQ(d, 2.5);
  EXPECT_TRUE(parser_.getDouble("whole", d));
  EXPECT_EQ(d, 4);
  const char *s = nullptr;
  ASSERT_TRUE(parser_.getString("s", s));
  EXPECT_STREQ(s, "some text");
  EXPECT_TRUE(parser_.getEnum("mode", {"first", "second"}, i));
  EXPECT_EQ(i, 1);
  triple t;
  EXPECT_TRUE(parser_.getTriple("t", t));
  EXPECT_EQ(t(0), 1);
  EXPECT_EQ(t(2), 3);
  quaternion q;
  EXPECT_TRUE(parser_.getQuaternion("q", q));
  EXPECT_EQ(q.w(), 1);
  std::vector<int> ints;
  EXPECT_TRUE(parser_.getInts("ints", ints));
  EXPECT_EQ(ints, (std::vector<int>{1, 5}));
  std::vector<double> doubles;
  EXPECT_TRUE(parser_.getDoubles("ints", doubles));
  EXPECT_EQ(doubles, (std::vector<double>{1, 5}));
  EXPECT_FALSE(parser_.getDoubles("nothing", doubles, 1));
  std::vector<std::string> strings;
  EXPECT_TRUE(parser_.getStrings("strings", strings));
  EXPECT_EQ(strings, (std::vector<std::string>{"a", "b"}));
  EXPECT_TRUE(parser_.ok());
}

TEST_F(ParamParserTest, ConvertsUnits) {
  ASSERT_TRUE(
      parse("angle_deg: 180\n"
            "dt_s: 0.5\n"
            "pos_m: [1, 2, 3]\n"
            "angles_deg: [90, 180, 360]\n"));
  double angle = 0, dt = 0;
  EXPECT_TRUE(parser_.GET_QUANTITY(angle, "rad"));
  EXPECT_DOUBLE_EQ(angle, M_PI);
  EXPECT_TRUE(parser_.GET_QUANTITY(dt, "s"));
  EXPECT_EQ(dt, 0.5);
  triple pos;
  EXPECT_TRUE(parser_.GET_QUANTITY(pos, "m"));
  EXPECT_EQ(pos(1), 2);
  std::vector<double> angles;
  EXPECT_TRUE(parser_.GET_QUANTITY(angles, "rad"));
  ASSERT_EQ(angles.size(), 3u);
  EXPECT_DOUBLE_EQ(angles[0], M_PI / 2);
}

TEST_F(ParamParserTest, KeepsVariablesWithoutValue) {
  ASSERT_TRUE(parse("a: 1\n"));
  int b = 7;
  EXPECT_NE(output([&] { EXPECT_FALSE(parser_.GET_INT(b)); }).find(" b"),
            std::string::npos);
  EXPECT_EQ(output([&] { EXPECT_FALSE(parser_.QGET_INT(b)); }), "");
  EXPECT_EQ(b, 7);
  EXPECT_TRUE(parser_.ok());
}

TEST_F(ParamParserTest, ReportsWrongTypeEvenIfQuiet) {
  ASSERT_TRUE(parse("a: text\nmode: third\n"));
  int a = 7;
  EXPECT_NE(output([&] { EXPECT_FALSE(parser_.QGET_INT(a)); }), "");
  EXPECT_EQ(a, 7);
  EXPECT_FALSE(parser_.ok());
  EXPECT_FALSE(parser_.getEnum("mode", {"first", "second"}, a, 1));
}

TEST_F(ParamParserTest, SectionsFallBackToGlobalValues) {
  ASSERT_TRUE(
      parse("dt_s: 0.1\n"
            "level: 1\n"
            "section: {level: 2}\n"
            "other: {level: 3}\n"));
  int level = 0;
  double dt = 0;
  ASSERT_TRUE(parser_.pushContext("section"));
  EXPECT_TRUE(parser_.GET_INT(level));
  EXPECT_EQ(level, 2);
  EXPECT_TRUE(parser_.GET_QUANTITY(dt, "s"));
  EXPECT_EQ(dt, 0.1);
  ASSERT_TRUE(parser_.pushContext("other"));
  EXPECT_TRUE(parser_.GET_INT(level));
  EXPECT_EQ(level, 3);
  EXPECT_FALSE(parser_.pushContext("missing", 1));
  EXPECT_TRUE(parser_.popContext());
  EXPECT_TRUE(parser_.popContext());
  EXPECT_TRUE(parser_.GET_INT(level));
  EXPECT_EQ(level, 1);
  output([&] { EXPECT_FALSE(parser_.popContext()); });
}

TEST_F(ParamParserTest, ReadsArraysOfSections) {
  ASSERT_TRUE(
      parse("count: 1\n"
            "components: [{kind: \"a\"}, {kind: \"b\"}]\n"));
  EXPECT_EQ(parser_.numElements("components"), 2);
  EXPECT_EQ(parser_.numElements("components", "count"), 1);
  EXPECT_EQ(parser_.numElements("components", "none"), 2);
  EXPECT_EQ(parser_.numElements("missing"), 0);
  const char *kind = nullptr;
  ASSERT_TRUE(parser_.pushElement("components", 1));
  EXPECT_TRUE(parser_.GET_STRING(kind));
  EXPECT_STREQ(kind, "b");
  parser_.popContext();
  EXPECT_FALSE(parser_.pushElement("components", 2, 1));
}

TEST_F(ParamParserTest, WarnsOfUnusedValuesOnce) {
  ASSERT_TRUE(
      parse("used: 1\n"
            "typo: 2\n"
            "displayDt_s: 3\n"
            "off: {a: 1}\n"));
  int used;
  parser_.GET_INT(used);
  ASSERT_TRUE(parser_.pushContext("off"));
  parser_.markUsed();
  parser_.popContext();
  const std::string text = output([&] { parser_.warnUnused({"displayDt"}); });
  EXPECT_NE(text.find("typo"), std::string::npos);
  EXPECT_EQ(text.find("used:"), std::string::npos);
  EXPECT_EQ(text.find("displayDt"), std::string::npos);
  EXPECT_EQ(text.find("off"), std::string::npos);
  EXPECT_EQ(output([&] { parser_.warnUnused(); }), "");
  EXPECT_TRUE(parser_.ok());
}

TEST_F(ParamParserTest, CanBeUsedAfterAnError) {
  output([&] { EXPECT_FALSE(parse("a: [1, 2\n")); });
  int a = 5;
  EXPECT_FALSE(parser_.QGET_INT(a));
  EXPECT_FALSE(parser_.parseFile("no such file"));
  EXPECT_TRUE(parser_.root().members().empty());
  ASSERT_TRUE(parse("a: 2\n"));
  EXPECT_TRUE(parser_.GET_INT(a));
  EXPECT_EQ(a, 2);
  EXPECT_TRUE(parser_.ok());
}

TEST_F(ParamParserTest, IncludesOtherFiles) {
  const std::string other = path("_other.hjson");
  std::ofstream(other) << "a: 1\nb: 1\n";
  ASSERT_TRUE(parse("include: [\"" + other + "\"]\nb: 2\n"));
  int a = 0, b = 0;
  EXPECT_TRUE(parser_.GET_INT(a));
  EXPECT_TRUE(parser_.GET_INT(b));
  EXPECT_EQ(a, 1);
  EXPECT_EQ(b, 2);
  remove(other.c_str());
}

}  // namespace
