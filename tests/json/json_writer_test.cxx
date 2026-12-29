#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>
#include <jsonWriter.h>

#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>

namespace {

using json::Array;
using json::Error;
using json::Object;
using json::Value;
using json::WriteOptions;
using ::testing::HasSubstr;

std::string writeOk(const Value &v, const WriteOptions &options = {}) {
  Error error;
  const auto text = json::write(v, options, &error);
  EXPECT_TRUE(text.has_value()) << error.toString();
  return text.value_or("");
}

std::string writeError(const Value &v, const WriteOptions &options = {}) {
  Error error;
  EXPECT_FALSE(json::write(v, options, &error).has_value());
  return error.toString();
}

TEST(JsonWriterTest, Compact) {
  const Value v(Object{{"b", Array{1, -2.5, true, nullptr}},
                       {"a", Object{{"x", "y"}}},
                       {"none", Array()},
                       {"empty", Object()}});
  EXPECT_EQ(writeOk(v),
            R"({"b":[1,-2.5,true,null],"a":{"x":"y"},"none":[],"empty":{}})");
}

TEST(JsonWriterTest, PrettyKeepsShortInnermostContainersOnOneLine) {
  const Value v(Object{{"position", Array{2, 6, 1.4}},
                       {"parts", Array{Object{{"id", 1}, {"name", "a"}},
                                       Object{{"id", 2}, {"name", "b"}}}},
                       {"empty", Array()}});
  EXPECT_EQ(writeOk(v, WriteOptions::pretty()), R"({
  "position": [2, 6, 1.4],
  "parts": [
    {"id": 1, "name": "a"},
    {"id": 2, "name": "b"}
  ],
  "empty": []
})");
}

TEST(JsonWriterTest, LineWidth) {
  const Value v(Object{{"a", Array{100, 200}}});
  WriteOptions options = WriteOptions::pretty();
  //   "a": [100, 200],   is 17 columns wide
  options.lineWidth = 18;
  EXPECT_EQ(writeOk(v, options), "{\n  \"a\": [100, 200]\n}");
  options.lineWidth = 17;
  EXPECT_EQ(writeOk(v, options), "{\n  \"a\": [\n    100,\n    200\n  ]\n}");
  options.lineWidth = 0;
  EXPECT_EQ(writeOk(v, options), "{\n  \"a\": [\n    100,\n    200\n  ]\n}");
}

TEST(JsonWriterTest, DoublesStayDoublesAndAreShort) {
  EXPECT_EQ(writeOk(0.1), "0.1");
  EXPECT_EQ(writeOk(10.0), "10.0");
  EXPECT_EQ(writeOk(-0.0), "-0.0");
  EXPECT_EQ(writeOk(1e22), "1e+22");
  EXPECT_EQ(writeOk(1.0 / 3), "0.3333333333333333");
}

TEST(JsonWriterTest, ExtremeNumbersRoundTrip) {
  using Limits = std::numeric_limits<double>;
  for (const Value &v :
       {Value(Limits::max()), Value(Limits::lowest()), Value(Limits::min()),
        Value(Limits::denorm_min()), Value(Limits::epsilon()),
        Value(std::nextafter(1.0, 2.0)), Value(9007199254740993.0), Value(M_PI),
        Value(INT64_MAX), Value(INT64_MIN)}) {
    const auto parsed = json::parse(writeOk(v), {}, nullptr);
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(*parsed, v);
  }
}

TEST(JsonWriterTest, NumbersDoNotDependOnTheLocale) {
  const std::string old = setlocale(LC_ALL, nullptr);
  bool found = false;
  for (const char *name :
       {"de_DE.UTF-8", "fr_FR.UTF-8", "en_DK.UTF-8", "nl_NL.UTF-8"}) {
    found = found || setlocale(LC_ALL, name);
  }
  if (!found) GTEST_SKIP() << "no locale with a decimal comma is installed";
  const std::string text = writeOk(1234567.5);
  setlocale(LC_ALL, old.c_str());
  EXPECT_EQ(text, "1234567.5");
}

TEST(JsonWriterTest, StringsAreEscaped) {
  EXPECT_EQ(writeOk("\"\\/\b\f\n\r\t\x01\x1f"),
            R"("\"\\/\b\f\n\r\t\u0001\u001f")");
  EXPECT_EQ(writeOk(std::string("a\0b", 3)), R"("a\u0000b")");
  EXPECT_EQ(writeOk("\u00e9\U0001F916"), "\"\u00e9\U0001F916\"");
  EXPECT_EQ(writeOk(Object{{"a\"b", 1}}), R"({"a\"b":1})");
}

TEST(JsonWriterTest, ValuesWithoutJsonFormAreErrors) {
  EXPECT_EQ(writeError(Object{{"a", Array{1, NAN}}}),
            "a[1]: JSON cannot represent infinity or NaN");
  EXPECT_EQ(
      writeError(Array{Object{{"b c", INFINITY}}}, WriteOptions::pretty()),
      "[0][\"b c\"]: JSON cannot represent infinity or NaN");
  EXPECT_EQ(writeError("\xE9"), "string is not valid UTF-8");
  EXPECT_EQ(writeError(Object{{"\xE9", 1}}), "key is not valid UTF-8");
}

TEST(JsonWriterTest, NestingIsLimited) {
  Value v(1);
  for (int i = 0; i < 1000; i++) v = Value(Array{v});
  json::ParseOptions options;
  options.maxDepth = 1000;
  EXPECT_TRUE(json::parse(writeOk(v), options, nullptr).has_value());
  EXPECT_THAT(writeError(Array{v}), HasSubstr("nested too deeply"));
}

TEST(JsonWriterTest, WriteFile) {
  const std::string filename = testing::TempDir() + "d2k_json_writer_test.json";
  const Value v(Object{{"a", 1}});
  Error error;
  ASSERT_TRUE(json::writeFile(filename, v, WriteOptions::pretty(), &error))
      << error.toString();
  const auto parsed = json::parseFile(filename, {}, &error);
  ASSERT_TRUE(parsed.has_value()) << error.toString();
  EXPECT_EQ(*parsed, v);

  // A value that cannot be written leaves the old file alone.
  EXPECT_FALSE(json::writeFile(filename, NAN, {}, &error));
  EXPECT_TRUE(json::parseFile(filename, {}, nullptr).has_value());
  remove(filename.c_str());

  EXPECT_FALSE(json::writeFile("/does/not/exist.json", v, {}, &error));
  EXPECT_THAT(error.toString(), HasSubstr("cannot write file"));
}

}  // namespace
