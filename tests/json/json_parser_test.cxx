#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>

#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>
#include <string_view>

namespace {

using json::Array;
using json::Error;
using json::Object;
using json::ParseOptions;
using json::Value;
using ::testing::HasSubstr;

Value parseOk(std::string_view text, const ParseOptions &options = {}) {
  Error error;
  const std::optional<Value> v = json::parse(text, options, &error);
  EXPECT_TRUE(v.has_value()) << text << "\n" << error.toString();
  return v.value_or(Value());
}

Error parseError(std::string_view text, const ParseOptions &options = {}) {
  Error error;
  EXPECT_FALSE(json::parse(text, options, &error).has_value()) << text;
  EXPECT_GE(error.line, 1) << text;
  EXPECT_GE(error.column, 1) << text;
  EXPECT_FALSE(error.message.empty()) << text;
  return error;
}

// "line:column: message"
std::string located(const Error &e) {
  return std::to_string(e.line) + ":" + std::to_string(e.column) + ": " +
         e.message;
}

TEST(JsonParserTest, Literals) {
  EXPECT_EQ(parseOk("null"), Value());
  EXPECT_EQ(parseOk("true"), Value(true));
  EXPECT_EQ(parseOk(" \t\r\nfalse \n"), Value(false));
  EXPECT_THAT(parseError("nul").message, HasSubstr("'nul'"));
  parseError("True");
  parseError("nulll");
  parseError("truefalse");
}

TEST(JsonParserTest, IntegersAreExact) {
  EXPECT_EQ(parseOk("0"), Value(0));
  EXPECT_EQ(parseOk("-0"), Value(0));
  EXPECT_EQ(parseOk("-17"), Value(-17));
  EXPECT_EQ(parseOk("9007199254740993"), Value(int64_t{9007199254740993}));
  EXPECT_EQ(parseOk("9223372036854775807"), Value(INT64_MAX));
  EXPECT_EQ(parseOk("-9223372036854775808"), Value(INT64_MIN));
}

TEST(JsonParserTest, IntegerOverflowIsAnError) {
  EXPECT_THAT(parseError("9223372036854775808").message,
              HasSubstr("does not fit in 64 bits"));
  parseError("-9223372036854775809");
  parseError("[1, 100000000000000000000000000000]");
}

TEST(JsonParserTest, Doubles) {
  EXPECT_EQ(parseOk("1.0"), Value(1.0));
  EXPECT_EQ(parseOk("-2.5e3"), Value(-2500.0));
  EXPECT_EQ(parseOk("1E+2"), Value(100.0));
  EXPECT_EQ(parseOk("1e-05"), Value(1e-5));
  EXPECT_EQ(parseOk("0.1"), Value(0.1));
  EXPECT_EQ(parseOk("1.7976931348623157e308"),
            Value(std::numeric_limits<double>::max()));
  EXPECT_EQ(parseOk("5e-324"),
            Value(std::numeric_limits<double>::denorm_min()));
  EXPECT_TRUE(std::signbit(parseOk("-0.0").asDouble()));
  // More digits than a double holds: rounded to the nearest one.
  EXPECT_EQ(
      parseOk("0.1000000000000000055511151231257827021181583404541015625"),
      Value(0.1));
}

TEST(JsonParserTest, DoubleOverflowIsAnErrorAndUnderflowRounds) {
  EXPECT_THAT(parseError("1e400").message, HasSubstr("too large"));
  parseError("-1e400");
  EXPECT_EQ(parseOk("1e-400"), Value(0.0));
}

TEST(JsonParserTest, MalformedNumbers) {
  for (const char *text :
       {"01",  "-01", "00",       "1.",        ".5",    "-.5", "+1",  "-",
        "1e",  "1e+", "1.e3",     "0x10",      "1.2.3", "1a",  "--1", "1e5.5",
        "NaN", "nan", "Infinity", "-Infinity", "1_000", "1,5"}) {
    parseError(text);
  }
}

TEST(JsonParserTest, NumbersDoNotDependOnTheLocale) {
  const std::string old = setlocale(LC_ALL, nullptr);
  const char *comma = nullptr;
  for (const char *name :
       {"de_DE.UTF-8", "fr_FR.UTF-8", "en_DK.UTF-8", "nl_NL.UTF-8"}) {
    if (setlocale(LC_ALL, name)) {
      comma = name;
      break;
    }
  }
  if (!comma) GTEST_SKIP() << "no locale with a decimal comma is installed";
  const std::string separator = localeconv()->decimal_point;
  const Value v = parseOk("1.5");
  setlocale(LC_ALL, old.c_str());
  EXPECT_EQ(separator, ",");
  EXPECT_EQ(v, Value(1.5));
}

TEST(JsonParserTest, StringEscapes) {
  EXPECT_EQ(parseOk(R"("")"), Value(""));
  EXPECT_EQ(parseOk(R"("\"\\\/\b\f\n\r\t")"), Value("\"\\/\b\f\n\r\t"));
  EXPECT_EQ(parseOk(R"("a\u0041\u00e9\u20AC")"), Value("aA\u00e9\u20ac"));
  EXPECT_EQ(parseOk(R"("\ud83e\udd16")"), Value("\U0001F916"));
  EXPECT_EQ(parseOk(R"("\uDBFF\uDFFF")"), Value("\U0010FFFF"));
  EXPECT_EQ(parseOk(R"("a\u0000b")"), Value(std::string("a\0b", 3)));
}

TEST(JsonParserTest, BadEscapes) {
  for (const char *text : {R"("\x41")", R"("\'")", R"("\u12")", R"("\u12G4")",
                           R"("\u+123")", R"("\)", R"("\u)", R"("\U0041")"}) {
    parseError(text);
  }
}

TEST(JsonParserTest, SurrogatesHaveToBePaired) {
  for (const char *text :
       {R"("\ud800")", R"("\ud800x")", R"("\ud800\n")", R"("\ud800\u0041")",
        R"("\ud800\ud800")", R"("\udc00")", R"("\udc00\ud800")",
        R"("\ud800\u12")"}) {
    parseError(text);
  }
}

TEST(JsonParserTest, ControlCharactersInStringsHaveToBeEscaped) {
  EXPECT_THAT(parseError("\"a\tb\"").message, HasSubstr("U+0009"));
  parseError(std::string_view("\"a\0b\"", 5));
  EXPECT_EQ(located(parseError("{\"a\": \"text\n}")),
            "1:7: string is not closed on the same line");
  EXPECT_EQ(parseOk("\"\x7f\""), Value("\x7f"));
}

TEST(JsonParserTest, Utf8IsValidated) {
  EXPECT_EQ(parseOk("\"\xC3\xA9 \xE2\x82\xAC \xF0\x9F\xA4\x96\""),
            Value("\xC3\xA9 \xE2\x82\xAC \xF0\x9F\xA4\x96"));
  for (const char *bytes : {
           "\x80",              // continuation without lead
           "\xE9",              // Latin-1
           "\xC3",              // truncated
           "\xE2\x82",          // truncated
           "\xF0\x9F\xA4",      // truncated
           "\xC0\xAF",          // overlong
           "\xC1\xBF",          // overlong
           "\xE0\x9F\xBF",      // overlong
           "\xF0\x8F\xBF\xBF",  // overlong
           "\xED\xA0\x80",      // surrogate
           "\xF4\x90\x80\x80",  // above U+10FFFF
           "\xF5\x80\x80\x80",
           "\xFF",
       }) {
    const Error e = parseError("\"ab" + std::string(bytes) + "\"");
    EXPECT_THAT(located(e), HasSubstr("1:4: invalid UTF-8"));
  }
}

TEST(JsonParserTest, ByteOrderMarkIsSkipped) {
  EXPECT_EQ(parseOk("\xEF\xBB\xBF[1]"), Value(Array{1}));
  EXPECT_EQ(parseError("\xEF\xBB\xBF?").column, 1);
  parseError("[\xEF\xBB\xBF]");
}

TEST(JsonParserTest, Arrays) {
  EXPECT_EQ(parseOk("[]"), Value(Array()));
  EXPECT_EQ(parseOk("[ 1 , \"a\",[ ] ]"), Value(Array{1, "a", Array()}));
  for (const char *text : {"[", "]", "[1", "[1,", "[1,]", "[,]", "[,1]",
                           "[1,,2]", "[1 2]", "[1}", "[1]]", "[1;2]"}) {
    parseError(text);
  }
}

TEST(JsonParserTest, Objects) {
  EXPECT_EQ(parseOk("{}"), Value(Object()));
  EXPECT_EQ(parseOk(R"({"b": 1, "a": {"": null}})"),
            Value(Object{{"b", 1}, {"a", Object{{"", nullptr}}}}));
  for (const char *text :
       {"{", "}", "{\"a\"}", "{\"a\":}", "{\"a\":1", "{\"a\":1,}", "{,}",
        "{a:1}", "{'a':1}", "{1:1}", "{\"a\" 1}", "{\"a\"=1}", "{\"a\":1]",
        "{\"a\":1 \"b\":2}", "{\"a\":1;}"}) {
    parseError(text);
  }
}

TEST(JsonParserTest, WholeInputHasToBeOneValue) {
  parseError("");
  parseError("  \n");
  parseError("1 2");
  parseError("{} x");
  parseError("[1],");
  parseError(std::string_view("1\0", 2));
}

TEST(JsonParserTest, DuplicateKeys) {
  const char *text = "{\"kp\": 1,\n \"kv\": 2,\n \"kp\": 3}";
  EXPECT_EQ(located(parseError(text)),
            "3:2: duplicate key \"kp\" (first value is on line 1)");
  // The same key, written differently.
  parseError(R"({"a": 1, "\u0061": 2})");
  // The same key in different objects is fine.
  parseOk(R"({"a": {"a": 1}, "b": {"a": 1}})");

  ParseOptions options;
  options.duplicateKeys = json::DuplicateKeys::kKeepLast;
  EXPECT_EQ(parseOk(text, options), Value(Object{{"kp", 3}, {"kv", 2}}));
}

TEST(JsonParserTest, NestingIsLimited) {
  const auto nested = [](int depth) {
    return std::string(depth, '[') + std::string(depth, ']');
  };
  parseOk(nested(100));
  EXPECT_EQ(located(parseError(nested(101))),
            "1:101: nested more than 100 levels deep");

  ParseOptions options;
  options.maxDepth = 2;
  parseOk(R"([{"a": 1}])", options);
  parseError(R"([{"a": {}}])", options);
  options.maxDepth = 0;
  parseOk("1", options);
  parseError("[]", options);

  options.maxDepth = 1000000;
  parseOk(nested(1000), options);
  parseError(nested(1001), options);
  parseError(std::string(1000000, '['), options);
}

TEST(JsonParserTest, CommentsNeedAnOption) {
  const char *text =
      "// first\n{ /* a \n * b */ \"x\": /**/ 1 // \"y\": 2\n} // end";
  EXPECT_EQ(located(parseError(text)), "1:1: comments are not allowed here");
  EXPECT_EQ(parseOk(text, ParseOptions::relaxed()), Value(Object{{"x", 1}}));

  ParseOptions onlyComments;
  onlyComments.allowComments = true;
  parseOk("[1 /**/]", onlyComments);
  parseError("[1,]", onlyComments);
}

TEST(JsonParserTest, MalformedComments) {
  const ParseOptions relaxed = ParseOptions::relaxed();
  EXPECT_EQ(located(parseError("[1,\n /* 2]", relaxed)),
            "2:2: comment is not closed");
  parseError("/*/ 1", relaxed);
  parseError("/ 1", relaxed);
  parseError("1 /", relaxed);
  parseError("# comment\n1", relaxed);
  parseError("// only a comment", relaxed);
  // Not comments:
  EXPECT_EQ(parseOk(R"("http://x /* y */")"), Value("http://x /* y */"));
}

TEST(JsonParserTest, TrailingCommasNeedAnOption) {
  EXPECT_EQ(located(parseError("[1,\n 2,\n]")),
            "2:3: comma before ']' is not allowed here");
  const ParseOptions relaxed = ParseOptions::relaxed();
  EXPECT_EQ(parseOk("[1, 2, /* 3 */ ]", relaxed), Value(Array{1, 2}));
  EXPECT_EQ(parseOk("{\"a\": 1,}", relaxed), Value(Object{{"a", 1}}));
  for (const char *text : {"[,]", "{,}", "[1,,]", "{\"a\":1,,}", "1,"}) {
    parseError(text, relaxed);
  }
}

TEST(JsonParserTest, ErrorPositions) {
  EXPECT_EQ(located(parseError("{\n  \"a\": 1\n  \"b\": 2\n}")),
            "3:3: expected ',' or '}', found '\"'");
  EXPECT_EQ(located(parseError("[1,\n 2")),
            "2:3: unexpected end of input: '[' on line 1 is not closed");
  EXPECT_EQ(located(parseError("{\n\"a\": ?}")),
            "2:6: expected a value, found '?'");
  EXPECT_EQ(located(parseError("{\"a\": abc}")),
            "1:7: unexpected word 'abc' (strings need double quotes)");
  EXPECT_EQ(located(parseError("")),
            "1:1: expected a value, found end of input");
  // Lines can end in \n, \r\n, or \r; columns count characters, not bytes.
  EXPECT_EQ(located(parseError("[\r\n\r\n x]")),
            "3:2: unexpected word 'x' (strings need double quotes)");
  EXPECT_EQ(parseError("[\r\rx]").line, 3);
  EXPECT_EQ(located(parseError("[\"\u00e9\u20ac\U0001F916\" \u00e9]")),
            "1:8: expected ',' or ']', found '\u00e9'");
}

TEST(JsonParserTest, ValuesKnowTheirPosition) {
  const Value v = parseOk("{\n  \"a\": [10,\n    20]\n}");
  EXPECT_EQ(v.line(), 1);
  EXPECT_EQ(v.column(), 1);
  const Value &a = *v.find("a");
  EXPECT_EQ(a.line(), 2);
  EXPECT_EQ(a.column(), 8);
  EXPECT_EQ(a.asArray()[1].line(), 3);
  EXPECT_EQ(a.asArray()[1].column(), 5);
}

TEST(JsonParserTest, ErrorPointerMayBeNull) {
  EXPECT_FALSE(json::parse("[", {}, nullptr));
  EXPECT_FALSE(json::parseFile("/does/not/exist", {}, nullptr));
}

TEST(JsonParserTest, ParseFile) {
  Error error;
  EXPECT_FALSE(json::parseFile("/does/not/exist.json", {}, &error));
  EXPECT_THAT(error.toString(),
              HasSubstr("/does/not/exist.json: cannot read file: "));
  EXPECT_FALSE(json::parseFile(testing::TempDir(), {}, &error));
  EXPECT_THAT(error.message, HasSubstr("cannot read file"));

  const std::string filename = testing::TempDir() + "d2k_json_parser_test.json";
  FILE *file = fopen(filename.c_str(), "wb");
  ASSERT_NE(file, nullptr);
  fputs("{\"a\":\n  tru}", file);
  fclose(file);
  EXPECT_FALSE(json::parseFile(filename, {}, &error));
  EXPECT_EQ(
      error.toString(),
      filename + ":2:3: unexpected word 'tru' (strings need double quotes)");
  remove(filename.c_str());
}

}  // namespace
