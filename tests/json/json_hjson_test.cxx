#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <jsonParser.h>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

// The syntax is described at https://hjson.github.io/syntax.html.

namespace {

using json::Array;
using json::Error;
using json::Object;
using json::ParseOptions;
using json::Value;
using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::IsEmpty;

// "line:column: message"
std::string located(const Error &e) {
  return std::to_string(e.line) + ":" + std::to_string(e.column) + ": " +
         e.message;
}

Value parseOk(std::string_view text, const ParseOptions &options = {}) {
  Error error;
  const auto v = json::parse(text, options, &error);
  EXPECT_TRUE(v.has_value()) << text << "\n" << error.toString();
  return v.value_or(Value());
}

std::string parseError(std::string_view text,
                       const ParseOptions &options = {}) {
  Error error;
  EXPECT_FALSE(json::parse(text, options, &error).has_value()) << text;
  EXPECT_GE(error.line, 1) << text;
  EXPECT_GE(error.column, 1) << text;
  EXPECT_FALSE(error.message.empty()) << text;
  return located(error);
}

std::vector<std::string> warningsFor(std::string_view text) {
  Error error;
  std::vector<Error> warnings;
  EXPECT_TRUE(json::parse(text, {}, &error, &warnings)) << error.toString();
  std::vector<std::string> result;
  for (const Error &e : warnings) result.push_back(located(e));
  return result;
}

// Value of k in "k: <text>"
Value member(const std::string &text) {
  const Value v = parseOk("k: " + text);
  const Value *k = v.find("k");
  EXPECT_NE(k, nullptr) << text;
  return k ? *k : Value();
}

TEST(HjsonParserTest, Comments) {
  EXPECT_EQ(parseOk("# a\n// b\n/* c\n * d */{ # e\nx: 1 // f\n/**/y /* g */ :"
                    " /* h */ 2 # i\n} # j"),
            Value(Object{{"x", 1}, {"y", 2}}));
  EXPECT_EQ(parseError("[1,\n /* 2]"), "2:2: comment is not closed");
  parseError("/*/ 1");
}

TEST(HjsonParserTest, NumbersAndLiteralsEndAtPunctuation) {
  EXPECT_EQ(member("3"), Value(3));
  EXPECT_EQ(member("-2.5e3  \t"), Value(-2500.0));
  EXPECT_EQ(member("7 # minutes"), Value(7));
  EXPECT_EQ(member("5#comment"), Value(5));
  EXPECT_EQ(member("5//comment"), Value(5));
  EXPECT_EQ(member("5 /* a */"), Value(5));
  EXPECT_EQ(member("true, x: 1"), Value(true));
  EXPECT_EQ(member("null"), Value());
  EXPECT_EQ(parseOk("[1,true ,null]"), Value(Array{1, true, nullptr}));
  EXPECT_EQ(parseOk("{a:1}"), Value(Object{{"a", 1}}));
}

TEST(HjsonParserTest, EverythingElseIsAString) {
  for (const char *text : {"5 times",
                           "5 times, 6 times",
                           "X # not a comment",
                           R"(\s#([0-9a-fA-F]{3}))",
                           "01",
                           "1.",
                           ".5",
                           "+1",
                           "-",
                           "1e",
                           "0x10",
                           "1.2.3",
                           "1/2",
                           "5 [6]",
                           "NaN",
                           "Infinity",
                           "-Infinity",
                           "True",
                           "truely",
                           "true blue",
                           "null.",
                           "a\\nb",
                           "it's",
                           "/usr/lib",
                           "*",
                           "~1.2",
                           "a\tb",
                           "\u00e9\u20ac"}) {
    EXPECT_EQ(member(text), Value(text));
  }
  EXPECT_EQ(member("  text  \t"), Value("text"));
  EXPECT_EQ(member("text \r\n"), Value("text"));
}

TEST(HjsonParserTest, NumberLimitsAreErrorsAndNotStrings) {
  EXPECT_THAT(parseError("k: 9223372036854775808"),
              HasSubstr("1:4: integer does not fit in 64 bits"));
  EXPECT_THAT(parseError("k: 1e400"), HasSubstr("too large"));
  EXPECT_EQ(member("9223372036854775807"), Value(INT64_MAX));
}

TEST(HjsonParserTest, Separators) {
  const Value two(Array{1, 2});
  for (const char *text :
       {"[1,2]", "[1\n2]", "[1,\n2]", "[1\n,2]", "[1\r\n2\r\n]", "[1\r2]",
        "[1 # x\n2]", "[1,2,]", "[\n\n1\n\n2\n,\n]"}) {
    EXPECT_EQ(parseOk(text), two) << text;
  }
  for (const char *text : {"[,]", "[1,,2]", "[,1]", "[1,,]", "{,}",
                           "{a:1,,b:2}", "a:1,,b:2", ",a:1"}) {
    parseError(text);
  }
  EXPECT_EQ(parseError(R"(["a" "b"])"),
            "1:6: expected ',', a new line, or ']', found '\"'");
  EXPECT_EQ(parseError(R"(a: "x" b: 1)"),
            "1:8: expected ',' or a new line, found 'b'");
}

TEST(HjsonParserTest, Keys) {
  EXPECT_EQ(parseOk("{a: 1, sel-motor: 2, .x: 3, 5: 4, 'b c': 5, \"d:\": 6,"
                    " e : 7, f\n: 8, g#h: 9, true: 10, \u00e9: 11, '': 12}"),
            Value(Object{{"a", 1},
                         {"sel-motor", 2},
                         {".x", 3},
                         {"5", 4},
                         {"b c", 5},
                         {"d:", 6},
                         {"e", 7},
                         {"f", 8},
                         {"g#h", 9},
                         {"true", 10},
                         {"\u00e9", 11},
                         {"", 12}}));
  EXPECT_EQ(parseError("{max vel: 0}"),
            "1:6: expected ':' after the key \"max\", found 'v' (keys with "
            "spaces need quotes)");
  EXPECT_EQ(
      parseError("{\n  key\n  other: 1\n}"),
      "2:6: expected ':' after the key \"key\", found the end of the line");
  EXPECT_EQ(parseError("{key,name: 0}"),
            "1:5: expected ':' after the key \"key\", found ','");
  EXPECT_EQ(parseError("{: 0}"), "1:2: expected a key, found ':'");
  EXPECT_EQ(parseError("{'''a''': 0}"),
            "1:2: a key cannot be a multi-line string");
  parseError("{ {a: 0} }");
  parseError("{a");
  parseError("{a:");
  parseError("{a:}");
}

TEST(HjsonParserTest, RootBracesAreOptional) {
  const Value expected(Object{{"a", 1}, {"b", Object{{"c", "x"}}}});
  EXPECT_EQ(parseOk("a: 1\nb: {\n  c: x\n}\n"), expected);
  EXPECT_EQ(parseOk("# rover\n\n\"a\": 1, 'b': {c: 'x'},"), expected);
  EXPECT_EQ(parseOk("{a: 1\nb: {c: \"x\"}}"), expected);
  const Value v = parseOk("# x\n  a: 1");
  EXPECT_EQ(v.line(), 2);
  EXPECT_EQ(v.column(), 3);

  EXPECT_EQ(parseError("a: 1\n}"), "2:1: '}' without an opening bracket");
  EXPECT_EQ(parseError("a: [1]\n]"), "2:1: ']' without an opening bracket");
  EXPECT_THAT(parseError("a: 1\na: 2"), HasSubstr("2:1: duplicate key"));
  EXPECT_EQ(parseError("max vel: 3\nkp: 1"),
            "1:1: expected \"key: value\", found \"max vel: 3\" (keys with "
            "spaces need quotes)");
  parseError("");
  parseError("# only a comment");
  parseError("{a: 1} b: 2");

  ParseOptions options;
  options.maxDepth = 1;
  parseOk("a: 1", options);
  parseError("a: {}", options);
  options.maxDepth = 0;
  parseError("a: 1", options);
}

TEST(HjsonParserTest, RootValues) {
  EXPECT_EQ(parseOk("some text\n# end"), Value("some text"));
  EXPECT_EQ(parseOk("5"), Value(5));
  EXPECT_EQ(parseOk("'a'"), Value("a"));
  EXPECT_EQ(parseOk("'''a'''"), Value("a"));
  EXPECT_EQ(parseOk("[\na\n]"), Value(Array{"a"}));
}

TEST(HjsonParserTest, QuotedStrings) {
  EXPECT_EQ(member(R"('say "hi"')"), Value("say \"hi\""));
  EXPECT_EQ(member(R"('it\'s \u20ac\n')"), Value("it's \u20ac\n"));
  EXPECT_EQ(member(R"("it\'s")"), Value("it's"));
  EXPECT_EQ(member(R"("a, b" # comment)"), Value("a, b"));
  EXPECT_EQ(member("''"), Value(""));
  EXPECT_EQ(parseError("k: 'tis\n"),
            "1:4: string is not closed on the same line");
  parseError(R"(k: 'a")");
  parseError(R"(k: "a" b)");
  parseError(R"(k: '\x')");
}

TEST(HjsonParserTest, MultilineStrings) {
  EXPECT_EQ(
      parseOk("haiku:\n"
              "  '''\n"
              "  My half empty glass,\n"
              "    I will fill\n"
              "\n"
              " now\n"
              "  '''\n"
              "x: 1"),
      Value(Object{{"haiku", "My half empty glass,\n  I will fill\n\nnow"},
                   {"x", 1}}));
  // The column of the quotes counts, not the indentation of the line.
  EXPECT_EQ(member("'''first\n   second\n    third'''"),
            Value("first\nsecond\n third"));
  EXPECT_EQ(member("'''\r\n   a\r\n   b\r\n   '''"), Value("a\nb"));
  EXPECT_EQ(member("'''\n   a\n\n   '''"), Value("a\n"));
  EXPECT_EQ(member("''''''"), Value(""));
  EXPECT_EQ(member(R"('''a\n"b" 'c' # d''' # e)"), Value(R"(a\n"b" 'c' # d)"));
  EXPECT_EQ(parseOk("['''a''', 1]"), Value(Array{"a", 1}));
  EXPECT_EQ(parseError("k: '''\na''\n"),
            "1:4: multi-line string is not closed with '''");
  parseError("k: '''a''' b");
  parseError(std::string("k: '''a\x01'''"));
}

TEST(HjsonParserTest, ControlCharactersNeedQuotes) {
  EXPECT_EQ(parseError("k: a\x01"),
            "1:5: control character U+0001 has to be escaped in a quoted "
            "string");
  parseError("k\x01: 1");
  parseError(std::string_view("k: a\0b", 6));
}

TEST(HjsonParserTest, CommonRulesStillApply) {
  EXPECT_THAT(parseError("k: \xE9"), HasSubstr("1:4: invalid UTF-8"));
  EXPECT_THAT(parseError("a: 1\nb: 2\na: 3"),
              HasSubstr("3:1: duplicate key \"a\" (first value is on line 1)"));
  EXPECT_THAT(parseError(std::string(101, '[')),
              HasSubstr("nested more than 100 levels"));
  EXPECT_THAT(parseError("a: " + std::string(100, '[')),
              HasSubstr("nested more than 100 levels"));
}

TEST(HjsonParserTest, SwallowedBracketIsExplained) {
  EXPECT_EQ(parseError("x: [a, b]\ny: 1\n"),
            "3:1: unexpected end of input: '[' on line 1 is not closed (the "
            "unquoted string \"a, b]\" on line 1 includes a ']'; use quotes to "
            "show where it ends)");
  EXPECT_EQ(parseError("{\n  o: {name: foo}\n  l: [1]\n}"),
            "4:2: unexpected end of input: '{' on line 1 is not closed (the "
            "unquoted string \"foo}\" on line 2 includes a '}'; use quotes to "
            "show where it ends)");
  EXPECT_THAT(parseError("{\n  x: [a]\n}"),
              HasSubstr("3:1: expected a value or ']', found '}' (the unquoted "
                        "string \"a]\" on line 2"));
  EXPECT_EQ(parseError("[1,\n 2"),
            "2:3: unexpected end of input: '[' on line 1 is not closed");
}

TEST(HjsonParserTest, SuspiciousStringsGiveWarnings) {
  EXPECT_THAT(
      warningsFor("a: foo # comment\nb: foo,\nc: foo // x\nd: x, e: 1"),
      ElementsAre("1:4: the unquoted string \"foo # comment\" includes what "
                  "looks like a comment; use quotes to show where it ends",
                  "2:4: the unquoted string \"foo,\" includes a comma at the "
                  "end; use quotes to show where it ends",
                  "3:4: the unquoted string \"foo // x\" includes what looks "
                  "like a comment; use quotes to show where it ends",
                  "4:4: the unquoted string \"x, e: 1\" includes what looks "
                  "like another member; use quotes to show where it ends"));
  EXPECT_THAT(
      warningsFor("l: [\n  a]\n]"),
      ElementsAre(HasSubstr("2:3: the unquoted string \"a]\" includes a "
                            "closing bracket")));
  EXPECT_THAT(warningsFor("name:\nkp: 3"),
              ElementsAre("2:1: the key \"name\" on line 1 has no value on its "
                          "line, so this line became its value"));
  EXPECT_THAT(
      warningsFor("a: http://x.org, https://y.org\nb: C#, x\n"
                  "c: f(x) [m] {n}\nd: \"x # y,\"\ne:\n  text\nf: a: b"),
      IsEmpty());
}

TEST(HjsonParserTest, SourceIsKept) {
  ParseOptions options;
  options.source = "rover.hjson";
  const Value v = parseOk("a: [1]", options);
  EXPECT_EQ(v.source(), "rover.hjson");
  EXPECT_EQ(v.find("a")->asArray()[0].source(), "rover.hjson");
  EXPECT_EQ(Value(1).source(), "");
  Error error;
  std::vector<Error> warnings;
  EXPECT_FALSE(json::parse("a: b,\nc", options, &error, &warnings));
  EXPECT_EQ(error.source, "rover.hjson");
  ASSERT_EQ(warnings.size(), 1u);
  EXPECT_EQ(warnings[0].source, "rover.hjson");
}

}  // namespace
