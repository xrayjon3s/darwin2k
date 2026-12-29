#include <gtest/gtest.h>
#include <jsonParser.h>
#include <jsonWriter.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <random>
#include <string>
#include <vector>

// Random input from fixed seeds. std::mt19937 gives the same numbers
// everywhere, unlike the standard distributions.

namespace {

using json::Array;
using json::Error;
using json::Object;
using json::ParseOptions;
using json::Value;
using json::WriteOptions;

class Random {
 public:
  explicit Random(unsigned seed) : generator_(seed) {}

  int below(int n) { return static_cast<int>(generator_() % n); }
  uint64_t bits64() {
    const uint64_t high = generator_();
    return high << 32 | generator_();
  }

  double finiteDouble() {
    while (true) {
      const uint64_t bits = bits64();
      double d;
      std::memcpy(&d, &bits, sizeof(d));
      if (std::isfinite(d)) return d;
    }
  }

  std::string string() {
    static const char *const kPieces[] = {
        "a",  "Z",  "0",    " ",    "\"",     "\\",     "/",
        "\n", "\t", "\x01", "\x7f", "\u00e9", "\u20ac", "\U0001F916"};
    std::string s;
    for (int n = below(8); n > 0; n--) {
      s += kPieces[below(sizeof(kPieces) / sizeof(kPieces[0]))];
    }
    if (below(20) == 0) s.push_back('\0');
    return s;
  }

  Value value(int depth) {
    switch (below(depth > 0 ? 9 : 6)) {
      case 0:
        return nullptr;
      case 1:
        return below(2) == 0;
      case 2:
        return static_cast<int64_t>(bits64());
      case 3:
        return below(200) - 100;
      case 4:
        return finiteDouble();
      case 5:
        return string();
      case 6:
      case 7: {
        Array array;
        for (int n = below(6); n > 0; n--) array.push_back(value(depth - 1));
        return array;
      }
      default: {
        Object object;
        for (int n = below(25); n > 0; n--) {
          object.set(string(), value(depth - 1));
        }
        return object;
      }
    }
  }

 private:
  std::mt19937 generator_;
};

/// Every JSON text is also Hjson with the same value.
void expectRoundTrip(const Value &v, const WriteOptions &options) {
  Error error;
  const auto text = json::write(v, options, &error);
  ASSERT_TRUE(text.has_value()) << error.toString();
  std::vector<Error> warnings;
  const auto hjson = json::parse(*text, {}, &error, &warnings);
  ASSERT_TRUE(hjson.has_value()) << error.toString() << "\n" << *text;
  ASSERT_EQ(*hjson, v) << *text;
  ASSERT_TRUE(warnings.empty()) << warnings[0].toString() << "\n" << *text;
  if (options.syntax == json::Syntax::kJson) {
    const auto strict = json::parse(*text, ParseOptions::json(), &error);
    ASSERT_TRUE(strict.has_value()) << error.toString() << "\n" << *text;
    ASSERT_EQ(*strict, v) << *text;
  }
}

TEST(JsonRandomTest, DoublesRoundTrip) {
  Random random(1);
  for (int i = 0; i < 20000; i++) {
    const double d = random.finiteDouble();
    const auto text = json::write(d, {}, nullptr);
    ASSERT_TRUE(text.has_value());
    const auto parsed = json::parse(*text, {}, nullptr);
    ASSERT_TRUE(parsed.has_value()) << *text;
    ASSERT_TRUE(parsed->isDouble()) << *text;
    const double result = parsed->asDouble();
    ASSERT_EQ(std::memcmp(&result, &d, sizeof(d)), 0) << *text;
  }
}

TEST(JsonRandomTest, HjsonStringsRoundTrip) {
  static const char *const kPieces[] = {
      "a",  "1",  "0", ".",  "-",  "e",  "true",   "null", " ",  "\t",
      "\n", "\r", "#", "//", "/*", "*/", "'",      "'''",  "\"", "\\",
      ",",  ":",  "[", "]",  "{",  "}",  "\u00e9", "\n  "};
  Random random(5);
  for (int i = 0; i < 20000; i++) {
    std::string s;
    for (int n = random.below(7); n > 0; n--) {
      s += kPieces[random.below(sizeof(kPieces) / sizeof(kPieces[0]))];
    }
    const std::string key = s.substr(0, random.below(4));
    if (!key.empty() && (key.back() & 0x80)) continue;  // half a character
    expectRoundTrip(Object{{key, s}, {"list", Array{s, Object{{"x", s}}}}},
                    WriteOptions::hjson());
    expectRoundTrip(s, WriteOptions::hjson());
    if (HasFatalFailure()) FAIL() << "string " << i << ": " << s;
  }
}

TEST(JsonRandomTest, ValuesRoundTrip) {
  Random random(2);
  WriteOptions narrow = WriteOptions::pretty();
  narrow.lineWidth = 20;
  WriteOptions narrowHjson = WriteOptions::hjson();
  narrowHjson.lineWidth = 0;
  narrowHjson.indent = 0;
  for (int i = 0; i < 500; i++) {
    const Value v = random.value(4);
    expectRoundTrip(v, {});
    expectRoundTrip(v, WriteOptions::pretty());
    expectRoundTrip(v, narrow);
    expectRoundTrip(v, WriteOptions::hjson());
    expectRoundTrip(v, narrowHjson);
    if (HasFatalFailure()) FAIL() << "value " << i;
  }
}

const char *const kSeeds[] = {
    R"({"a": [1, -2.5e-3, "x\u00e9\ud83e\udd16\n"], "b": {"c": null}, "d": true})",
    R"([[[]], {}, {"": ""}, 0, -0.0, 9223372036854775807, 1e308, false])",
    "// comment\n{\"a\": 1, /* b */ \"c\": [1, 2,], }",
    "# rover\nclass: rover v2 # x\nlist: [\n  a b\n  'c'\n  -1.5 // d\n]\n"
    "o: {k: 1, l: true}\nml:\n  '''\n  one\n    two\n  '''\n",
    "\"\xC3\xA9\xE2\x82\xAC\xF0\x9F\xA4\x96\"",
};

/// Checks what has to hold for any input at all.
void checkAnyInput(const std::string &text) {
  const auto strict = json::parse(text, ParseOptions::json(), nullptr);
  if (strict) {
    const auto hjson = json::parse(text, {}, nullptr);
    ASSERT_TRUE(hjson.has_value());
    ASSERT_EQ(*hjson, *strict);
  }
  for (const ParseOptions &options : {ParseOptions(), ParseOptions::json()}) {
    Error error;
    const std::optional<Value> v = json::parse(text, options, &error);
    if (v) {
      expectRoundTrip(*v, WriteOptions::pretty());
      expectRoundTrip(*v, WriteOptions::hjson());
    } else {
      ASSERT_GE(error.line, 1);
      ASSERT_GE(error.column, 1);
      ASSERT_FALSE(error.message.empty());
    }
  }
}

TEST(JsonRandomTest, TruncatedInput) {
  for (const std::string seed : kSeeds) {
    for (size_t n = 0; n <= seed.size(); n++) checkAnyInput(seed.substr(0, n));
  }
}

TEST(JsonRandomTest, MutatedInput) {
  static const char *const kTokens[] = {
      "{",        "}",  "[",     "]",         ",",
      ":",        "\"", "\\",    "\\u",       "\\ud800",
      "//",       "/*", "*/",    "-",         ".",
      "e",        "0",  "1e999", "null",      "\xEF\xBB\xBF",
      "\xED\xA0", "\n", "\r",    "[[[[[[[[[["};
  Random random(3);
  for (int i = 0; i < 20000; i++) {
    std::string text = kSeeds[random.below(sizeof(kSeeds) / sizeof(kSeeds[0]))];
    for (int n = 1 + random.below(5); n > 0; n--) {
      const size_t at = random.below(static_cast<int>(text.size()) + 1);
      switch (random.below(5)) {
        case 0:
          text.insert(at, 1, static_cast<char>(random.below(256)));
          break;
        case 1:
          if (at < text.size()) {
            text[at] = static_cast<char>(random.below(256));
          }
          break;
        case 2:
          text.erase(at, random.below(6));
          break;
        case 3:
          text.insert(at, text.substr(random.below(text.size() + 1), 12));
          break;
        default:
          text.insert(
              at, kTokens[random.below(sizeof(kTokens) / sizeof(kTokens[0]))]);
      }
    }
    checkAnyInput(text);
    if (HasFatalFailure()) FAIL() << "input " << i << ": " << text;
  }
}

TEST(JsonRandomTest, RandomBytes) {
  static const char kCharacters[] =
      "{}[]\"',#:\\/*0123456789.-+eEtruefalsn \n\x80\xC3";
  Random random(4);
  for (int i = 0; i < 20000; i++) {
    std::string text;
    for (int n = random.below(30); n > 0; n--) {
      text += kCharacters[random.below(sizeof(kCharacters) - 1)];
    }
    checkAnyInput(text);
    if (HasFatalFailure()) FAIL() << "input " << i << ": " << text;
  }
}

}  // namespace
