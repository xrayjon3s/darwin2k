#include <gtest/gtest.h>
#include <stdio.h>

#include <string>

#define D2K_INTERNAL
#include <paramParser.h>

namespace {

class ParamParserExpressionTest : public testing::Test {
 protected:
  int parse(const std::string &text) {
    const std::string name =
        testing::TempDir() + "param_parser_test_" +
        testing::UnitTest::GetInstance()->current_test_info()->name() + ".p";
    FILE *f = fopen(name.c_str(), "w");
    if (!f) return 0;
    fputs(text.c_str(), f);
    fclose(f);
    const int result = parser_.parseFile(name.c_str());
    remove(name.c_str());
    return result;
  }

  double getDouble(const char *name) {
    double d = -999;
    EXPECT_TRUE(parser_.getDouble(name, d));
    return d;
  }

  int getInt(const char *name) {
    int i = -999;
    EXPECT_TRUE(parser_.getInt(name, i));
    return i;
  }

  paramParser parser_;
};

TEST_F(ParamParserExpressionTest, ConvertsIntegerOperandsForDoubles) {
  ASSERT_TRUE(
      parse("double TO_RAD = 0.5;\n"
            "int count = 3;\n"
            "double first = (90*TO_RAD);\n"
            "double second = (TO_RAD*90);\n"
            "double sum = (14+1.0);\n"
            "double variable = (count - 0.5);\n"
            "double both = (1/2);\n"
            "float single = (7/TO_RAD);\n"));

  EXPECT_DOUBLE_EQ(getDouble("first"), 45);
  EXPECT_DOUBLE_EQ(getDouble("second"), 45);
  EXPECT_DOUBLE_EQ(getDouble("sum"), 15);
  EXPECT_DOUBLE_EQ(getDouble("variable"), 2.5);
  EXPECT_DOUBLE_EQ(getDouble("both"), 0.5);
  EXPECT_DOUBLE_EQ(getDouble("single"), 14);
}

TEST_F(ParamParserExpressionTest, KeepsFloatingPointAndIntegerExpressions) {
  ASSERT_TRUE(
      parse("double d = (1.5*4.0);\n"
            "int product = (6*7);\n"
            "int quotient = (7/2);\n"));

  EXPECT_DOUBLE_EQ(getDouble("d"), 6);
  EXPECT_EQ(getInt("product"), 42);
  EXPECT_EQ(getInt("quotient"), 3);
}

TEST_F(ParamParserExpressionTest, RejectsFloatingPointOperandsForIntegers) {
  EXPECT_FALSE(parse("int i = (2*1.5);\n"));
}

TEST_F(ParamParserExpressionTest, CanBeUsedAfterAnError) {
  EXPECT_FALSE(parse("double a = 1.0;\ndouble b = (2.0*missing);\n"));
  double d = 5;
  EXPECT_FALSE(parser_.getDouble("a", d, 1));
  EXPECT_EQ(d, 5);

  ASSERT_TRUE(parse("double a = (2*3.0);\n"));
  EXPECT_DOUBLE_EQ(getDouble("a"), 6);
}

TEST_F(ParamParserExpressionTest, RejectsUnknownNames) {
  EXPECT_FALSE(parse("double d = (2.0*missing);\n"));
}

TEST_F(ParamParserExpressionTest, RejectsDivisionByZero) {
  EXPECT_FALSE(parse("double d = (1.0/0);\n"));
}

}  // namespace
