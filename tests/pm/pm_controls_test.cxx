#define D2K_INTERNAL
// Ahead of the system headers: unistd.h declares a function called link, which
// hides our class.
#include <pm.h>
#include <pmControls.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

using testing::HasSubstr;

namespace {

const pmRate &findRate(double pmParameters::*value) {
  for (const pmRate &rate : pmRates()) {
    if (rate.value == value) return rate;
  }
  throw std::logic_error("no such rate");
}

class PmRateTest : public testing::Test {
 protected:
  PmRateTest() {
    for (const pmRate &rate : pmRates()) params.*rate.value = 0.1;
  }

  pmParameters params = {};
  std::string message;
};

TEST_F(PmRateTest, SetsRateAndReportsIt) {
  const pmRate &rate = findRate(&pmParameters::deletionRate);
  EXPECT_TRUE(setPmRate(&params, rate, 0.25, &message));
  EXPECT_DOUBLE_EQ(params.deletionRate, 0.25);
  EXPECT_EQ(message, "Deletion rate set to 0.25.");
}

TEST_F(PmRateTest, AcceptsLimits) {
  const pmRate &rate = findRate(&pmParameters::insertionRate);
  EXPECT_TRUE(setPmRate(&params, rate, 0, &message));
  EXPECT_TRUE(setPmRate(&params, rate, 1, &message));
}

TEST_F(PmRateTest, RejectsValuesOutsideRange) {
  for (const pmRate &rate : pmRates()) {
    for (double value : {-0.01, 1.01, std::nan("")}) {
      EXPECT_FALSE(setPmRate(&params, rate, value, &message)) << rate.label;
      EXPECT_DOUBLE_EQ(params.*rate.value, 0.1) << rate.label;
      EXPECT_THAT(message, HasSubstr("between 0 and 1"));
    }
  }
}

TEST_F(PmRateTest, CrossoverRatesAddUpToAtMostOne) {
  const pmRate &rate = findRate(&pmParameters::xoverRate);
  EXPECT_FALSE(setPmRate(&params, rate, 0.81, &message));
  EXPECT_DOUBLE_EQ(params.xoverRate, 0.1);
  EXPECT_THAT(message, HasSubstr("add up"));

  EXPECT_TRUE(setPmRate(&params, rate, 0.8, &message));
  EXPECT_DOUBLE_EQ(params.xoverRate, 0.8);
}

TEST_F(PmRateTest, OtherRatesDoNotCountTowardsCrossover) {
  params.deletionRate = 1;
  const pmRate &rate = findRate(&pmParameters::cpXoverRate);
  EXPECT_TRUE(setPmRate(&params, rate, 0.8, &message));
}

TEST(NeighborId, StepsAndWrapsAround) {
  const std::vector<int> ids = {7, 3, 9};
  EXPECT_EQ(neighborId(ids, 7, 1), 3);
  EXPECT_EQ(neighborId(ids, 9, 1), 7);
  EXPECT_EQ(neighborId(ids, 3, -1), 7);
  EXPECT_EQ(neighborId(ids, 7, -1), 9);
}

TEST(NeighborId, HandlesUnknownIdAndEmptyPopulation) {
  EXPECT_EQ(neighborId({7, 3}, 100, 1), 7);
  EXPECT_EQ(neighborId({}, 5, 1), 5);
}

}  // namespace
