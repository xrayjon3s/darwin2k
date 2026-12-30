#include "d2k_fixture.h"

#include <metrics.h>

namespace {

double Value(stateDependentMetric *m, stateDependentMetric::statMode mode) {
  m->mode = mode;
  return m->getVal();
}

TEST(MetricTest, ComputesStatistics) {
  powerMetric m;
  m.reset();
  for (int i = 0; i <= 300; i++) m.addVal(i * 0.01, i * 0.01);
  EXPECT_NEAR(Value(&m, stateDependentMetric::MIN), 0, 1e-12);
  EXPECT_NEAR(Value(&m, stateDependentMetric::MAX), 3, 1e-12);
  EXPECT_NEAR(Value(&m, stateDependentMetric::AVG), 1.5, 1e-9);
  EXPECT_NEAR(Value(&m, stateDependentMetric::INTEGRAL), 4.5, 1e-9);
  EXPECT_NEAR(Value(&m, stateDependentMetric::RMS), sqrt(3.), 1e-4);
}

TEST(MetricTest, PausedTimeDoesNotCount) {
  powerMetric m;
  m.reset();
  m.addVal(2, 0);
  m.addVal(2, 1);
  m.pause();
  EXPECT_FALSE(m.isActive());
  m.resume(5);
  EXPECT_TRUE(m.isActive());
  m.addVal(2, 5);
  m.addVal(2, 6);
  EXPECT_NEAR(Value(&m, stateDependentMetric::INTEGRAL), 4, 1e-12);
  EXPECT_NEAR(Value(&m, stateDependentMetric::MAX), 2, 1e-12);
}

TEST(MetricTest, WithoutValuesIsWorst) {
  powerMetric m;
  m.reset();
  EXPECT_EQ(Value(&m, stateDependentMetric::MAX), m.highLimit);
  stabilityMetric s;
  s.reset();
  EXPECT_EQ(Value(&s, stateDependentMetric::MIN), s.lowLimit);
}

TEST(MetricTest, StandardValueIsZeroForBest) {
  massMetric mass;
  mass.lowLimit = 10;
  mass.highLimit = 20;
  mass.scale = 2;
  mass.mass = 12;
  EXPECT_EQ(mass.getStdVal(), 4);
  mass.mass = 5;
  EXPECT_EQ(mass.getStdVal(), 0);
  mass.mass = 100;
  EXPECT_EQ(mass.getStdVal(), 20);
  mass.mass = NAN;
  EXPECT_EQ(mass.getStdVal(), 20);

  taskCompletionMetric task;
  task.completed = 0.75;
  EXPECT_EQ(task.getStdVal(), 0.25);
}

}  // namespace
