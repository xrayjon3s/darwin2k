#include <simControl.h>

#include <gtest/gtest.h>

namespace viewer {
namespace {

TEST(SimControlTest, RunsUntilPaused) {
  SimControl control;
  EXPECT_TRUE(control.proceed());
  control.setPaused(true);
  EXPECT_FALSE(control.proceed());
  control.setPaused(false);
  EXPECT_TRUE(control.proceed());
}

TEST(SimControlTest, StepProceedsOnce) {
  SimControl control;
  control.setPaused(true);
  control.step();
  EXPECT_TRUE(control.proceed());
  EXPECT_FALSE(control.proceed());
  EXPECT_TRUE(control.paused());
}

TEST(SimControlTest, StepPausesRunningSimulation) {
  SimControl control;
  control.step();
  EXPECT_TRUE(control.proceed());
  EXPECT_FALSE(control.proceed());
}

TEST(SimControlTest, PausingCancelsStep) {
  SimControl control;
  control.step();
  control.setPaused(true);
  EXPECT_FALSE(control.proceed());
}

TEST(SimControlTest, QuitEndsPause) {
  SimControl control;
  control.setPaused(true);
  EXPECT_FALSE(control.quitRequested());
  control.requestQuit();
  EXPECT_TRUE(control.quitRequested());
  EXPECT_TRUE(control.proceed());
}

TEST(RateLimiterTest, WaitsForInterval) {
  RateLimiter limiter(0.5);
  EXPECT_TRUE(limiter.ready(10));
  EXPECT_FALSE(limiter.ready(10.4));
  EXPECT_TRUE(limiter.ready(10.5));
  EXPECT_FALSE(limiter.ready(10.9));
}

TEST(PacerTest, FollowsTheClock) {
  Pacer pacer;
  EXPECT_DOUBLE_EQ(pacer.nextStep(1, 100), 100);
  EXPECT_DOUBLE_EQ(pacer.nextStep(1.5, 100.125), 100.5);
  EXPECT_DOUBLE_EQ(pacer.nextStep(2, 100.75), 101);
}

TEST(PacerTest, DoesNotCatchUp) {
  Pacer pacer;
  pacer.nextStep(0, 100);
  EXPECT_DOUBLE_EQ(pacer.nextStep(1, 105), 105);
  EXPECT_DOUBLE_EQ(pacer.nextStep(2, 105), 106);
}

TEST(PacerTest, StartsOverAfterResetOrEarlierTime) {
  Pacer pacer;
  pacer.nextStep(0, 100);
  pacer.reset();
  EXPECT_DOUBLE_EQ(pacer.nextStep(5, 101), 101);
  EXPECT_DOUBLE_EQ(pacer.nextStep(0, 102), 102);
}

}  // namespace
}  // namespace viewer
