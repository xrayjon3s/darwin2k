// Must come first: see d2k_fixture.h
#include "d2k_fixture.h"

#include <motionPlanner.h>

#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

namespace {

planarObstacle Box(double x1, double y1, double x2, double y2) {
  planarObstacle obs;
  obs.height = 1;
  obs.pts = {triple(x1, y1, 0), triple(x2, y1, 0), triple(x2, y2, 0),
             triple(x1, y2, 0)};
  return obs;
}

class PlannerTest : public D2kTest {
 protected:
  void SetUp() override {
    planner.center = triple(10, 10, 0);
    planner.size = 20;
    planner.res = 0.35;
    planner.angleRes = 12 * M_PI / 180;
    planner.pwt = 4;
  }

  void Read(const std::string &name) {
    cfg = ReadConfiguration(std::string(D2K_PLANNER_DATA_DIR "/") + name +
                            ".cfg.hjson");
    ASSERT_NE(cfg, nullptr);
    ASSERT_TRUE(cfg->init(&ds));
    std::vector<configuration *> cfgs(1, cfg.get());
    ASSERT_TRUE(planner.init(&cfgs));
  }

  // Follows the commands, and checks that they lead to the goal.
  void Follow(const double *start, const double *goal,
              const std::vector<int> &cmds) {
    double state[6] = {start[0], start[1], start[2]};
    for (int cmd : cmds) {
      double next[6];
      planner.integrateCommand(cmd, state, next);
      std::copy(next, next + 3, state);
      planner.setState(state);
      EXPECT_FALSE(planner.checkIntersections())
          << state[0] << ' ' << state[1] << ' ' << state[2];
    }
    // the cells are 20/64 m wide, and there are 32 headings
    EXPECT_NEAR(state[0], goal[0], 0.3125);
    EXPECT_NEAR(state[1], goal[1], 0.3125);
    EXPECT_NEAR(remainder(state[2] - goal[2], 2 * M_PI), 0, 2 * M_PI / 32);
  }

  dynamicSystem ds;
  std::unique_ptr<configuration> cfg;
  motionPlanner planner;
};

class PlannerBaseTest : public PlannerTest,
                        public ::testing::WithParamInterface<const char *> {
 protected:
  void SetUp() override {
    PlannerTest::SetUp();
    ASSERT_NO_FATAL_FAILURE(Read(GetParam()));
  }
};

INSTANTIATE_TEST_SUITE_P(Bases, PlannerBaseTest,
                         ::testing::Values("offroadChassis4WS",
                                           "mechanumBase"));

TEST_P(PlannerBaseTest, FindsPathWithoutObstacles) {
  const double start[] = {5, 5, 0}, goal[] = {10, 13, 3 * M_PI / 4};
  std::vector<int> cmds;
  ASSERT_TRUE(planner.planPath(start, goal, cmds));
  Follow(start, goal, cmds);
}

TEST_P(PlannerBaseTest, GoesThroughGapInWall) {
  planner.obstacles = {Box(0, 9.5, 12, 10), Box(17, 9.5, 20, 10)};
  const double start[] = {4, 4, 0}, goal[] = {4, 16, 0};
  std::vector<int> cmds;
  ASSERT_TRUE(planner.planPath(start, goal, cmds));
  Follow(start, goal, cmds);
}

TEST_P(PlannerBaseTest, FindsNoPathThroughClosedWall) {
  planner.obstacles = {Box(-1, 9.5, 21, 10)};
  const double start[] = {4, 4, 0}, goal[] = {4, 16, 0};
  std::vector<int> cmds;
  EXPECT_FALSE(planner.planPath(start, goal, cmds));
  EXPECT_TRUE(cmds.empty());
}

TEST_P(PlannerBaseTest, RejectsBadGoals) {
  planner.obstacles = {Box(8, 8, 12, 12)};
  const double start[] = {4, 4, 0}, inside[] = {10, 10, 0},
               outside[] = {25, 10, 0};
  std::vector<int> cmds;
  EXPECT_FALSE(planner.planPath(start, inside, cmds));
  EXPECT_FALSE(planner.planPath(start, outside, cmds));
}

TEST_P(PlannerBaseTest, PlanningIsRepeatableAndLeavesTheBaseAlone) {
  planner.obstacles = {Box(8, 8, 10, 10)};
  const double here[] = {3, 4, 0.5}, start[] = {5, 5, 0}, goal[] = {14, 13, 1};
  planner.setState(here);
  std::vector<int> cmds, again;
  ASSERT_TRUE(planner.planPath(start, goal, cmds));
  ASSERT_TRUE(planner.planPath(start, goal, again));
  EXPECT_EQ(cmds, again);
  double state[3];
  planner.getState(state);
  for (int i = 0; i < 3; i++) EXPECT_NEAR(state[i], here[i], 1e-9);
}

TEST_P(PlannerBaseTest, NothingToDoAtTheGoal) {
  const double start[] = {5, 5, 0.1};
  std::vector<int> cmds(1, 0);
  EXPECT_TRUE(planner.planPath(start, start, cmds));
  EXPECT_TRUE(cmds.empty());
}

TEST_P(PlannerBaseTest, SeesWallThatCrossesTheBase) {
  const double state[] = {10, 10, 0};
  planner.setState(state);
  EXPECT_FALSE(planner.checkIntersections());
  // no corner of the wall is inside the base, or the other way around
  planner.obstacles = {Box(0, 9.99, 20, 10.01)};
  EXPECT_TRUE(planner.checkIntersections());
}

TEST_P(PlannerBaseTest, CommandsAreFilledWithZeros) {
  baseModule *base = cfg->getBase();
  for (int i = 0; i < base->numCommands(); i++) {
    double cmd[6] = {9, 9, 9, 9, 9, 9};
    base->getCommand(i, cmd);
    for (int j = 3; j < base->numDOF(); j++) EXPECT_EQ(cmd[j], 0);
  }
}

// It moves like a free body, but only in the directions that the wheels allow.
TEST_P(PlannerBaseTest, JacobianHasOnlyPossibleMotions) {
  const double state[3] = {1, 2, 0.7};
  planner.setState(state);
  link *root = cfg->mech->root;
  baseModule *base = (baseModule *)cfg->base;
  const triple pt = root->x + triple(1, 2, 3);
  const triple ahead(-sin(0.7), cos(0.7), 0), across(cos(0.7), sin(0.7), 0);

  matrix free(6, 6), J(6, 6);
  ASSERT_TRUE(cfg->mech->computeBaseJacobian(pt, free, 0, 0));
  auto twist = [](const triple &v, const triple &omega) {
    vector result(6);
    for (int i = 0; i < 3; i++) {
      result(i) = v(i);
      result(i + 3) = omega(i);
    }
    return result;
  };
  const triple zero(0, 0, 0), up(0, 0, 1);

  for (int full = 0; full < 2; full++) {
    SCOPED_TRACE(full);
    base->setFullMotion(full);
    ASSERT_TRUE(base->computeJacobian(J, root, pt, 1));
    const bool any = full || base->isHolonomic();
    auto expect = [&](const vector &t, bool possible) {
      vector result = J * t;
      if (possible) result -= free * t;
      EXPECT_NEAR(abs(result), 0, 1e-12);
    };
    expect(twist(ahead, zero), true);
    expect(twist(across, zero), any);
    expect(twist(zero, up), any);
    expect(twist(up, zero), false);
    expect(twist(zero, ahead), false);
    expect(twist(zero, across), false);
  }
}

TEST_F(PlannerTest, BaseWithoutCommandsIsAnError) {
  cfg = ReadConfiguration(D2K_SHORT_ARM);
  ASSERT_NE(cfg, nullptr);
  ASSERT_TRUE(cfg->init(&ds));
  std::vector<configuration *> cfgs(1, cfg.get());
  EXPECT_FALSE(planner.init(&cfgs));
}

TEST_F(PlannerTest, ReadsObstacles) {
  const std::string name = ::testing::TempDir() + "planner_test.obs";
  FILE *fp = fopen(name.c_str(), "w");
  ASSERT_NE(fp, nullptr);
  fputs("2\n3 1.5\n0 0 0\n1 0 0\n0 1 0\n4 2\n5 5 0\n6 5 0\n6 6 0\n5 6 0\n", fp);
  fclose(fp);
  ASSERT_TRUE(planner.readObstacles(name.c_str()));
  ASSERT_EQ(planner.obstacles.size(), 2);
  EXPECT_EQ(planner.obstacles[0].pts.size(), 3);
  EXPECT_EQ(planner.obstacles[0].height, 1.5);
  ExpectNear(planner.obstacles[1].pts[2], triple(6, 6, 0));

  fp = fopen(name.c_str(), "w");
  ASSERT_NE(fp, nullptr);
  fputs("2\n3 1.5\n0 0 0\n1 0 0\n", fp);
  fclose(fp);
  EXPECT_FALSE(planner.readObstacles(name.c_str()));
  EXPECT_TRUE(planner.obstacles.empty());
  EXPECT_FALSE(planner.readObstacles("no such file"));
  remove(name.c_str());
}

}  // namespace
