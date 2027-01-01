#include "d2k_fixture.h"

#include <dynoAux.h>
#include <globals.h>
#include <jointController.h>
#include <path.h>
#include <pidController.h>
#include <sriController.h>
#include <svd.h>

#include <sri.h>

#include <memory>

namespace {

class ControlTest : public ::testing::Test {
 protected:
  ControlTest() : ds(new dynamicSystem) {
    auto elbow = makeElbowJoint(NULL, 0.1, 0.1, 0.3, 1000, G_BLUE1, G_BLUE2);
    std::unique_ptr<mechanism> owned = assembly::connectParts(
        std::move(elbow), mechanism::FIXED_BASE, SO_ERRORS);
    mech = owned.get();
    mech->setPoseFromJoints();
    ds->addMechanism(std::move(owned));
    jt = mech->getJoint(0);
  }
  std::unique_ptr<dynamicSystem> ds;
  mechanism *mech;
  joint *jt;
};

int ApplyController(jointInfluence *influence, void *data) {
  dynamicSystem *ds = influence->ds;
  singleJointController *c = (singleJointController *)data;
  return c->computeTorqueCommand(ds->currentTime(), 0.002);
}

// The planned positions, for a joint that follows them exactly.
class TrajectoryTest : public ControlTest {
 protected:
  // Returns the largest speed.
  double Follow(singleJointController *c, double goal, double duration) {
    const int steps = 1000;
    const double dt = duration / steps;
    double speed = 0;
    c->thresh = 0;
    c->computeTorqueCommand(0, dt);
    for (int i = 1; i < steps; i++) {
      const double last = jt->pos(0);
      c->computeTorqueCommand(i * dt, dt);
      EXPECT_EQ(c->getMode(), singleJointController::TRAJECTORY);
      jt->pos(0) = c->p;
      speed = std::max(speed, fabs(jt->pos(0) - last) / dt);
      EXPECT_LE(fabs(jt->pos(0) - last), 2.1 * dt) << "jump at step " << i;
      if (testing::Test::HasFailure()) return speed;
    }
    EXPECT_NEAR(jt->pos(0), goal, 5e-3);
    return speed;
  }
};

TEST_F(TrajectoryTest, ReachesGoalFromAnyPosition) {
  for (double start : {0., 0.4, -0.3}) {
    for (double goal : {0., 1., -1., 0.05}) {
      if (start == goal) continue;
      SCOPED_TRACE(testing::Message() << start << " to " << goal);
      jt->pos(0) = start;
      singleJointController c;
      ASSERT_TRUE(c.init(jt));
      c.maxAcc = 4;
      ASSERT_TRUE(c.followTrajectory(goal, 1, 100));
      EXPECT_LE(Follow(&c, goal, c.tt), 1.01);
    }
  }
}

TEST_F(TrajectoryTest, ReachesGoalInGivenTime) {
  for (double start : {0., 0.4}) {
    for (double goal : {1., -1.}) {
      for (double max_acc : {1., 10.}) {
        SCOPED_TRACE(testing::Message()
                     << start << " to " << goal << ", " << max_acc);
        jt->pos(0) = start;
        singleJointController c;
        ASSERT_TRUE(c.init(jt));
        c.maxAcc = max_acc;
        ASSERT_TRUE(c.followTimedTrajectory(goal, 2, 100));
        EXPECT_LE(c.accEndT, 1 + 1e-9);
        Follow(&c, goal, 2);
      }
    }
  }
}

TEST_F(ControlTest, PathIsFollowedToItsEnd) {
  path p;
  p.setNumPoints(3, 1);
  p.tol[0] = 0.01;
  p.vTol[0] = 1;
  p.angleTol[0] = 0.1;
  p.waypt[0] = triple(0, 0, 0);
  p.waypt[1] = triple(1, 0, 0);
  p.waypt[2] = triple(1, 1, 0);
  p.reset();
  EXPECT_EQ(p.completion(), 0);
  triple target;
  quaternion q;
  EXPECT_EQ(p.getTargetPoint(triple(0.5, 0, 0), quaternion(), target, q), 0);
  EXPECT_FALSE(p.atStart());
  EXPECT_EQ(p.getTargetPoint(triple(0, 0, 0), quaternion(), target, q), 1);
  EXPECT_TRUE(p.atStart());
  ExpectNear(target, triple(1, 0, 0));
  EXPECT_EQ(p.getTargetPoint(triple(1, 0, 0), quaternion(), target, q), 2);
  EXPECT_FALSE(p.done());
  p.getTargetPoint(triple(1, 1, 0), quaternion(), target, q);
  EXPECT_TRUE(p.done());
  EXPECT_EQ(p.completion(), 1);
}

TEST_F(ControlTest, PathIgnoresDirections) {
  path p;
  p.numTranslationsIgnored = 1;
  p.ignoreTranslation[0] = triple(0, 0, 2);
  p.numRotationsIgnored = 1;
  p.ignoreRotation[0] = triple(1, 0, 0);
  p.computeProjectionMatrix();
  ExpectNear(p.makeProjection(triple(1, 2, 3)), triple(1, 2, 0));
  ExpectNear(p.makeRotationProjection(triple(1, 2, 3)), triple(0, 2, 3));
}

TEST_F(ControlTest, PositionModeIntegratesError) {
  singleJointController c;
  ASSERT_TRUE(c.init(jt));
  c.setMode(singleJointController::POSITION);
  c.thresh = 0;
  c.p = jt->pos(0) + 0.2;
  for (int i = 1; i <= 100; i++) c.computeTorqueCommand(i * 0.01, 0.01);
  EXPECT_NEAR(c.errorI, 0.2 * 1, 1e-9);
}

TEST_F(ControlTest, PositionModeTimesOutOnlyAwayFromGoal) {
  for (int verbose : {SO_NONE, SO_DEBUG}) {
    singleJointController c;
    ASSERT_TRUE(c.init(jt));
    c.verboseLevel = verbose;
    c.thresh = 0.01;
    testing::internal::CaptureStdout();
    c.setPositionCommand(jt->pos(0) + 0.2, 0.5);
    c.computeTorqueCommand(0, 0.01);
    EXPECT_EQ(c.status, CTRL_ACTIVE);
    c.computeTorqueCommand(1, 0.01);
    EXPECT_EQ(c.status, CTRL_ERROR);

    c.setPositionCommand(jt->pos(0), 0.5);
    c.computeTorqueCommand(0, 0.01);
    c.computeTorqueCommand(1, 0.01);
    EXPECT_EQ(c.status, CTRL_DONE);
    testing::internal::GetCapturedStdout();
  }
}

class PidTest : public D2kTest {};

// The integral must not depend on how often the controller runs, nor on the
// solver repeating a part of the simulation.
TEST_F(PidTest, IntegralDependsOnTimeOnly) {
  dynamicSystem ds;
  auto cfg = ReadConfiguration(D2K_SHORT_ARM);
  ASSERT_NE(cfg, nullptr);
  ASSERT_TRUE(cfg->init(&ds));
  std::vector<configuration *> cfgs = {cfg.get()};
  for (int steps : {10, 1000}) {
    pidController pid;
    ASSERT_TRUE(pid.init(&cfgs));
    cfg->updateStateFromMech();
    pid.pos = cfg->pos;
    pid.pos(0) += 0.1;
    int computed_acc;
    for (int i = 0; i <= steps; i++) {
      pid.computeTorqueCommand(2.0 * i / steps, computed_acc);
    }
    pid.computeTorqueCommand(1, computed_acc);
    pid.computeTorqueCommand(2, computed_acc);
    EXPECT_NEAR(pid.esum(0), 0.1 * 2, 1e-9) << steps << " steps";
  }
}

TEST(SmallestSingularValue, SkipsUnusedOutputsAndLockedJoints) {
  const matrix j = MakeMatrix(2, 3, {3, 0, 0, 0, 0.5, 0});
  EXPECT_NEAR(smallestSingularValue(j), 0.5, 1e-9);
  const int unused[] = {0, 1};
  EXPECT_NEAR(smallestSingularValue(j, unused), 3, 1e-9);
  const int locked[] = {0, 1, 0};
  EXPECT_NEAR(smallestSingularValue(j, NULL, locked), 0, 1e-9);
  EXPECT_EQ(smallestSingularValue(transpose(j)), 0);
}

// Tests both ways to compute the singularity robust inverse: with doSVD(), if
// the parameter is 1, or with the inverse of J*J'.
class SriTest : public ::testing::TestWithParam<int> {
 protected:
  void SetUp() override { useSVDforSRI = GetParam(); }
  void TearDown() override { useSVDforSRI = 0; }

  vector Solve(matrix j, vector dx) {
    nullspace.resize(j.ncols(), j.ncols());
    return computeSRIJointDiffs(&j, dx, omega, 0.1, 0.0003, singular,
                                has_nullspace, &nullspace, NULL, NULL,
                                min_singular_value);
  }
  double min_singular_value = 0;
  double omega = -1;
  int singular = -1, has_nullspace = -1;
  matrix nullspace;
};

INSTANTIATE_TEST_SUITE_P(, SriTest, ::testing::Values(0, 1),
                         [](const auto &info) {
                           return std::string(info.param ? "Svd" : "Inverse");
                         });

TEST_P(SriTest, FindsShortestSolutionIfUnderconstrained) {
  const matrix j = MakeMatrix(2, 3, {1, 0, 1, 0, 2, 0});
  const vector dq = Solve(j, MakeVector({1, 2}));
  EXPECT_EQ(singular, 0);
  ExpectNear(dq, MakeVector({0.5, 1, 0.5}), 1e-9);
  EXPECT_EQ(has_nullspace, 1);
  ASSERT_EQ(nullspace.ncols(), 1);
  ExpectNear(j * nullspace, MakeMatrix(2, 1, {0, 0}), 1e-9);
}

TEST_P(SriTest, SolvesSquareSystem) {
  const matrix j = MakeMatrix(2, 2, {1, 2, 3, 4});
  const vector dx = MakeVector({5, 6});
  ExpectNear(j * Solve(j, dx), dx, 1e-9);
  EXPECT_EQ(singular, 0);
  EXPECT_EQ(has_nullspace, 0);
}

TEST_P(SriTest, FindsLeastSquaresSolutionIfOverconstrained) {
  const matrix j = MakeMatrix(3, 2, {1, 0, 0, 1, 1, 1});
  // J*J' is always singular then, so that the solution is damped a little.
  const double tolerance = GetParam() ? 1e-9 : 1e-3;
  for (int step = 0; step < 3; step++) {
    // compatible velocities
    ExpectNear(Solve(j, MakeVector({1, 2, 3})), MakeVector({1, 2}), tolerance);
    EXPECT_EQ(singular, !GetParam());
    // incompatible velocities
    ExpectNear(Solve(j, MakeVector({1, 2, 0})), MakeVector({0, 1}), tolerance);
  }
}

TEST_P(SriTest, SolutionIsBoundedAtSingularity) {
  const matrix j = MakeMatrix(2, 3, {1, 1, 0, 2, 2, 0});
  // compatible velocities
  ExpectNear(Solve(j, MakeVector({1, 2})), MakeVector({0.5, 0.5, 0}), 1e-3);
  // The first joints can't move the end point like this.
  ExpectNear(Solve(j, MakeVector({2, -1})), MakeVector({0, 0, 0}), 1e-9);
}

// The end point approaches the limit of the workspace of an arm with two links
// of length 1, while it should move outward.
matrix TwoLinkJacobian(double elbow) {
  return MakeMatrix(2, 2,
                    {-sin(elbow), -sin(elbow), 1 + cos(elbow), cos(elbow)});
}

TEST_P(SriTest, DampsWhenManipulabilityDropsSuddenly) {
  auto jacobian = TwoLinkJacobian;
  const vector dx = MakeVector({1, 0});
  Solve(jacobian(1), dx);
  EXPECT_EQ(singular, 0);
  const double elbow = 1e-3;
  const vector dq = Solve(jacobian(elbow), dx);
  EXPECT_EQ(singular, 1);
  // Without damping, it would be more than 1 / elbow.
  EXPECT_LT(abs(dq), 0.1 / elbow);
  // It doesn't drop any further.
  Solve(jacobian(elbow), dx);
  EXPECT_EQ(singular, 0);
}

// mu has the same meaning for both ways: the smallest allowed ratio between
// the products of the singular values in two steps.
TEST_P(SriTest, MuLimitsDropOfManipulability) {
  const vector dx = MakeVector({1, 0});
  Solve(MakeMatrix(2, 2, {1, 0, 0, 1}), dx);
  Solve(MakeMatrix(2, 2, {1, 0, 0, 0.11}), dx);
  EXPECT_EQ(singular, 0);
  EXPECT_NEAR(omega, 0.11, 1e-9);
  Solve(MakeMatrix(2, 2, {1, 0, 0, 0.11 * 0.09}), dx);
  EXPECT_EQ(singular, 1);
}

TEST_P(SriTest, LockedJointsDoNotMove) {
  matrix j = MakeMatrix(2, 3, {1, 0, 1, 0, 2, 0});
  vector dx = MakeVector({1, 2});
  const int locked[] = {1, 0, 0};
  const vector dq =
      computeSRIJointDiffs(&j, dx, omega, 0.1, 0.0003, singular, has_nullspace,
                           &nullspace, locked, NULL, 0);
  EXPECT_EQ(singular, 0);
  ExpectNear(dq, MakeVector({0, 1, 1}), 1e-9);
}

// The same, but the elbow straightens slowly.
TEST_P(SriTest, DampsWhenApproachingSingularitySlowly) {
  const vector dx = MakeVector({1, 0});
  min_singular_value = 0.05;
  double last_speed = 0;
  for (double elbow = 1; elbow > 1e-5; elbow *= 0.95) {
    const matrix j = TwoLinkJacobian(elbow);
    const double speed = abs(Solve(j, dx));
    // Evaluators give up after some singular steps, but this isn't one yet.
    if (elbow > 0.01) {
      EXPECT_EQ(singular, 0);
    }
    // The largest value of s / (s^2 + lambda), for a constant lambda, is 29.
    EXPECT_LT(speed, 40) << "elbow angle " << elbow;
    // The damping sets in without a jump.
    if (last_speed > 0) {
      EXPECT_NEAR(speed, last_speed, 0.15 * last_speed);
    }
    last_speed = speed;
  }
}

TEST_P(SriTest, DampsWhenStartingCloseToSingularity) {
  min_singular_value = 0.05;
  EXPECT_LT(abs(Solve(TwoLinkJacobian(0.02), MakeVector({1, 0}))), 40);
  EXPECT_EQ(singular, 0);
}

// A path with a constant velocity.
class ConstantVelocityPath : public genericPath {
 public:
  explicit ConstantVelocityPath(const vector &v) : v(v) {}
  synObject *copy() const override { return NULL; }
  void getStartPoint(triple &t, quaternion &q) override {}
  vector computeVel(double dt, quaternion *output_frame) override { return v; }
  triple computeCrossTrackError(triple &pos) override { return 0; }
  triple computeOrientationError(quaternion &q) override { return 0; }

  vector v;
};

class SriControllerTest : public D2kTest,
                          public ::testing::WithParamInterface<int> {
 protected:
  void SetUp() override { useSVDforSRI = GetParam(); }
  void TearDown() override { useSVDforSRI = 0; }

  // Reads an arm, and computes the joint velocities for its end point.
  void Command(const std::string &file, const vector &v) {
    cfg = ReadConfiguration(file);
    ASSERT_NE(cfg, nullptr);
    ASSERT_TRUE(cfg->init(&ds));
    ASSERT_EQ(cfg->numEndPoints(), 1);
    ds.setMode(dynamicSystem::KINEMATIC);
    path.reset(new ConstantVelocityPath(v));
    cfg->getEndPoint(0)->userData = path.get();
    std::vector<configuration *> cfgs = {cfg.get()};
    ASSERT_TRUE(ctrl.init(&cfgs));
    ASSERT_TRUE(ctrl.computeAccelerationCommand(0));
  }

  dynamicSystem ds;
  std::unique_ptr<configuration> cfg;
  std::unique_ptr<ConstantVelocityPath> path;
  sriController ctrl;
};

INSTANTIATE_TEST_SUITE_P(, SriControllerTest, ::testing::Values(0, 1),
                         [](const auto &info) {
                           return std::string(info.param ? "Svd" : "Inverse");
                         });

TEST_P(SriControllerTest, RedundantArmFollowsCommand) {
  const vector v = MakeVector({0.01, -0.02, 0.015, 0.01, 0.005, -0.01});
  Command(DataFile("manip.cfg.hjson"), v);
  ASSERT_GT(cfg->J->ncols(), cfg->J->nrows());
  ExpectNear(*cfg->J * ctrl.velCmd, v, 1e-9);
}

// The redundant joint moves the arm away from its joint limits, and does not
// change the motion of the end point.
TEST_P(SriControllerTest, RedundantArmAvoidsJointLimits) {
  const vector v = MakeVector({0.01, -0.02, 0.015, 0.01, 0.005, -0.01});
  Command(DataFile("manip.cfg.hjson"), v);
  for (int i = 0; i < cfg->numJoints(); i++) {
    joint *jt = cfg->getJoint(i);
    // They are close to their upper limits.
    jt->limits[0] = 1;
    jt->min(0) = jt->pos(0) - 1.8;
    jt->max(0) = jt->pos(0) + 0.2 * (i % 2 + 1);
  }
  vector velocities[2];
  for (int descend : {0, 1}) {
    ctrl.doGradientDescent = descend;
    ASSERT_TRUE(ctrl.computeAccelerationCommand(0));
    velocities[descend] = ctrl.velCmd;
    ExpectNear(*cfg->J * ctrl.velCmd, v, 1e-9);
  }
  const vector change = velocities[1] - velocities[0];
  EXPECT_GT(abs(change), 1e-6);
  vector gradient(cfg->J->ncols());
  cfg->computeLimitGradient(gradient);
  EXPECT_LT(change * gradient, 0);
}

// The arm can't follow the command, but should get as close as possible.
TEST_P(SriControllerTest, ArmWithFewJointsMinimizesError) {
  const vector v = MakeVector({0.01, -0.02, 0.015, 0.01, 0.005, -0.01});
  Command(D2K_SHORT_ARM, v);
  ASSERT_LT(cfg->J->ncols(), cfg->J->nrows());
  const vector error = *cfg->J * ctrl.velCmd - v;
  EXPECT_GT(abs(error), 1e-3);
  // No joint can reduce it. The default mode always damps the solution a bit.
  const vector gradient = transpose(*cfg->J) * error;
  EXPECT_LT(abs(gradient), GetParam() ? 1e-9 : 1e-4);
}

TEST_P(SriControllerTest, ArmWithFewJointsFollowsPossibleCommand) {
  Command(D2K_SHORT_ARM, MakeVector({0, 0, 0, 0, 0, 0}));
  vector joint_velocities(cfg->J->ncols());
  for (int i = 0; i < joint_velocities.size(); i++) {
    joint_velocities(i) = 0.01 * (i + 1);
  }
  path->v = *cfg->J * joint_velocities;
  ASSERT_TRUE(ctrl.computeAccelerationCommand(0));
  // The joint velocities may differ, since two joints of the arm have the same
  // axis in this pose.
  ExpectNear(*cfg->J * ctrl.velCmd, path->v, GetParam() ? 1e-9 : 1e-4);
}

}  // namespace
