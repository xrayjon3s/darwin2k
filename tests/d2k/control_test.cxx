#include "d2k_fixture.h"

#include <dynoAux.h>
#include <jointController.h>
#include <path.h>
#include <pidController.h>
#include <sriController.h>
#include <svd.h>

#include <sri.h>

namespace {

class ControlTest : public ::testing::Test {
 protected:
  ControlTest() : ds(new dynamicSystem) {
    assembly *elbow =
        makeElbowJoint(NULL, 0.1, 0.1, 0.3, 1000, G_BLUE1, G_BLUE2);
    mech = elbow->connectParts(mechanism::FIXED_BASE, SO_ERRORS);
    mech->setPoseFromJoints();
    ds->addMechanism(mech);
    jt = mech->getJoint(0);
  }
  ~ControlTest() override {
    delete ds;
    freeSVDList();
  }
  dynamicSystem *ds;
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

TEST(SriTest, SolvesForJointVelocities) {
  matrix j = MakeMatrix(2, 3, {1, 0, 1, 0, 2, 0});
  vector dx = MakeVector({1, 2});
  double omega = 1;
  int singular = 0, has_nullspace = 0;
  matrix nullspace(3, 3);
  const vector dq = computeSRIJointDiffs(&j, dx, omega, 0, 0, singular,
                                         has_nullspace, &nullspace);
  ExpectNear(j * dq, dx, 1e-6);
  // the shortest solution
  ExpectNear(dq, MakeVector({0.5, 1, 0.5}), 1e-6);
  freeSVDList();
}

}  // namespace
