#include "dyno_fixture.h"

namespace {

// Runs each test with both algorithms for forward dynamics.
class DynamicsTest : public DynoTest,
                     public ::testing::WithParamInterface<bool> {
 protected:
  DynamicsTest() : algorithm_(GetParam(), GetParam()) {}

 private:
  ScopedAlgorithm algorithm_;
};

INSTANTIATE_TEST_SUITE_P(, DynamicsTest, ::testing::Bool(),
                         [](const auto &info) {
                           return info.param ? "Featherstone" : "MassMatrix";
                         });

TEST_P(DynamicsTest, ThrownBlockFollowsParabola) {
  mechanism *m = AddBlock(triple(0.1, 0.2, 0.3), triple(1, 2, 3));
  AddGravity();
  const triple start = m->root->x;
  m->root->v = triple(1, -2, 3);
  m->updateSystemVelFromMech();
  Simulate(1.5);
  ExpectNear(m->root->x - start,
             triple(1.5, -3, 4.5 - kGravity * 1.5 * 1.5 / 2), 1e-9);
  ExpectNear(m->root->v, triple(1, -2, 3 - kGravity * 1.5), 1e-9);
}

TEST_P(DynamicsTest, TumblingBlockConservesMomentumAndEnergy) {
  mechanism *m = AddBlock(triple(0.1, 0.2, 0.3), triple(0, 0, 0),
                          mechanism::FREE_BASE, quaternion(), 1000);
  SetTolerance(1e-8);
  // near the axis of intermediate inertia, about which rotation is unstable
  m->root->omega = triple(0.01, 5, 0.01);
  m->updateSystemVelFromMech();
  const triple momentum = AngularMomentum(m);
  const double energy = KineticEnergy(m);
  Simulate(5);
  ExpectNear(AngularMomentum(m), momentum, 1e-5 * abs(momentum));
  EXPECT_NEAR(KineticEnergy(m), energy, 1e-5 * energy);
}

// An elbow joint whose first half is fixed, so that the second half swings.
class Pendulum {
 public:
  explicit Pendulum(mechanism *mech)
      : m(mech), jt(m->getJoint(0)), bob(m->getLink(1)) {
    const triple r = bob->x - jt->origin, axis = jt->axis[0];
    distance = abs(r - (r * axis) * axis);
    // parallel axis theorem
    const triple body_axis = bob->TdirInv(axis);
    inertia =
        body_axis * (bob->Ibody * body_axis) + bob->mass * distance * distance;
  }
  double SmallAnglePeriod() const {
    return 2 * M_PI * sqrt(inertia / (bob->mass * kGravity * distance));
  }

  mechanism *m;
  joint *jt;
  link *bob;
  double distance, inertia;
};

// Turned so that the links, which are along x, hang down.
const quaternion kHanging = AxisAngle(triple(0, 1, 0), M_PI / 2);

TEST_P(DynamicsTest, PendulumHasExpectedPeriod) {
  Pendulum p(AddAssembly(MakeArm(1), mechanism::FIXED_BASE, kHanging));
  ASSERT_NEAR(p.jt->axis[0](2), 0, 1e-12);
  AddGravity();
  SetTolerance(1e-8);
  const double period = p.SmallAnglePeriod(), amplitude = 0.02;
  p.jt->pos(0) = amplitude;
  p.m->setPoseFromJoints();
  Simulate(period / 4);
  EXPECT_NEAR(p.jt->pos(0), 0, 1e-3 * amplitude);
  Simulate(period / 4);
  EXPECT_NEAR(p.jt->pos(0), -amplitude, 1e-3 * amplitude);
  Simulate(period / 2);
  EXPECT_NEAR(p.jt->pos(0), amplitude, 1e-3 * amplitude);
}

TEST_P(DynamicsTest, SwingingArmConservesEnergy) {
  mechanism *m = AddAssembly(MakeArm(3), mechanism::FIXED_BASE,
                             AxisAngle(triple(1, 2, 3), 0.8));
  AddGravity();
  SetTolerance(1e-8);
  const double energy = PotentialEnergy(m);
  Simulate(0.3);
  const double kinetic = KineticEnergy(m);
  EXPECT_GT(kinetic, 1);
  EXPECT_NEAR(kinetic + PotentialEnergy(m), energy, 1e-5 * kinetic);
}

TEST_P(DynamicsTest, FloatingArmConservesMomentumAndEnergy) {
  mechanism *m = AddAssembly(MakeArm(3), mechanism::FREE_BASE);
  SetTolerance(1e-8);
  m->root->v = triple(1, 2, 3);
  m->root->omega = triple(0.5, 1, 0.2);
  for (int i = 0; i < 3; i++) m->getJoint(i)->vel(0) = i - 0.5;
  m->updateSystemVelFromMech();
  // updates the velocities of the other links
  Simulate(1e-6);
  const triple linear = LinearMomentum(m), angular = AngularMomentum(m);
  const double energy = KineticEnergy(m);
  Simulate(0.5);
  ExpectNear(LinearMomentum(m), linear, 1e-5 * abs(linear));
  ExpectNear(AngularMomentum(m), angular, 1e-5 * abs(linear));
  EXPECT_NEAR(KineticEnergy(m), energy, 1e-5 * energy);
}

TEST_P(DynamicsTest, ArmOnPlanarBaseConservesMomentumAndEnergy) {
  mechanism *m = AddAssembly(MakeArm(3), mechanism::PLANAR_BASE,
                             AxisAngle(triple(0, 0, 1), 0.5));
  SetTolerance(1e-8);
  m->root->v = triple(1, 2, 0);
  m->root->omega = triple(0, 0, 2);
  for (int i = 0; i < 3; i++) m->getJoint(i)->vel(0) = i - 0.5;
  m->updateSystemVelFromMech();
  Simulate(1e-6);
  const triple linear = LinearMomentum(m), angular = AngularMomentum(m);
  const double energy = KineticEnergy(m);
  Simulate(0.5);
  // The plane exerts forces along z and moments about x and y.
  EXPECT_NEAR(LinearMomentum(m)(0), linear(0), 1e-5 * abs(linear));
  EXPECT_NEAR(LinearMomentum(m)(1), linear(1), 1e-5 * abs(linear));
  EXPECT_NEAR(AngularMomentum(m)(2), angular(2), 1e-5 * abs(linear));
  EXPECT_NEAR(KineticEnergy(m), energy, 1e-5 * energy);
}

TEST_P(DynamicsTest, JointSpringOscillates) {
  Pendulum p(AddAssembly(MakeArm(1), mechanism::FIXED_BASE));
  SetTolerance(1e-8);
  auto spring = std::make_unique<dofDampedSpring>(p.jt, 2, 0);
  spring->setPoint = 0.1;
  ds->addObject(std::move(spring));
  Simulate(M_PI * sqrt(p.inertia / 2));
  EXPECT_NEAR(p.jt->pos(0), 0.2, 1e-4);
}

TEST_P(DynamicsTest, LockedJointDoesNotMove) {
  mechanism *m = AddAssembly(MakeArm(2), mechanism::FIXED_BASE,
                             AxisAngle(triple(1, 1, 0), M_PI / 3));
  AddGravity();
  EXPECT_TRUE(m->getJoint(1)->setLock(0, 1));
  EXPECT_TRUE(m->getJoint(1)->isLocked(0));
  Simulate(0.2);
  EXPECT_NEAR(m->getJoint(1)->pos(0), 0, 1e-12);
  EXPECT_GT(fabs(m->getJoint(0)->pos(0)), 0.01);
}

// Links beyond a locked joint must move as if the joint were rigid.
TEST_P(DynamicsTest, ArmWithLockedJointConservesEnergy) {
  mechanism *m = AddAssembly(MakeArm(3), mechanism::FIXED_BASE,
                             AxisAngle(triple(1, 2, 3), 0.8));
  SetTolerance(1e-8);
  AddGravity();
  const double energy = PotentialEnergy(m);
  EXPECT_TRUE(m->getJoint(1)->setLock(0, 1));
  Simulate(0.3);
  const double kinetic = KineticEnergy(m);
  EXPECT_GT(kinetic, 1);
  EXPECT_NEAR(kinetic + PotentialEnergy(m), energy, 1e-5 * kinetic);
  EXPECT_NEAR(m->getJoint(1)->pos(0), 0, 1e-12);
}

TEST_P(DynamicsTest, LockedJointsAreCounted) {
  mechanism *m = AddAssembly(MakeArm(2), mechanism::FIXED_BASE);
  joint *jt = m->getJoint(1);
  EXPECT_TRUE(jt->setLock(0, 1));
  EXPECT_EQ(m->numLocked(), 1);
  EXPECT_EQ(m->numSystemLocked(), 1);
  EXPECT_TRUE(jt->setLock(0, 0));
  EXPECT_FALSE(jt->isLocked(0));
  EXPECT_EQ(m->numLocked(), 0);
  EXPECT_EQ(m->numSystemLocked(), 0);
}

// A block that slides along another block, which rotates freely.
TEST_P(DynamicsTest, SlidingJointConservesMomentumAndEnergy) {
  auto as = std::make_unique<assembly>();
  part *p1 = as->addPart(createBlockPart(triple(0.1, 0.2, 0.5), 1000, G_BLUE1));
  part *p2 = as->addPart(createBlockPart(triple(0.1, 0.1, 0.3), 1000, G_BLUE2));
  int error = 0;
  joint::create(p1->getConnector(0), p2->getConnector(1), 0, joint::PRISMATIC,
                error, NULL);
  ASSERT_FALSE(error);
  as->root = p1;
  mechanism *m = AddAssembly(std::move(as), mechanism::FREE_BASE);
  SetTolerance(1e-8);
  m->root->omega = triple(1, 2, 0.5);
  m->getJoint(0)->vel(0) = 0.5;
  m->updateSystemVelFromMech();
  Simulate(1e-6);
  const triple linear = LinearMomentum(m), angular = AngularMomentum(m);
  const double energy = KineticEnergy(m);
  Simulate(0.5);
  EXPECT_GT(fabs(m->getJoint(0)->pos(0)), 0.1);
  ExpectNear(LinearMomentum(m), linear, 1e-5 * abs(angular));
  ExpectNear(AngularMomentum(m), angular, 1e-5 * abs(angular));
  EXPECT_NEAR(KineticEnergy(m), energy, 1e-5 * energy);
}

TEST_P(DynamicsTest, PlanarBaseStaysInPlane) {
  mechanism *m =
      AddBlock(triple(1, 1, 1), triple(0, 0, 0), mechanism::PLANAR_BASE);
  AddGravity();
  const triple start(m->root->x(0), m->root->x(1), 0);
  m->root->v = triple(1, 0, 0);
  m->root->omega = triple(0, 0, 2);
  m->updateSystemVelFromMech();
  Simulate(0.5);
  ExpectNear(m->root->x, start + triple(0.5, 0, 0), 1e-9);
  ExpectSameRotation(m->root->Q, AxisAngle(triple(0, 0, 1), 1), 1e-6);
}

// Featherstone's algorithm doesn't need the equations of motion, but others do.
class EquationsTest
    : public DynoTest,
      public ::testing::WithParamInterface<mechanism::baseMotionType> {
 protected:
  mechanism *AddMovingArm() {
    mechanism *m = AddAssembly(MakeArm(4), GetParam());
    AddGravity();
    for (int i = 0; i < m->numJoints(); i++) {
      m->getJoint(i)->pos(0) = 0.3 + 0.2 * i;
      m->getJoint(i)->vel(0) = 0.8 - 0.5 * i;
    }
    m->setPoseFromJoints(m->root->Q, m->root->x);
    return m;
  }
};

INSTANTIATE_TEST_SUITE_P(, EquationsTest,
                         ::testing::Values(mechanism::FIXED_BASE,
                                           mechanism::PLANAR_BASE,
                                           mechanism::FREE_BASE));

TEST_P(EquationsTest, DoNotDependOnAlgorithm) {
  matrix m[2];
  vector v[2];
  for (int featherstone = 0; featherstone < 2; featherstone++) {
    ScopedAlgorithm algorithm(featherstone, featherstone);
    ds = std::make_unique<dynamicSystem>();
    mechanism *arm = AddMovingArm();
    // they have to belong to the current state, not to the first one
    for (int i = 0; i < 3; i++) {
      ASSERT_NO_FATAL_FAILURE(Simulate(0.01, 0.001));
      ASSERT_TRUE(arm->getDynamicEquations(&m[featherstone], &v[featherstone]));
    }
  }
  ASSERT_GT(m[0].norm(), 0.1);
  ASSERT_GT(v[0].norm(), 0.1);
  EXPECT_NEAR((m[0] - m[1]).norm() / m[0].norm(), 0, 1e-6);
  EXPECT_NEAR((v[0] - v[1]).norm() / v[0].norm(), 0, 1e-6);
}

TEST_P(EquationsTest, QueryDoesNotChangeMotion) {
  ScopedAlgorithm algorithm(true, true);
  vector state[2];
  for (int query = 0; query < 2; query++) {
    ds = std::make_unique<dynamicSystem>();
    mechanism *arm = AddMovingArm();
    for (int i = 0; i < 20; i++) {
      ASSERT_NO_FATAL_FAILURE(Simulate(0.01));
      if (query) ASSERT_TRUE(arm->getDynamicEquations(NULL, NULL));
    }
    arm->getState(state[query]);
  }
  EXPECT_EQ((state[0] - state[1]).norm(), 0);
}

// Applies constant forces to all degrees of freedom, also those of the base.
class ConstantForces : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS(ConstantForces);
  DECLARE_PARENT_CLASS(dynoInfluence);

  int apply() override {
    for (int i = 0; i < mech->numDOFs; i++) mech->T(i) += 0.4 - 0.15 * i;
    return 1;
  }

  mechanism *mech = nullptr;
};
DEFINE_CLASS_ID(ConstantForces);

TEST_P(EquationsTest, ForcesOnTheBaseDoNotDependOnAlgorithm) {
  vector state[2];
  for (int featherstone = 0; featherstone < 2; featherstone++) {
    ScopedAlgorithm algorithm(featherstone, featherstone);
    ds = std::make_unique<dynamicSystem>();
    mechanism *arm = AddMovingArm();
    auto forces = std::make_unique<ConstantForces>();
    forces->mech = arm;
    ASSERT_TRUE(ds->addObject(std::move(forces)));
    ASSERT_NO_FATAL_FAILURE(Simulate(0.05, 0.001));
    arm->getState(state[featherstone]);
  }
  EXPECT_NEAR((state[0] - state[1]).norm(), 0, 1e-6);
}

}  // namespace
