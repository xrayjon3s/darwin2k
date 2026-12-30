#include "dyno_fixture.h"

namespace {

// Constraints are only complete for the algorithm based on the mass matrix.
class ConstraintTest : public DynoTest {
 protected:
  ConstraintTest() : algorithm_(false, false) {}

 private:
  ScopedAlgorithm algorithm_;
};

TEST_F(ConstraintTest, BallJointKeepsPointInPlace) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  AddGravity();
  SetTolerance(1e-7);
  link *l = m->root;
  const triple body_point = l->com + triple(0.3, 0.1, 0.2);
  const triple pivot = l->T(body_point);
  ASSERT_TRUE(ds->addObject(new ballJointConstraint(l, body_point, pivot)));
  const double energy = KineticEnergy(m) + PotentialEnergy(m);
  Simulate(0.5);
  EXPECT_GT(abs(l->v), 0.1);
  ExpectNear(l->T(body_point), pivot, 1e-4);
  EXPECT_NEAR(KineticEnergy(m) + PotentialEnergy(m), energy,
              1e-3 * KineticEnergy(m));
}

TEST_F(ConstraintTest, BallJointBetweenBodiesConservesMomentum) {
  mechanism *a = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  mechanism *b = AddBlock(triple(0.2, 0.2, 0.2), triple(1, 0, 0),
                          mechanism::FREE_BASE, quaternion(), 2);
  SetTolerance(1e-7);
  const triple middle = 0.5 * (a->root->x + b->root->x);
  const triple pa = a->root->Tinv(middle), pb = b->root->Tinv(middle);
  ASSERT_TRUE(ds->addObject(new ballJointConstraint(a->root, pa, b->root, pb)));
  a->root->omega = triple(0, 0, 1);
  a->root->v = triple(0, 0, 1) ^ (a->root->x - middle);
  a->updateSystemVelFromMech();
  const triple linear = LinearMomentum(a) + LinearMomentum(b);
  const triple angular = AngularMomentum(a) + AngularMomentum(b);
  Simulate(0.5);
  ExpectNear(a->root->T(pa), b->root->T(pb), 1e-4);
  ExpectNear(LinearMomentum(a) + LinearMomentum(b), linear, 1e-6);
  ExpectNear(AngularMomentum(a) + AngularMomentum(b), angular, 1e-5);
}

TEST_F(ConstraintTest, RigidClosureHoldsBody) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(1, 2, 3));
  AddGravity();
  const triple x = m->root->x;
  ASSERT_TRUE(ds->addObject(new rigidClosure(m->root)));
  m->Minv = 99;  // all of its elements must be computed
  Simulate(0.5);
  ExpectNear(m->root->x, x, 1e-5);
  ExpectSameRotation(m->root->Q, quaternion(), 1e-5);
}

TEST_F(ConstraintTest, LimitStopsJoint) {
  mechanism *m = AddAssembly(MakeArm(1), mechanism::FIXED_BASE);
  joint *jt = m->getJoint(0);
  jt->max(0) = 0.5;
  ASSERT_TRUE(ds->addObject(new limitConstraint(jt)));
  jt->vel(0) = 1;
  m->updateSystemVelFromMech();
  Simulate(0.4);
  EXPECT_NEAR(jt->pos(0), 0.4, 1e-6);
  Simulate(0.6);
  EXPECT_NEAR(jt->pos(0), 0.5, 2e-3);
  EXPECT_NEAR(jt->vel(0), 0, 1e-3);
}

// The mechanisms have a common system of equations, in which the joints of the
// second one come after those of the first.
TEST_F(ConstraintTest, LimitStopsJointsOfCoupledMechanisms) {
  for (bool limit_first : {true, false}) {
    SCOPED_TRACE(limit_first);
    joint *jt[2];
    for (joint *&j : jt) {
      j = AddAssembly(MakeArm(1), mechanism::FIXED_BASE)->getJoint(0);
    }
    limitConstraint *limits[2];
    for (int i = 0; i < 2; i++) {
      jt[i]->max(0) = 0.5 + i;
      limits[i] = new limitConstraint(jt[i]);
      if (limit_first) ASSERT_TRUE(ds->addObject(limits[i]));
    }
    ASSERT_TRUE(
        ds->addObject(new simpleJointConstraint(jt[0], jt[1], 0, 0, 1)));
    for (limitConstraint *limit : limits) {
      if (!limit_first) ASSERT_TRUE(ds->addObject(limit));
    }
    for (joint *j : jt) {
      j->vel(0) = 1;
      j->mech->updateSystemVelFromMech();
    }
    Simulate(1);
    for (joint *j : jt) EXPECT_NEAR(j->pos(0), 0.5, 5e-3);
  }
}

TEST_F(ConstraintTest, CoupledJointsMoveTogether) {
  mechanism *m = AddAssembly(MakeArm(2), mechanism::FIXED_BASE);
  SetTolerance(1e-7);
  ASSERT_TRUE(ds->addObject(
      new simpleJointConstraint(m->getJoint(0), m->getJoint(1), 0, 0, 1)));
  vector torque = MakeVector({0.5, 0});
  ds->addObject(new dofInfluence(m, &torque));
  Simulate(0.5);
  EXPECT_GT(fabs(m->getJoint(0)->pos(0)), 1e-3);
  EXPECT_NEAR(m->getJoint(0)->pos(0), m->getJoint(1)->pos(0), 1e-4);
}

// FIXME: The solver ignores the limit of the force if there are only bilateral
// constraints, so the joint never slips.
TEST_F(ConstraintTest, StictionHoldsJoint) {
  mechanism *m = AddAssembly(MakeArm(1), mechanism::FIXED_BASE);
  joint *jt = m->getJoint(0);
  jt->vtol(0) = 1e-3;
  jointStictionConstraint *stiction = new jointStictionConstraint(jt, 0.5);
  EXPECT_EQ(stiction->maxForce[0], 0.5);
  EXPECT_EQ(stiction->minForce[0], -0.5);
  ASSERT_TRUE(ds->addObject(stiction));
  vector torque = MakeVector({0.4});
  ds->addObject(new dofInfluence(m, &torque));
  Simulate(0.2);
  EXPECT_NEAR(jt->pos(0), 0, 1e-6);
}

TEST_F(ConstraintTest, RemovedConstraintNoLongerActs) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  AddGravity();
  constraint *c = new rigidClosure(m->root);
  ASSERT_TRUE(ds->addObject(c));
  EXPECT_EQ(m->numBConstraints(), 1);
  Simulate(0.1);
  EXPECT_TRUE(ds->deleteObject(c));
  EXPECT_EQ(m->numBConstraints(), 0);
  const double z = m->root->x(2);
  Simulate(0.2);
  EXPECT_NEAR(m->root->x(2), z - 0.5 * kGravity * 0.04, 1e-6);
}

}  // namespace
