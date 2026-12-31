#include "dyno_fixture.h"

namespace {

using MechanismTest = DynoTest;

void SetPositions(mechanism *m, double scale = 1) {
  for (int i = 0; i < m->numJoints(); i++) {
    m->getJoint(i)->pos(0) = scale * (0.3 + 0.2 * i);
  }
}

TEST_F(MechanismTest, FixedConnectionsMergePartsIntoLinks) {
  // Each elbow has two parts, and consecutive elbows are connected rigidly.
  mechanism *m = AddAssembly(MakeArm(3), mechanism::FIXED_BASE);
  EXPECT_EQ(m->numJoints(), 3);
  EXPECT_EQ(m->numLinks(), 4);
  EXPECT_EQ(m->numDOFs, 3);
  EXPECT_TRUE(m->checkGraphConsistency());
}

TEST_F(MechanismTest, JointPositionMovesChildLink) {
  mechanism *m = AddAssembly(MakeArm(1), mechanism::FIXED_BASE);
  joint *jt = m->getJoint(0);
  const triple before = m->getLink(1)->x, origin = jt->origin;
  const matrix r(AxisAngle(jt->axis[0], 0.4));
  jt->pos(0) = 0.4;
  m->setPoseFromJoints();
  ExpectNear(m->getLink(1)->x, r * (before - origin) + origin, 1e-12);
}

TEST_F(MechanismTest, StateRoundTrip) {
  for (auto base :
       {mechanism::FIXED_BASE, mechanism::PLANAR_BASE, mechanism::FREE_BASE}) {
    SCOPED_TRACE(base);
    mechanism *m = AddAssembly(
        MakeArm(3), base, AxisAngle(triple(0, 0, 1), 0.5), triple(1, 2, 0));
    SetPositions(m);
    m->setPoseFromJoints();
    vector state(m->stateSize), other(m->stateSize);
    // moves a planar base into the plane
    EXPECT_TRUE(m->getState(state));
    m->setPoseFromJoints();
    EXPECT_TRUE(m->getState(state));
    const link *tip = m->getLink(m->numLinks() - 1);
    const triple x = tip->x;
    const quaternion q = tip->Q;

    SetPositions(m, -1);
    if (base != mechanism::FIXED_BASE) {
      m->root->Q = AxisAngle(triple(0, 0, 1), -1.5);
    }
    m->setPoseFromJoints();
    EXPECT_GT(abs(tip->x - x), 0.01);

    EXPECT_TRUE(m->setState(state));
    ExpectNear(tip->x, x);
    ExpectSameRotation(tip->Q, q);
    EXPECT_TRUE(m->getState(other));
    ExpectNear(other, state);
  }
}

// Compares the columns of the jacobian to the motion of a point on the tip.
TEST_F(MechanismTest, JacobianMatchesFiniteDifferences) {
  const double h = 1e-6;
  mechanism *m = AddAssembly(MakeArm(3), mechanism::FIXED_BASE,
                             AxisAngle(triple(1, 2, 3), 0.8));
  SetPositions(m);
  m->setPoseFromJoints();
  link *tip = m->getLink(m->numLinks() - 1);
  const triple body_point(0.1, 0.2, 0.3), point = tip->T(body_point);
  for (int i = 0; i < m->numJoints(); i++) {
    joint *jt = m->getJoint(i);
    matrix j(6, 1);
    j = 0;
    EXPECT_TRUE(jt->computeJacobian(point, j, 0, 0));
    const double pos = jt->pos(0);
    jt->pos(0) = pos + h;
    m->setPoseFromJoints();
    const triple after = tip->T(body_point);
    jt->pos(0) = pos - h;
    m->setPoseFromJoints();
    ExpectNear(triple(j(0, 0), j(1, 0), j(2, 0)),
               (after - tip->T(body_point)) / (2 * h), 1e-8);
    jt->pos(0) = pos;
    m->setPoseFromJoints();
  }
}

// Compares the columns for the base to the velocity of a point of the root.
TEST_F(MechanismTest, BaseJacobianMatchesVelocity) {
  for (const auto base : {mechanism::PLANAR_BASE, mechanism::FREE_BASE}) {
    SCOPED_TRACE(base);
    const bool planar = base == mechanism::PLANAR_BASE;
    mechanism *m = AddBlock(triple(1, 1, 1), triple(1, 2, 0), base);
    link *l = m->root;
    l->v = triple(0.3, -0.5, planar ? 0 : 0.7);
    l->omega = planar ? triple(0, 0, 1.3) : triple(0.4, 0.9, -1.3);
    const vector vel = planar ? MakeVector({0.3, -0.5, 1.3})
                              : MakeVector({0.3, -0.5, 0.7, 0.4, 0.9, -1.3});
    matrix j(6, m->numDOFs);
    j = 0;
    const triple point = l->x + triple(0.2, 0.5, 0.8);
    ASSERT_TRUE(m->computeBaseJacobian(point, j, 0, 0));
    const vector v = j * vel;
    ExpectNear(triple(v(0), v(1), v(2)), l->v + (l->omega ^ (point - l->x)));
    ExpectNear(triple(v(3), v(4), v(5)), l->omega);
  }
}

TEST_F(MechanismTest, LinkTransformsAreInverses) {
  mechanism *m = AddBlock(triple(1, 1, 1), triple(1, 2, 3),
                          mechanism::FREE_BASE, AxisAngle(triple(1, 1, 0), 1));
  link *l = m->root;
  const triple p(0.1, 0.2, 0.3);
  ExpectNear(l->Tinv(l->T(p)), p);
  ExpectNear(l->TdirInv(l->Tdir(p)), p);
  EXPECT_NEAR(abs(l->Tdir(p)), abs(p), 1e-12);
}

TEST_F(MechanismTest, SystemCountsDofsOfAllMechanisms) {
  mechanism *a = AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  mechanism *b = AddAssembly(MakeArm(2), mechanism::FIXED_BASE);
  EXPECT_EQ(ds->numMechs(), 2);
  EXPECT_EQ(ds->numDOFs, a->numDOFs + b->numDOFs);
  EXPECT_TRUE(ds->removeMechanism(a));
  EXPECT_EQ(ds->numMechs(), 1);
  EXPECT_EQ(ds->getMech(0), b);
  EXPECT_EQ(ds->numDOFs, b->numDOFs);
}

}  // namespace
