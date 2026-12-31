#include "d2k_fixture.h"

#include <payload.h>

#include <tuple>

namespace {

class PayloadTest : public D2kTest {
 protected:
  void SetUp() override {
    pl.verboseLevel = SO_ERRORS;
    ASSERT_TRUE(pl.initFromFile("p/ss/ssPayload"));
    // the test isn't conclusive without an offset
    ASSERT_GT(abs(pl.l->com), 0.01);
  }

  // The world-space pose of the connector.
  void ExpectConnectorAt(const triple &x, const quaternion &q) {
    const tmatrix &frame = pl.getConnector(0)->frame;
    ExpectNear(pl.l->T(triple(frame(0, 3), frame(1, 3), frame(2, 3))), x,
               1e-12);
    for (const triple &dir : {triple(1, 0, 0), triple(0, 1, 0)}) {
      ExpectNear(pl.l->Q * frame.transformDirection(dir) * (~pl.l->Q),
                 q * dir * (~q), 1e-12);
    }
  }

  payload pl;
};

TEST_F(PayloadTest, ConnectorStaysAtTool) {
  triple x(1, 2, 3);
  quaternion q(cos(0.4), sin(0.4) * triple(0, 0, 1));
  ASSERT_TRUE(pl.alignConnectorToPose(x, q, 0));
  ExpectConnectorAt(x, q);

  // also if the tool turns a lot at once
  x = triple(-1, 0.5, 2);
  q = quaternion(cos(1.2), sin(1.2) * triple(1, 0, 0));
  pl.updatePose(x, q);
  ExpectConnectorAt(x, q);
}

// Applies the torques for certain accelerations when all other forces are
// known.
class AccelerationInfluence : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS(AccelerationInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  int apply() override {
    mechanism *m = cfg->mech;
    matrix M;
    vector V;
    m->getDynamicEquations(&M, &V);
    const int retval = cfg->addPayloadDynamics(M, V);
    m->T += M * acc + V;
    return retval;
  }

  configuration *cfg = nullptr;
  vector acc;
};
DEFINE_CLASS_ID(AccelerationInfluence);

// Checks the equations of motion of a robot that holds a payload in its first
// or second hand, for a base that can move, with both dynamics algorithms.
class HeldPayloadTest
    : public D2kTest,
      public ::testing::WithParamInterface<std::tuple<int, bool>> {
 protected:
  void SetUp() override {
    D2kTest::SetUp();
    useFeatherstone = useFeatherstoneConstraints = std::get<1>(GetParam());
  }
  void TearDown() override {
    useFeatherstone = useFeatherstoneConstraints = 0;
    D2kTest::TearDown();
  }
};

TEST_P(HeldPayloadTest, EquationsOfMotionIncludeIt) {
  auto cfg = ReadConfiguration(D2K_TWO_HANDED);
  ASSERT_NE(cfg, nullptr);
  dynamicSystem ds;
  ASSERT_TRUE(cfg->init(&ds));
  ds.setMode(dynamicSystem::DYNAMIC);
  mechanism *m = cfg->mech;

  auto pl = std::make_unique<payload>();
  ASSERT_TRUE(pl->initFromFile("p/ss/ssPayload"));
  pl->l->mass = 50;
  pl->l->Ibody.makeIdentity();
  pl->l->Ibody(1, 1) = 3;
  pl->l->IbodyInv.makeIdentity();
  pl->l->IbodyInv(1, 1) = 1.0 / 3;
  ASSERT_TRUE(ds.addMechanism(std::move(pl->ownedMech)));
  ASSERT_TRUE(ds.addObject(std::make_unique<uniformField>(triple(1, 2, -9.8))));

  const int n = m->numDOFs;
  for (int i = 0; i < n; i++) {
    cfg->pos(i) = 0.3 + 0.1 * i;
    cfg->vel(i) = 0.5 - 0.17 * i;
  }
  cfg->updateMechFromState();
  cfg->updatePose();
  const int hand = std::get<0>(GetParam());
  endPointRec *pt = cfg->getEndPoint(hand);
  ASSERT_TRUE(pl->alignConnectorToPose(pt->xworld, pt->qworld, 0));
  // it moves along with the hand
  cfg->computeJacobian();
  const vector tip_vel = (*cfg->J) * cfg->vel;
  const int row = 6 * hand;
  const triple v(tip_vel(row), tip_vel(row + 1), tip_vel(row + 2));
  pl->l->omega = triple(tip_vel(row + 3), tip_vel(row + 4), tip_vel(row + 5));
  pl->l->v = v + (pl->l->omega ^ (pl->l->x - pt->xworld));
  ASSERT_TRUE(cfg->setPayload(pt, pl.get()));
  ASSERT_TRUE(pt->plConstraint);
  m->updateSystemVelFromMech();
  pl->m->updateSystemVelFromMech();

  auto influence = std::make_unique<AccelerationInfluence>();
  influence->cfg = cfg.get();
  influence->acc.resize(n);
  for (int i = 0; i < n; i++) influence->acc(i) = 0.8 - 0.21 * i;
  const vector acc = influence->acc;
  ASSERT_TRUE(ds.addObject(std::move(influence)));

  // no other forces
  for (int i = 0; i < m->numJoints(); i++) {
    m->getJoint(i)->dryFriction = 0;
    m->getJoint(i)->viscousFriction = 0;
    m->getJoint(i)->min(0) = -10;
    m->getJoint(i)->max(0) = 10;
  }
  for (int i = 0; i < ds.numObjects(); i++) {
    if (IS_OF_TYPE(ds.getObject(i), dynoLimiter, 1))
      ds.getObject(i)->active = 0;
  }
  const vector vel = cfg->vel;
  const double dt = 1e-5;
  ds.stepForward(dt);
  cfg->updateStateFromMech();
  for (int i = 0; i < n; i++) {
    EXPECT_NEAR((cfg->vel(i) - vel(i)) / dt, acc(i), 1e-3) << i;
  }
  cfg.reset();
}

INSTANTIATE_TEST_SUITE_P(Hands, HeldPayloadTest,
                         ::testing::Combine(::testing::Values(0, 1),
                                            ::testing::Bool()));

}  // namespace
