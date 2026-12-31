#include "d2k_fixture.h"

#include <collision.h>
#include <dynoAux.h>
#include <globals.h>
#include <sensors.h>
#include <svd.h>

#include <algorithm>

namespace {

// Runs each test with several of the configurations used by the demos, which
// cover most of the modules.
class ConfigurationTest : public D2kTest,
                          public ::testing::WithParamInterface<const char *> {
 protected:
  void SetUp() override {
    cfg = ReadConfiguration(DataFile(std::string(GetParam()) + ".cfg.hjson"));
    ASSERT_NE(cfg, nullptr);
  }
  void Init() {
    ds = std::make_unique<dynamicSystem>();
    ASSERT_TRUE(cfg->init(ds.get()));
  }
  std::unique_ptr<dynamicSystem> ds;
  std::unique_ptr<configuration> cfg;  // removes its mechanism from ds
};

INSTANTIATE_TEST_SUITE_P(, ConfigurationTest,
                         ::testing::Values("dyn4", "file", "file2", "hex2",
                                           "hex3", "hex4", "hopper", "manip",
                                           "moonPatrol", "ramp-Rover", "rocker",
                                           "rocker2", "rockerBogie",
                                           "rockerBogie2"),
                         [](const auto &info) {
                           std::string name = info.param;
                           std::replace(name.begin(), name.end(), '-', '_');
                           return name;
                         });

TEST_P(ConfigurationTest, WrittenConfigurationIsEqual) {
  const std::string name =
      ::testing::TempDir() + "d2k_cfg_" + GetParam() + ".cfg.hjson";
  EXPECT_TRUE(writeCfg(cfg.get(), name.c_str()));
  auto read = ReadConfiguration(name);
  remove(name.c_str());
  ASSERT_NE(read, nullptr);
  EXPECT_TRUE(*read == *cfg);
}

TEST_P(ConfigurationTest, CopyIsEqualUntilChanged) {
  configuration copy(*cfg);
  EXPECT_TRUE(copy == *cfg);
  module *m = copy.getPrototype(0);
  ASSERT_GT(isize(m->params), 0);
  m->getParam(0)->ival++;
  EXPECT_TRUE(copy != *cfg);
}

TEST_P(ConfigurationTest, MechanismIsConsistent) {
  Init();
  EXPECT_TRUE(cfg->mech->checkGraphConsistency());
  EXPECT_EQ(cfg->numDOFs, cfg->mech->numDOFs);
  double mass = 0;
  triple sum(0, 0, 0);
  for (int i = 0; i < cfg->numLinks(); i++) {
    const link *l = cfg->getLink(i);
    EXPECT_GE(l->mass, 0);
    mass += l->mass;
    sum += l->mass * l->x;
  }
  EXPECT_NEAR(cfg->computeMass(), mass, 1e-9 * mass);
  double m;
  triple center;
  cfg->computeCG(m, center);
  EXPECT_NEAR(m, mass, 1e-9 * mass);
  ExpectNear(center, sum / mass, 1e-9);
}

TEST_P(ConfigurationTest, ChainsContainEachJointOnce) {
  Init();
  std::vector<joint *> joints;
  for (int i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);
    for (int j = 0; j < c->numJoints(); j++) {
      EXPECT_FALSE(contains(joints, c->getJoint(j)));
      joints.push_back(c->getJoint(j));
    }
    for (int j = 0; j < c->numChildren(); j++) {
      EXPECT_EQ(c->getChild(j)->parent, c);
    }
  }
  EXPECT_LE(isize(joints), cfg->numJoints());
}

// The rows for the end points must predict how these move with the joints.
TEST_P(ConfigurationTest, JacobianMatchesFiniteDifferences) {
  const double h = 1e-6;
  Init();
  for (int e = 0; e < cfg->numEndPoints(); e++) {
    endPointRec *end = cfg->getEndPoint(e);
    serialChain *c = end->c;
    for (int k = 0; k < c->numJoints(); k++) {
      joint *jt = c->getJoint(k);
      if (jt->type != joint::REVOLUTE && jt->type != joint::PRISMATIC) continue;
      const double pos = jt->pos(0);
      cfg->updatePose();
      matrix j(6, jt->dim());
      j = 0;
      ASSERT_TRUE(jt->computeJacobian(end->xworld, j, 0, 0));
      jt->pos(0) = pos + h;
      cfg->updatePose();
      const triple after = end->xworld;
      jt->pos(0) = pos - h;
      cfg->updatePose();
      const triple v(j(0, 0), j(1, 0), j(2, 0));
      ExpectNear((after - end->xworld) / (2 * h), v, 1e-7);
      jt->pos(0) = pos;
    }
  }
}

// Moves each degree of freedom of the state, and compares the motion of the end
// points with the column of the Jacobian for it.
void ExpectJacobianMatchesState(configuration *cfg) {
  const double h = 1e-6;
  mechanism *mech = cfg->mech;
  cfg->updatePose();
  cfg->computeJacobian();
  const matrix J = *cfg->J;
  vector state;
  mech->getState(state);
  // the position has more elements than there are degrees of freedom if the
  // base has a quaternion
  const int base = mech->stateSize - (mech->numDOFs - mech->rootDOFs);
  for (int k = 0; k < mech->numDOFs - mech->rootDOFs; k++) {
    std::vector<triple> x[2];
    for (int side = 0; side < 2; side++) {
      vector moved = state;
      moved(base + k) += side ? h : -h;
      mech->setState(moved);
      cfg->updatePose();
      for (int e = 0; e < cfg->numEndPoints(); e++) {
        x[side].push_back(cfg->getEndPoint(e)->xworld);
      }
    }
    for (int e = 0; e < cfg->numEndPoints(); e++) {
      const int col = mech->rootDOFs + k;
      const triple v(J(6 * e, col), J(6 * e + 1, col), J(6 * e + 2, col));
      SCOPED_TRACE("joint " + std::to_string(k));
      ExpectNear((x[1][e] - x[0][e]) / (2 * h), v, 1e-7);
    }
  }
  mech->setState(state);
}

TEST_P(ConfigurationTest, JacobianMatchesState) {
  Init();
  ExpectJacobianMatchesState(cfg.get());
}

TEST_F(D2kTest, JointsHaveNoFrictionIfTurnedOff) {
  for (const int friction : {1, 0}) {
    addDynamicJointFriction = friction;
    auto cfg = ReadConfiguration(DataFile("manip.cfg.hjson"));
    dynamicSystem ds;
    const bool ok = cfg && cfg->init(&ds);
    addDynamicJointFriction = 1;
    ASSERT_TRUE(ok);
    double sum = 0;
    for (int i = 0; i < cfg->numJoints(); i++) {
      sum += cfg->getJoint(i)->dryFriction(0);
      sum += cfg->getJoint(i)->viscousFriction(0);
    }
    EXPECT_EQ(sum > 0, friction == 1);
    cfg.reset();
  }
}

// The root of a virtualBase isn't the first part, which reverses the joints
// between them.
TEST_F(D2kTest, JacobianMatchesStateWithVirtualBase) {
  auto cfg = ReadConfiguration(D2K_TWO_HANDED);
  ASSERT_NE(cfg, nullptr);
  dynamicSystem ds;
  ASSERT_TRUE(cfg->init(&ds));
  ASSERT_EQ(cfg->numEndPoints(), 2);
  EXPECT_EQ(cfg->getEndPoint(0)->l, cfg->mech->root);
  ExpectJacobianMatchesState(cfg.get());
  cfg.reset();
}

TEST_P(ConfigurationTest, GravityTorquesHoldArm) {
  Init();
  const triple gravity(0, 0, -9.8);
  if (cfg->mech->baseType != mechanism::FIXED_BASE || cfg->numChains() != 1) {
    GTEST_SKIP() << "not a simple arm";
  }
  cfg->computeTorques(gravity);
  // the potential energy changes by the work of the torques
  const double h = 1e-5;
  for (int k = 0; k < cfg->mech->numJoints(); k++) {
    joint *jt = cfg->mech->getJoint(k);
    const double pos = jt->pos(0);
    double energy[2], m;
    triple center;
    const double torque = jt->torque(0);
    for (int side = 0; side < 2; side++) {
      jt->pos(0) = pos + (side ? h : -h);
      cfg->updatePose();
      cfg->computeCG(m, center);
      energy[side] = -m * (gravity * center);
    }
    jt->pos(0) = pos;
    cfg->updatePose();
    EXPECT_NEAR(torque, (energy[1] - energy[0]) / (2 * h),
                1e-4 * (1 + fabs(torque)));
  }
}

TEST_F(D2kTest, InclinometerMeasuresTilt) {
  dynamicSystem ds;
  auto as = std::make_unique<assembly>();
  part *p = as->addPart(createBlockPart(triple(1, 1, 1), 1, G_BLUE1));
  as->root = p;
  std::unique_ptr<mechanism> owned =
      assembly::connectParts(std::move(as), mechanism::FREE_BASE, SO_ERRORS);
  mechanism *m = owned.get();
  m->setPoseFromJoints();
  ds.addMechanism(std::move(owned));
  configuration cfg;
  inclinometer sensor(&cfg, NULL, m->root);
  sensor.setVectors(triple(0, 1, 0), triple(1, 0, 0), triple(0, 0, -1));
  int violated;
  EXPECT_TRUE(sensor.update(violated));
  EXPECT_NEAR(sensor.theta1, 0, 1e-12);
  EXPECT_NEAR(sensor.theta2, 0, 1e-12);

  const double angle = 0.3;
  m->root->Q = quaternion(cos(angle / 2), sin(angle / 2) * triple(1, 0, 0));
  m->setPoseFromJoints();
  EXPECT_TRUE(sensor.update(violated));
  EXPECT_NEAR(fabs(sensor.theta1) + fabs(sensor.theta2), angle, 1e-9);
}

TEST(ParamTest, IntegersCoverRange) {
  param p;
  p.constFlag = VAR;
  p.min = -1;
  p.max = 2;
  p.bits = 4;
  for (unsigned long i = 0; i < 16; i++) {
    p.ival = i;
    EXPECT_NEAR(p.computeVal(), -1 + 0.2 * i, 1e-12);
    EXPECT_EQ(p.computeIval(), static_cast<int>(i));
  }
  p.val = 5;
  EXPECT_EQ(p.computeIval(), 15);
  EXPECT_EQ(p.val, 2);
  p.val = -5;
  EXPECT_EQ(p.computeIval(), 0);
  for (int i = 0; i < 100; i++) {
    p.randomize();
    EXPECT_LT(p.ival, 16u);
    EXPECT_GE(p.val, p.min);
    EXPECT_LE(p.val, p.max);
  }
}

}  // namespace
