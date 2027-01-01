#include "dyno_fixture.h"

namespace {

// The parameter selects Featherstone's algorithm.
class ConstraintTest : public DynoTest,
                       public ::testing::WithParamInterface<bool> {
 protected:
  ConstraintTest() : algorithm_(GetParam(), GetParam()) {}

 private:
  ScopedAlgorithm algorithm_;
};

TEST_P(ConstraintTest, BallJointKeepsPointInPlace) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  AddGravity();
  SetTolerance(1e-7);
  link *l = m->root;
  const triple body_point = l->com + triple(0.3, 0.1, 0.2);
  const triple pivot = l->T(body_point);
  ASSERT_TRUE(ds->addObject(
      std::make_unique<ballJointConstraint>(l, body_point, pivot)));
  const double energy = KineticEnergy(m) + PotentialEnergy(m);
  Simulate(0.5);
  EXPECT_GT(abs(l->v), 0.1);
  ExpectNear(l->T(body_point), pivot, 1e-4);
  EXPECT_NEAR(KineticEnergy(m) + PotentialEnergy(m), energy,
              1e-3 * KineticEnergy(m));
}

TEST_P(ConstraintTest, BallJointBetweenBodiesConservesMomentum) {
  mechanism *a = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  mechanism *b = AddBlock(triple(0.2, 0.2, 0.2), triple(1, 0, 0),
                          mechanism::FREE_BASE, quaternion(), 2);
  SetTolerance(1e-7);
  const triple middle = 0.5 * (a->root->x + b->root->x);
  const triple pa = a->root->Tinv(middle), pb = b->root->Tinv(middle);
  ASSERT_TRUE(ds->addObject(
      std::make_unique<ballJointConstraint>(a->root, pa, b->root, pb)));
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

TEST_P(ConstraintTest, RigidClosureHoldsBody) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(1, 2, 3));
  AddGravity();
  const triple x = m->root->x;
  ASSERT_TRUE(ds->addObject(std::make_unique<rigidClosure>(m->root)));
  m->Minv = 99;  // all of its elements must be computed
  Simulate(0.5);
  ExpectNear(m->root->x, x, 1e-5);
  ExpectSameRotation(m->root->Q, quaternion(), 1e-5);
}

TEST_P(ConstraintTest, LimitStopsJoint) {
  mechanism *m = AddAssembly(MakeArm(1), mechanism::FIXED_BASE);
  joint *jt = m->getJoint(0);
  jt->max(0) = 0.5;
  ASSERT_TRUE(ds->addObject(std::make_unique<limitConstraint>(jt)));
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
TEST_P(ConstraintTest, LimitStopsJointsOfCoupledMechanisms) {
  for (bool limit_first : {true, false}) {
    SCOPED_TRACE(limit_first);
    joint *jt[2];
    for (joint *&j : jt) {
      j = AddAssembly(MakeArm(1), mechanism::FIXED_BASE)->getJoint(0);
    }
    std::unique_ptr<limitConstraint> limits[2];
    for (int i = 0; i < 2; i++) {
      jt[i]->max(0) = 0.5 + i;
      limits[i] = std::make_unique<limitConstraint>(jt[i]);
      if (limit_first) ASSERT_TRUE(ds->addObject(std::move(limits[i])));
    }
    ASSERT_TRUE(ds->addObject(
        std::make_unique<simpleJointConstraint>(jt[0], jt[1], 0, 0, 1)));
    for (auto &limit : limits) {
      if (!limit_first) ASSERT_TRUE(ds->addObject(std::move(limit)));
    }
    for (joint *j : jt) {
      j->vel(0) = 1;
      j->mech->updateSystemVelFromMech();
    }
    Simulate(1);
    for (joint *j : jt) EXPECT_NEAR(j->pos(0), 0.5, 5e-3);
  }
}

TEST_P(ConstraintTest, CoupledJointsMoveTogether) {
  mechanism *m = AddAssembly(MakeArm(2), mechanism::FIXED_BASE);
  SetTolerance(1e-7);
  ASSERT_TRUE(ds->addObject(std::make_unique<simpleJointConstraint>(
      m->getJoint(0), m->getJoint(1), 0, 0, 1)));
  vector torque = MakeVector({0.5, 0});
  ds->addObject(std::make_unique<dofInfluence>(m, &torque));
  Simulate(0.5);
  EXPECT_GT(fabs(m->getJoint(0)->pos(0)), 1e-3);
  EXPECT_NEAR(m->getJoint(0)->pos(0), m->getJoint(1)->pos(0), 1e-4);
}

// A joint with an inertia of I about its axis, and dry friction.
class StictionTest : public ConstraintTest {
 protected:
  // without gravity
  joint *AddJoint(double friction, double commanded) {
    std::unique_ptr<mechanism> owned =
        assembly::connectParts(MakeArm(1), mechanism::FIXED_BASE, SO_ERRORS);
    mechanism *m = owned.get();
    joint *jt = m->getJoint(0);
    jt->vtol(0) = 1e-3;
    jt->checkSignChanges = 1;
    // the equations only include friction that is there from the start
    jt->dryFriction(0) = friction;
    EXPECT_TRUE(ds->addMechanism(std::move(owned)));
    EXPECT_TRUE(addJointStiction(m));
    torque.resize(1);
    torque(0) = commanded;
    ds->addObject(std::make_unique<dofInfluence>(m, &torque));
    SetTolerance(1e-7);
    return jt;
  }
  vector torque;
};

TEST_P(StictionTest, HoldsJoint) {
  joint *jt = AddJoint(0.5, 0.49);
  Simulate(0.2);
  EXPECT_NEAR(jt->pos(0), 0, 1e-9);
  torque(0) = -0.49;
  Simulate(0.2);
  EXPECT_NEAR(jt->pos(0), 0, 1e-9);
}

TEST_P(StictionTest, SlipsAboveFriction) {
  for (int sign : {-1, 1}) {
    SCOPED_TRACE(sign);
    double pos[2];
    for (int stick = 0; stick < 2; stick++) {
      ds = std::make_unique<dynamicSystem>();
      // the same motion without friction, with the rest of the torque
      joint *jt = stick ? AddJoint(0.5, sign * 0.7) : AddJoint(0, sign * 0.2);
      Simulate(0.1);
      pos[stick] = jt->pos(0);
    }
    EXPECT_GT(sign * pos[0], 1e-3);
    EXPECT_NEAR(pos[1], pos[0], 1e-3 * fabs(pos[0]));
  }
}

TEST_P(StictionTest, StopsAndStaysStopped) {
  joint *jt = AddJoint(0.5, 0.3);
  jt->vel(0) = 0.2;
  jt->mech->updateSystemVelFromMech();
  Simulate(0.5);
  const double pos = jt->pos(0);
  EXPECT_GT(pos, 1e-4);
  const int steps = ds->getSolver()->numTotalSteps;
  Simulate(0.5);
  // the rest of the velocity, which is less than vtol, decays
  EXPECT_NEAR(jt->pos(0), pos, 1e-4);
  EXPECT_NEAR(jt->vel(0), 0, 1e-5);
  // it doesn't chatter
  EXPECT_LT(ds->getSolver()->numTotalSteps - steps, 200);
}

// Each joint of a hanging chain needs a different torque to stay as it is.
TEST_P(StictionTest, JointsStickOrSlipIndependently) {
  mechanism *m = AddAssembly(MakeArm(4), mechanism::FIXED_BASE,
                             AxisAngle(triple(1, 2, 3), 0.8));
  AddGravity();
  for (int i = 0; i < 4; i++) {
    m->getJoint(i)->dryFriction(0) = 4;
    m->getJoint(i)->vtol(0) = 1e-3;
  }
  ASSERT_TRUE(addJointStiction(m));
  Simulate(1e-4, 1e-4);
  int moving = 0;
  for (int i = 0; i < 4; i++) {
    const double acc = m->acc(i);
    if (fabs(acc) > 1e-2) moving++;
  }
  EXPECT_GT(moving, 0);
  EXPECT_LT(moving, 4);
}

// The limit and friction hold the same joint, but the limit also corrects the
// position.
TEST_P(StictionTest, JointRestsOnLimit) {
  joint *jt = AddJoint(0.5, 0.3);
  jt->max(0) = -1e-3;
  ASSERT_TRUE(ds->addObject(std::make_unique<limitConstraint>(jt)));
  Simulate(0.2);
  EXPECT_NEAR(jt->pos(0), 0, 2e-3);
  torque(0) = 2;
  Simulate(0.2);
  EXPECT_NEAR(jt->pos(0), 0, 2e-3);
  torque(0) = -2;
  Simulate(0.1);
  EXPECT_LT(jt->pos(0), -0.05);
}

// Friction has no effect during an impact.
TEST_P(StictionTest, DoesNotTransmitImpulse) {
  double vel[2];
  for (int stick = 0; stick < 2; stick++) {
    ds = std::make_unique<dynamicSystem>();
    mechanism *m = AddAssembly(MakeArm(3), mechanism::FIXED_BASE);
    for (int i = 0; i < 3; i++) m->getJoint(i)->vtol(0) = 1e-3;
    m->getJoint(2)->dryFriction(0) = stick ? 1e-3 : 0;
    ASSERT_TRUE(addJointStiction(m));
    joint *jt = m->getJoint(1);  // parallel to the next one
    jt->max(0) = 0.01;
    ASSERT_TRUE(ds->addObject(std::make_unique<limitConstraint>(jt)));
    jt->vel(0) = 1;
    m->updateSystemVelFromMech();
    Simulate(0.02, 0.001);
    vel[stick] = m->getJoint(2)->vel(0);
  }
  EXPECT_GT(fabs(vel[0]), 0.1);
  EXPECT_NEAR(vel[1], vel[0], 0.02 * fabs(vel[0]));
}

TEST_P(ConstraintTest, RemovedConstraintNoLongerActs) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  AddGravity();
  constraint *c = ds->addObject(std::make_unique<rigidClosure>(m->root));
  ASSERT_TRUE(c);
  EXPECT_EQ(m->numBConstraints(), 1);
  Simulate(0.1);
  EXPECT_TRUE(ds->deleteObject(c));
  EXPECT_EQ(m->numBConstraints(), 0);
  const double z = m->root->x(2);
  Simulate(0.2);
  EXPECT_NEAR(m->root->x(2), z - 0.5 * kGravity * 0.04, 1e-6);
}

// A swinging elbow with a block attached to its end.
TEST_P(ConstraintTest, RigidClosureConservesEnergy) {
  mechanism *arm = AddAssembly(MakeArm(1), mechanism::FIXED_BASE,
                               AxisAngle(triple(1, 0, 0), M_PI / 2));
  AddGravity();
  SetTolerance(1e-8);
  link *tip = arm->getLink(1);
  mechanism *block =
      AddBlock(triple(0.2, 0.2, 0.2), tip->x + triple(0.1, 0.3, 0.2),
               mechanism::FREE_BASE, quaternion(), 1000);
  ASSERT_TRUE(ds->addObject(std::make_unique<rigidClosure>(tip, block->root)));
  const triple offset = tip->Tinv(block->root->x);
  auto energy = [&] {
    return KineticEnergy(arm) + PotentialEnergy(arm) + KineticEnergy(block) +
           PotentialEnergy(block);
  };
  const double start = energy();
  Simulate(0.4, 0.002);
  EXPECT_GT(KineticEnergy(block), 1);
  EXPECT_NEAR(energy(), start, 1e-3 * KineticEnergy(block));
  ExpectNear(tip->T(offset), block->root->x, 1e-5);
}

// The robot that walks on a truss holds it 18 m from its center of mass.
TEST_P(ConstraintTest, RigidClosureHoldsFarFromCenterOfMass) {
  for (const bool lightFirst : {true, false}) {
    SCOPED_TRACE(lightFirst);
    mechanism *light = AddBlock(triple(0.1, 0.2, 0.3), triple(0, 0, 0),
                                mechanism::FREE_BASE, quaternion(), 1000);
    mechanism *heavy = AddBlock(triple(5, 5, 5), triple(-14, 2, 11),
                                mechanism::FREE_BASE, quaternion(), 1000);
    link *a = light->root, *b = heavy->root;
    ASSERT_TRUE(ds->addObject(lightFirst
                                  ? std::make_unique<rigidClosure>(a, b)
                                  : std::make_unique<rigidClosure>(b, a)));
    const triple offset = b->Tinv(a->x);
    ds->addObject(std::make_unique<genericInfluence>(
        [](genericInfluence *, void *body) {
          static_cast<link *>(body)->addForce(triple(30, -20, 10),
                                              triple(20, 30, -40));
          return 1;
        },
        a));
    Simulate(1);
    ExpectNear(b->T(offset), a->x, 1e-5);
    ExpectNear(computeOmega(b->Q, a->Q, 1), triple(0, 0, 0), 1e-5);
  }
}

// A constraint makes one mechanism the other one's child, so that the system's
// vectors grow. The velocities have to be right before the next step, too.
TEST_P(ConstraintTest, VelocitiesAfterMechanismsAreConnected) {
  mechanism *a = AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  mechanism *b = AddBlock(triple(1, 2, 1), triple(3, 0, 0));
  a->root->v = triple(1, 2, 3);
  b->root->v = triple(1, 2, 3);
  Simulate(0.1);
  const triple va = a->root->v;
  const triple vb = b->root->v;
  ASSERT_TRUE(ds->addObject(std::make_unique<rigidClosure>(a->root, b->root)));
  mechanism *top = a->parent ? b : a;
  EXPECT_TRUE(top->updateMechFromSystemVel());
  EXPECT_EQ(top->systemVel->size(), a->numDOFs + b->numDOFs);
  ExpectNear(a->root->v, va);
  ExpectNear(b->root->v, vb);
  EXPECT_GT(abs(vb), 1);
}

// Each connection makes the matrices of the system larger.
TEST_P(ConstraintTest, MechanismsAreConnectedOneByOne) {
  const triple v(1, 2, 3);
  std::vector<mechanism *> blocks;
  double mass = 0;
  for (int i = 0; i < 4; i++) {
    mechanism *m = AddBlock(triple(1, 1 + i, 1), triple(3 * i, 0, 0));
    m->root->v = v;
    blocks.push_back(m);
    mass += m->root->mass;
  }
  Simulate(0.1);
  for (int i = 1; i < 4; i++) {
    ASSERT_TRUE(ds->addObject(
        std::make_unique<rigidClosure>(blocks[0]->root, blocks[i]->root)));
    Simulate(0.1);
    mechanism *top = blocks[0]->parent ? blocks[0]->parent : blocks[0];
    EXPECT_EQ(top->systemDOFs, 6 * (i + 1));
    EXPECT_EQ(top->systemVel->size(), 6 * (i + 1));
    if (top->Ms) EXPECT_EQ(top->Ms->nrows(), 6 * (i + 1));
    for (const mechanism *m : blocks) ExpectNear(m->root->v, v, 1e-6);
  }
}

// A closure turns the links back if their orientations have drifted apart.
TEST_P(ConstraintTest, RigidClosureCorrectsRotation) {
  link *a = AddBlock(triple(1, 1, 1), triple(0, 0, 0))->root;
  link *b = AddBlock(triple(1, 2, 1), triple(3, 0, 0))->root;
  ASSERT_TRUE(ds->addObject(std::make_unique<rigidClosure>(a, b)));
  a->mech->setPoseFromJoints(AxisAngle(triple(1, 2, 3), 0.01), triple(0, 0, 0));
  EXPECT_NEAR(abs(computeOmega(b->Q, a->Q, 1)), 0.01, 1e-6);
  Simulate(5);
  EXPECT_LT(abs(computeOmega(b->Q, a->Q, 1)), 1e-3);
}

// The center of mass moves on a sphere while the block turns.
TEST_P(ConstraintTest, TautTetherIsPendulum) {
  mechanism *m = AddBlock(triple(0.2, 0.3, 0.2), triple(0, 0, 0));
  AddGravity();
  SetTolerance(1e-8);
  link *l = m->root;
  l->omega = triple(1, 2, 3);
  m->updateSystemVelFromMech();
  const triple body_point = l->com;
  const triple anchor = l->x + triple(0.8, 0.3, 0.1);
  auto *tether =
      ds->addObject(std::make_unique<tetherConstraint>(l, body_point, anchor));
  ASSERT_TRUE(tether);
  const double length = tether->length();
  EXPECT_NEAR(length, abs(triple(0.8, 0.3, 0.1)), 1e-9);
  const double energy = KineticEnergy(m) + PotentialEnergy(m);
  Simulate(0.4);
  EXPECT_GT(abs(l->v), 1);
  EXPECT_NEAR(abs(anchor - l->T(body_point)), length, 1e-5);
  EXPECT_NEAR(KineticEnergy(m) + PotentialEnergy(m), energy,
              1e-4 * KineticEnergy(m));
}

// The parameters: Featherstone's algorithm, and whether impulses are used.
class LooseTetherTest
    : public DynoTest,
      public ::testing::WithParamInterface<std::tuple<bool, bool>> {
 protected:
  LooseTetherTest()
      : algorithm_(std::get<0>(GetParam()), std::get<0>(GetParam())) {}

 private:
  ScopedAlgorithm algorithm_;
};

TEST_P(LooseTetherTest, StopsFall) {
  const bool impulses = std::get<1>(GetParam());
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(0, 0, 0));
  AddGravity();
  link *l = m->root;
  const double top = l->x(2);
  auto *tether =
      ds->addObject(std::make_unique<tetherConstraint>(l, l->com, l->x));
  ASSERT_TRUE(tether);
  tether->useImpulses = impulses;
  tether->setLength(0.5);
  Simulate(0.3);
  EXPECT_EQ(tether->active, 0);
  EXPECT_NEAR(l->x(2), top - 0.5 * kGravity * 0.09, 1e-6);
  Simulate(1.5);
  EXPECT_EQ(tether->active, 1);
  EXPECT_NEAR(l->x(2), top - 0.5, 3e-3);
  EXPECT_NEAR(l->v(2), 0, 0.01);
  const linkForceRecord *force = tether->getForces();
  EXPECT_NEAR(force->f(2), l->mass * kGravity, 0.02 * l->mass * kGravity);

  // it falls on if the tether is detached
  tether->setLength(-1);
  const double z = l->x(2);
  Simulate(0.2);
  EXPECT_NEAR(l->x(2), z - 0.5 * kGravity * 0.04, 3e-3);
}

INSTANTIATE_TEST_SUITE_P(
    , LooseTetherTest, ::testing::Combine(::testing::Bool(), ::testing::Bool()),
    [](const auto &info) {
      return std::string(std::get<0>(info.param) ? "Featherstone"
                                                 : "MassMatrix") +
             (std::get<1>(info.param) ? "Impulses" : "");
    });

// Joins the ends of an arm, so that its links form a loop.
class LoopTest : public ConstraintTest {
 protected:
  // The pose is regular if 'bent', and singular if the arm is straight.
  void MakeLoop(int joints, bool bent, double velocity,
                mechanism::baseMotionType base = mechanism::FIXED_BASE) {
    m_ = AddAssembly(MakeArm(joints), base);
    AddGravity();
    for (int i = 0; i < m_->numJoints(); i++) {
      if (bent) m_->getJoint(i)->pos(0) = 0.4 + 0.13 * i;
      m_->getJoint(i)->vel(0) = velocity;
    }
    m_->setPoseFromJoints(quaternion(), triple(0, 0, 0));
    m_->updateSystemVelFromMech();
    first_ = m_->getLink(0);
    last_ = m_->getLink(m_->numLinks() - 1);
    ASSERT_NE(first_, last_);
    offset_ = first_->Tinv(last_->x);
    ASSERT_TRUE(ds->addObject(std::make_unique<rigidClosure>(first_, last_)));
  }

  double Gap() const { return abs(first_->T(offset_) - last_->x); }

  mechanism *m_;
  link *first_, *last_;
  triple offset_;
};

TEST_P(LoopTest, ClosureHoldsJoint) {
  MakeLoop(1, true, 0);
  Simulate(0.5);
  EXPECT_NEAR(m_->getJoint(0)->pos(0), 0.4, 1e-9);
  EXPECT_LT(Gap(), 1e-9);
}

TEST_P(LoopTest, LoopConservesEnergy) {
  MakeLoop(9, true, 0);
  SetTolerance(1e-8);
  const double start = KineticEnergy(m_) + PotentialEnergy(m_);
  Simulate(0.4, 0.002);
  const double kinetic = KineticEnergy(m_);
  EXPECT_GT(kinetic, 1e-3);
  EXPECT_NEAR(kinetic + PotentialEnergy(m_), start, 1e-3 * kinetic);
  EXPECT_LT(Gap(), 1e-5);
}

// The initial velocities would open the loop.
TEST_P(LoopTest, SingularLoopOfFiveLinksStaysClosed) {
  MakeLoop(4, false, 0.5, mechanism::FREE_BASE);
  Simulate(0.3);
  EXPECT_LT(Gap(), 0.03);
}

TEST_P(LoopTest, SingularLoopOfEightLinksStaysClosed) {
  MakeLoop(7, false, 0.5);
  Simulate(0.3);
  EXPECT_LT(Gap(), 0.03);
}

TEST_P(LoopTest, SingularLoopOfTenLinksStaysClosed) {
  MakeLoop(9, false, 0);
  Simulate(0.3);
  EXPECT_LT(Gap(), 1e-3);
}

INSTANTIATE_TEST_SUITE_P(Algorithms, LoopTest, ::testing::Bool());

TEST_P(ConstraintTest, StepReportsMotionThatIsNotFinite) {
  mechanism *m = AddBlock(triple(0.2, 0.2, 0.2), triple(1, 2, 3));
  Simulate(0.1);
  const triple x = m->root->x;
  const double time = ds->currentTime();
  ds->addObject(std::make_unique<uniformField>(triple(0, 0, NAN)));
  int error = 0;
  ds->stepForward(0.1, &error);
  EXPECT_EQ(error, dynamicSystem::STEP_STUCK);
  EXPECT_DOUBLE_EQ(ds->currentTime(), time);
  ExpectNear(m->root->x, x, 1e-12);
}

// Both algorithms must find the same accelerations. The joints and bodies move,
// so that all terms that depend on velocities matter.
class AgreementTest : public DynoTest {
 protected:
  // An arm on a base that can move, whose first joint slides if 'slide' is set.
  mechanism *AddMovingArm(
      const triple &position, bool slide = false,
      mechanism::baseMotionType base = mechanism::FREE_BASE) {
    std::unique_ptr<assembly> as =
        slide ? std::make_unique<assembly>() : MakeArm(3);
    if (slide) {
      part *p1 =
          as->addPart(createBlockPart(triple(0.1, 0.2, 0.5), 1000, G_BLUE1));
      part *p2 =
          as->addPart(createBlockPart(triple(0.1, 0.1, 0.3), 1000, G_BLUE2));
      int error = 0;
      joint::create(p1->getConnector(0), p2->getConnector(1), 0,
                    joint::PRISMATIC, error, NULL);
      EXPECT_FALSE(error);
      as->root = p1;
    }
    std::unique_ptr<mechanism> owned =
        assembly::connectParts(std::move(as), base, SO_ERRORS);
    mechanism *m = owned.get();
    for (int i = 0; i < m->numJoints(); i++) {
      // must be known when the equations are created
      if (m->getJoint(i)->dim() > 0) m->getJoint(i)->inertia(0) = 0.1 * (i + 1);
    }
    EXPECT_TRUE(ds->addMechanism(std::move(owned)));
    for (int i = 0; i < m->numJoints(); i++) {
      if (m->getJoint(i)->dim() == 0) continue;
      m->getJoint(i)->pos(0) = 0.3 + 0.2 * i;
      m->getJoint(i)->vel(0) = 1 - 0.7 * i;
    }
    m->setPoseFromJoints(AxisAngle(triple(1, 2, 3), 0.7), position);
    if (base == mechanism::FREE_BASE) {
      m->root->v = triple(0.1, -0.2, 0.3);
      m->root->omega = triple(0.5, 1, -0.7);
    } else if (base == mechanism::PLANAR_BASE) {
      m->root->v = triple(0.1, -0.2, 0);
      m->root->omega = triple(0, 0, -0.7);
    }
    m->updateSystemVelFromMech();
    m->setDynamicValues();
    return m;
  }

  static link *Tip(mechanism *m) { return m->getLink(m->numLinks() - 1); }

  // add(m1, m2) adds the constraints to a new system with two arms.
  template <class Add>
  void Compare(Add add, bool slide = false) {
    for (auto base : {mechanism::FREE_BASE, mechanism::FIXED_BASE,
                      mechanism::PLANAR_BASE}) {
      SCOPED_TRACE(base);  // a mechanism::baseMotionType
      CompareWithBase(add, slide, base);
    }
  }

  template <class Add>
  void CompareWithBase(Add add, bool slide, mechanism::baseMotionType base) {
    std::vector<double> acc[2];
    for (bool featherstone : {false, true}) {
      ScopedAlgorithm algorithm(featherstone, featherstone);
      ds = std::make_unique<dynamicSystem>();
      mechanism *m[2] = {AddMovingArm(triple(0, 0, 1), slide, base),
                         AddMovingArm(triple(2, 0, 1), slide, base)};
      AddGravity();
      add(m[0], m[1]);
      std::vector<double> before, after;
      auto get = [&](std::vector<double> *v) {
        for (mechanism *mech : m) {
          for (int i = 0; i < mech->numLinks(); i++) {
            for (int j = 0; j < 3; j++) {
              v->push_back(mech->getLink(i)->v(j));
              v->push_back(mech->getLink(i)->omega(j));
            }
          }
        }
      };
      get(&before);
      const double dt = 1e-6;
      ds->stepForward(dt);
      get(&after);
      for (size_t i = 0; i < before.size(); i++) {
        acc[featherstone].push_back((after[i] - before[i]) / dt);
      }
    }
    double largest = 0;
    for (double a : acc[0]) largest = std::max(largest, fabs(a));
    for (size_t i = 0; i < acc[0].size(); i++) {
      EXPECT_NEAR(acc[0][i], acc[1][i], 1e-4 * largest) << i;
    }
  }
};

TEST_F(AgreementTest, NoConstraints) {
  Compare([](mechanism *, mechanism *) {});
  Compare([](mechanism *, mechanism *) {}, true);
}

TEST_F(AgreementTest, BallJoint) {
  const triple p(0.05, 0.02, 0.1);
  Compare([&](mechanism *a, mechanism *) {
    ds->addObject(
        std::make_unique<ballJointConstraint>(Tip(a), p, Tip(a)->T(p)));
  });
  Compare([&](mechanism *a, mechanism *b) {
    ds->addObject(std::make_unique<ballJointConstraint>(
        Tip(a), p, Tip(b), Tip(b)->Tinv(Tip(a)->T(p))));
  });
}

TEST_F(AgreementTest, PlanarPin) {
  const triple p(0.05, 0.02, 0.1), n(1, 2, 3);
  Compare([&](mechanism *a, mechanism *) {
    ds->addObject(
        std::make_unique<planarPinConstraint>(Tip(a), p, Tip(a)->T(p), n));
  });
  Compare([&](mechanism *a, mechanism *b) {
    ds->addObject(std::make_unique<planarPinConstraint>(
        Tip(a), p, Tip(b), Tip(b)->Tinv(Tip(a)->T(p)), n));
  });
}

TEST_F(AgreementTest, Tether) {
  const triple p(0.05, 0.02, 0.1), anchor(1, 2, 3);
  Compare([&](mechanism *a, mechanism *) {
    ds->addObject(std::make_unique<tetherConstraint>(Tip(a), p, anchor));
  });
  // on a reel: a joint of the same arm
  Compare([&](mechanism *a, mechanism *) {
    ds->addObject(std::make_unique<tetherConstraint>(
        Tip(a), p, anchor, a->getJoint(a->numJoints() - 1), 0.2));
  });
  // or one of the other one
  Compare([&](mechanism *a, mechanism *b) {
    ds->addObject(std::make_unique<tetherConstraint>(Tip(a), p, anchor,
                                                     b->getJoint(0), 0.2));
  });
}

TEST_F(AgreementTest, RigidClosure) {
  Compare([&](mechanism *a, mechanism *) {
    ds->addObject(std::make_unique<rigidClosure>(Tip(a)));
  });
  Compare([&](mechanism *a, mechanism *b) {
    ds->addObject(std::make_unique<rigidClosure>(Tip(a), Tip(b)));
  });
}

TEST_F(AgreementTest, JointConstraints) {
  for (bool slide : {false, true}) {
    SCOPED_TRACE(slide);
    for (int sense : {-1, 1}) {
      Compare(
          [&](mechanism *a, mechanism *b) {
            ds->addObject(std::make_unique<simpleJointConstraint>(
                a->getJoint(0), b->getJoint(0), 0, 0, sense));
          },
          slide);
    }
    Compare(
        [&](mechanism *a, mechanism *) {
          joint *jt = a->getJoint(0);
          jt->vel(0) = 0;
          a->updateSystemVelFromMech();
          a->setDynamicValues();
          ds->addObject(std::make_unique<jointStictionConstraint>(jt, 1e6));
        },
        slide);
    Compare(
        [&](mechanism *a, mechanism *) {
          joint *jt = a->getJoint(0);
          jt->max(0) = jt->pos(0);
          jt->min(0) = jt->pos(0) - 1;
          ds->addObject(std::make_unique<limitConstraint>(jt));
        },
        slide);
  }
}

TEST_F(AgreementTest, Contacts) {
  const triple p(0.05, 0.02, 0.1);
  auto add = [&](std::unique_ptr<contactConstraint> c) {
    c->active = 1;
    ASSERT_TRUE(ds->addObject(std::move(c)));
  };
  // The first normal separates the links, the second one pushes them together.
  for (const triple &n : {triple(1, 2, 3), triple(-1, -2, -3)}) {
    SCOPED_TRACE(n(0));
    Compare([&](mechanism *a, mechanism *) {
      add(std::make_unique<contactConstraint>(Tip(a), p, Tip(a)->T(p), n,
                                              1e-3));
    });
    Compare([&](mechanism *a, mechanism *b) {
      add(std::make_unique<contactConstraint>(
          Tip(a), Tip(b), p, Tip(b)->Tinv(Tip(a)->T(p)), n, 1e-3));
    });
    for (double mu : {0.2, 0.8}) {
      SCOPED_TRACE(mu);
      Compare([&](mechanism *a, mechanism *) {
        auto c =
            std::make_unique<frictionContact>(Tip(a), p, Tip(a)->T(p), n, 1e-3);
        c->muS = c->muD = mu;
        add(std::move(c));
      });
      Compare([&](mechanism *a, mechanism *b) {
        auto c = std::make_unique<frictionContact>(
            Tip(a), Tip(b), p, Tip(b)->Tinv(Tip(a)->T(p)), n, 1e-3);
        c->muS = c->muD = mu;
        add(std::move(c));
      });
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Algorithms, StictionTest, ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool> &info) {
                           return info.param ? "Featherstone" : "Matrix";
                         });
INSTANTIATE_TEST_SUITE_P(Algorithms, ConstraintTest, ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool> &info) {
                           return info.param ? "Featherstone" : "MassMatrix";
                         });

}  // namespace
