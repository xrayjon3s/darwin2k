#include "dyno_fixture.h"

namespace {

using SystemTest = DynoTest;

struct Calls {
  std::vector<double> times;
  size_t limit = 1000;
};

int RecordTime(void *data, dynoTimer *timer, double t,
               dynoTimer::timerAction &action) {
  Calls *calls = (Calls *)data;
  calls->times.push_back(t);
  action = calls->times.size() < calls->limit ? dynoTimer::CONTINUE
                                              : dynoTimer::DELETE;
  return timer->reschedule();
}

TEST_F(SystemTest, TimersFirePeriodically) {
  AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  Calls calls, few_calls;
  few_calls.limit = 3;
  ds->addObject(std::make_unique<dynoTimer>(RecordTime, 0.1, &calls));
  ds->addObject(std::make_unique<dynoTimer>(RecordTime, 0.05, &few_calls));
  Simulate(0.95);
  ASSERT_EQ(calls.times.size(), 10u);
  for (int i = 0; i < 10; i++) EXPECT_NEAR(calls.times[i], 0.1 * i, 2.1e-3);
  EXPECT_EQ(few_calls.times.size(), 3u);
}

TEST_F(SystemTest, AdvancedTimePutsOffTimers) {
  AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  Calls calls;
  ds->addObject(std::make_unique<dynoTimer>(RecordTime, 0.1, &calls));
  Simulate(0.25);
  ds->advanceTime(5);
  EXPECT_NEAR(ds->currentTime(), 5.25, 1e-9);
  EXPECT_EQ(calls.times.size(), 3u);
  Simulate(0.1);
  EXPECT_NEAR(ds->currentTime(), 5.35, 1e-9);
  ASSERT_EQ(calls.times.size(), 4u);
  EXPECT_NEAR(calls.times[3], 5.3, 2.1e-3);
}

TEST_F(SystemTest, InactiveInfluenceDoesNotAct) {
  mechanism *m = AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  uniformField *field =
      ds->addObject(std::make_unique<uniformField>(triple(0, 0, -1)));
  field->active = 0;
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, 0));
  field->active = 1;
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, -0.1), 1e-9);
  EXPECT_TRUE(ds->deleteObject(field));
  EXPECT_EQ(ds->numObjects(), 0);
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, -0.1), 1e-9);
}

TEST_F(SystemTest, ObjectsKnowTheirClasses) {
  std::unique_ptr<dynoObject> field =
      std::make_unique<uniformField>(triple(0, 0, 0));
  EXPECT_TRUE(IS_OF_TYPE(field.get(), dynoInfluence, 1));
  EXPECT_TRUE(IS_OF_TYPE(field.get(), dynoObject, 1));
  EXPECT_FALSE(IS_OF_TYPE(field.get(), constraint, 1));
  EXPECT_NE(ds->addObject(std::move(field)), nullptr);
}

TEST_F(SystemTest, SystemStateRoundTrip) {
  mechanism *a = AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  AddAssembly(MakeArm(2), mechanism::FIXED_BASE);
  AddGravity();
  vector start(2 * ds->stateSize), end(2 * ds->stateSize), other(end);
  ds->getState(start);
  Simulate(0.2);
  ds->getState(end);
  const triple x = a->root->x;
  ds->setState(start);
  EXPECT_GT(abs(a->root->x - x), 0.1);
  ds->setState(end);
  ExpectNear(a->root->x, x);
  ds->getState(other);
  ExpectNear(other, end, 1e-9);
}

// Four bodies in a row, connected by ball joints.
class ChainOfBodiesTest : public DynoTest {
 protected:
  void SetUp() override {
    for (int i = 0; i < 4; i++) {
      bodies[i] = AddBlock(triple(0.2, 0.2, 0.2), triple(i, 0, 0));
    }
    for (int i = 0; i < 3; i++) {
      link *a = bodies[i]->root, *b = bodies[i + 1]->root;
      const triple middle = 0.5 * (a->x + b->x);
      joints[i] = ds->addObject(std::make_unique<ballJointConstraint>(
          a, a->Tinv(middle), b, b->Tinv(middle)));
      ASSERT_TRUE(joints[i]);
    }
  }

  static mechanism *System(mechanism *m) { return m->parent ? m->parent : m; }

  void ExpectConsistentSystems() {
    int num_dofs = 0;
    for (int i = 0; i < isize(ds->parentMechs); i++) {
      mechanism *parent = ds->getParent(i);
      EXPECT_EQ(parent->parent, nullptr);
      num_dofs += parent->numDOFs;
      for (int j = 0; j < parent->numChildren(); j++) {
        EXPECT_EQ(parent->getChild(j)->parent, parent);
        num_dofs += parent->getChild(j)->numDOFs;
      }
    }
    EXPECT_EQ(num_dofs, 6 * isize(ds->mechs));
  }

  ScopedAlgorithm algorithm_{false, false};
  mechanism *bodies[4];
  ballJointConstraint *joints[3];
};

TEST_F(ChainOfBodiesTest, ConstraintsConnectSystems) {
  for (mechanism *m : bodies) EXPECT_EQ(System(m), System(bodies[0]));
  EXPECT_EQ(isize(ds->parentMechs), 1);
  ExpectConsistentSystems();
}

TEST_F(ChainOfBodiesTest, DeletedConstraintSplitsSystem) {
  ASSERT_TRUE(ds->deleteObject(joints[1]));
  EXPECT_EQ(isize(ds->parentMechs), 2);
  EXPECT_EQ(System(bodies[0]), System(bodies[1]));
  EXPECT_EQ(System(bodies[2]), System(bodies[3]));
  EXPECT_NE(System(bodies[0]), System(bodies[2]));
  ExpectConsistentSystems();
}

TEST_F(ChainOfBodiesTest, RemovedMechanismLeavesOthersConnected) {
  for (int removed : {3, 1}) {
    mechanism *m = bodies[removed];
    const std::unique_ptr<mechanism> owned = ds->removeMechanism(m);
    ASSERT_EQ(owned.get(), m);
    EXPECT_EQ(indexOf(ds->mechs, m), -1);
    EXPECT_FALSE(contains(ds->parentMechs, m));
    ExpectConsistentSystems();
  }
  EXPECT_EQ(isize(ds->mechs), 2);
  EXPECT_EQ(isize(ds->parentMechs), 2);
}

TEST_F(ChainOfBodiesTest, SystemsParentCanBeRemoved) {
  mechanism *m = System(bodies[0]);
  ASSERT_TRUE(ds->removeMechanism(m));
  EXPECT_EQ(indexOf(ds->mechs, m), -1);
  EXPECT_EQ(isize(ds->mechs), 3);
  ExpectConsistentSystems();
}

}  // namespace
