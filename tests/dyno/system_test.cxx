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
  ds->addObject(new dynoTimer(RecordTime, 0.1, &calls));
  ds->addObject(new dynoTimer(RecordTime, 0.05, &few_calls));
  Simulate(0.95);
  ASSERT_EQ(calls.times.size(), 10u);
  for (int i = 0; i < 10; i++) EXPECT_NEAR(calls.times[i], 0.1 * i, 2.1e-3);
  EXPECT_EQ(few_calls.times.size(), 3u);
}

TEST_F(SystemTest, InactiveInfluenceDoesNotAct) {
  mechanism *m = AddBlock(triple(1, 1, 1), triple(0, 0, 0));
  uniformField *field = new uniformField(triple(0, 0, -1));
  ds->addObject(field);
  field->active = 0;
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, 0));
  field->active = 1;
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, -0.1), 1e-9);
  EXPECT_TRUE(ds->deleteObject(field));
  Simulate(0.1);
  ExpectNear(m->root->v, triple(0, 0, -0.1), 1e-9);
}

TEST_F(SystemTest, ObjectsKnowTheirClasses) {
  synObject *field = new uniformField(triple(0, 0, 0));
  EXPECT_TRUE(IS_OF_TYPE(field, dynoInfluence, 1));
  EXPECT_TRUE(IS_OF_TYPE(field, dynoObject, 1));
  EXPECT_FALSE(IS_OF_TYPE(field, constraint, 1));
  ds->addObject((dynoObject *)field);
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

}  // namespace
