#include "d2k_fixture.h"

#include <components.h>

std::unique_ptr<componentDB> D2kTest::components;

namespace {

using ComponentTest = D2kTest;

TEST_F(ComponentTest, ParsesFile) {
  ASSERT_GT(components->numComponents(), 2);
  const component *first = components->getComponent(0);
  EXPECT_STREQ(first->className(), "rotaryActuator");
  EXPECT_EQ(first->name, "servoMotor");
  const rotaryActuator *motor = (const rotaryActuator *)first;
  EXPECT_EQ(motor->length, 0.02);
  EXPECT_EQ(motor->R, 31.9);

  // The motor is the only component that these gears work with.
  const gearBox *gears = NULL;
  for (int i = 0; i < components->numComponents() && !gears; i++) {
    const component *each = components->getComponent(i);
    if (std::string(each->className()) == "gearBox") {
      gears = (const gearBox *)each;
    }
  }
  ASSERT_TRUE(gears);
  EXPECT_EQ(gears->ratio, 5.4);
  ASSERT_TRUE(gears->hasDependencies());
  EXPECT_EQ((*gears->dependencies)[0], first);
}

TEST_F(ComponentTest, FindsContexts) {
  ASSERT_GT(components->numContexts(), 0);
  for (int i = 0; i < components->numContexts(); i++) {
    const componentContext *context = components->getContext(i);
    EXPECT_EQ(components->getContextByName(context->ctxName), context);
    for (int j = 0; j < context->numLists(); j++) {
      std::vector<component *> list;
      EXPECT_GT(context->copyComponentList(j, &list), 0);
    }
  }
}

// Friction takes torque away from a driving motor, and helps a braking one.
TEST(ComponentLimitsTest, FrictionOpposesMotion) {
  componentLimits limits;
  limits.torqueA = 100;
  limits.torqueB = 2;
  limits._maxTorque = 1000;
  limits.vtol = 1e-3;
  limits.stiction = 7;
  limits.dryFriction = 5;
  limits.damping = 3;
  for (double omega : {4.0, -4.0}) {
    SCOPED_TRACE(omega);
    EXPECT_DOUBLE_EQ(limits.maxTorque(omega, 0, 0), 100 - 8);
    EXPECT_DOUBLE_EQ(limits.maxTorque(omega, 0, 1), 100 - 8 - (5 + 12));
    EXPECT_DOUBLE_EQ(limits.maxTorque(omega, 1, 0), 100 + 8);
    EXPECT_DOUBLE_EQ(limits.maxTorque(omega, 1, 1), 100 + 8 + (5 + 12));
  }
  EXPECT_DOUBLE_EQ(limits.maxTorque(0, 0, 1), 100 - 7);
}

TEST_F(ComponentTest, GearsTradeSpeedForTorque) {
  rotaryActuator motor;
  gearBox gears;
  motor.stallTorque = 1;
  motor.contTorque = 0.5;
  motor.maxVel = 100;
  motor.ks = 100;
  motor.kt = 0.1;
  motor.i0 = 0;
  motor.R = 1;
  motor.I = 1e-3;
  motor.g = 1000;
  gears.ratio = 10;
  gears.efficiency = 1;
  gears.maxTorque = gears.contTorque = gears.momTorque = 1000;
  gears.maxVel = 1e6;
  gears.stiction = gears.dryFriction = gears.viscousFriction = 0;
  gears.inertia = 0;
  componentLimits limits;
  limits.computeLimits(&motor, &gears);
  EXPECT_GE(limits.maxTorque(0, 0), limits.maxTorque(1, 0));
  EXPECT_GE(limits.maxTorque(1, 1), limits.maxTorque(1, 0));
  EXPECT_LE(limits.contTorque, 5 + 1e-9);
  EXPECT_GT(limits.power(1, 2), 0);
}

// useKinematicFriction must hold for all actuators, not just for the first one.
TEST_F(ComponentTest, KinematicFrictionAppliesToAllActuators) {
  rotaryActuator motor;
  gearBox gears;
  motor.stallTorque = 1;
  motor.contTorque = 0.5;
  motor.maxVel = 100;
  motor.ks = 100;
  motor.kt = 0.1;
  motor.i0 = 0;
  motor.R = 1;
  motor.I = 1e-3;
  motor.g = 1000;
  gears.ratio = 10;
  gears.efficiency = 0.8;
  gears.maxTorque = gears.contTorque = gears.momTorque = 1000;
  gears.maxVel = 1e6;
  gears.stiction = gears.dryFriction = 2;
  gears.viscousFriction = 0.5;
  gears.inertia = 0;

  const int saved = useKinematicFriction;
  useKinematicFriction = 0;
  componentLimits expected;
  expected.computeLimits(&motor, &gears);
  useKinematicFriction = 1;
  componentLimits limits[2];
  for (componentLimits &l : limits) l.computeLimits(&motor, &gears);
  EXPECT_EQ(useKinematicFriction, 1);
  useKinematicFriction = saved;

  for (const componentLimits &l : limits) {
    // Friction counts exactly once.
    EXPECT_DOUBLE_EQ(l.maxTorque(1, 0, 0), expected.maxTorque(1, 0, 0));
    EXPECT_NEAR(l.maxTorque(1, 0, 0) - l.maxTorque(1, 0, 1), 2.5, 1e-9);
    EXPECT_DOUBLE_EQ(l.power(1, 3, 1), expected.power(1, 5.5, 0));
  }
}

// Friction must cost the same power on both sides of a transmission.
TEST_F(ComponentTest, TransmissionsScaleFriction) {
  rotaryActuator motor;
  gearBox gears, second;
  motor.stallTorque = 1;
  motor.contTorque = 0.5;
  motor.maxVel = 100;
  motor.ks = 100;
  motor.kt = 0.1;
  motor.i0 = 0;
  motor.R = 1;
  motor.I = 1e-3;
  motor.g = 1000;
  gears.ratio = 10;
  gears.efficiency = 1;
  gears.maxTorque = gears.contTorque = gears.momTorque = 1e6;
  gears.maxVel = 1e6;
  gears.stiction = 3;
  gears.dryFriction = 2;
  gears.viscousFriction = 0.5;
  gears.inertia = 0;
  second = gears;
  second.ratio = 4;
  second.stiction = second.dryFriction = second.viscousFriction = 0;

  componentLimits input, stage, screw;
  input.computeLimits(&motor, &gears);
  stage = screw = input;
  stage.addStage(&second);
  screw.adjustTorqueForRatio(4, 1e6, 1e6);
  for (const componentLimits &output : {stage, screw}) {
    EXPECT_DOUBLE_EQ(output.stiction, 4 * input.stiction);
    // The output turns four times slower, with four times the torque.
    EXPECT_NEAR(output.maxTorque(2, 0, 1), 4 * input.maxTorque(8, 0, 1), 1e-9);
    EXPECT_NEAR(output.power(2, 12, 1), input.power(8, 3, 1), 1e-9);
  }
}

// The torque must drop to zero at the speed without load. The data of the other
// motor, servoMotor, are made up.
TEST_F(ComponentTest, MotorTorqueDropsToZeroAtNoLoadSpeed) {
  int num_motors = 0;
  for (int i = 0; i < components->numComponents(); i++) {
    const component *c = components->getComponent(i);
    if (strcmp(c->className(), "rotaryActuator")) continue;
    const rotaryActuator *motor = (const rotaryActuator *)c;
    if (motor->name.rfind("maxon", 0) != 0) continue;
    num_motors++;
    EXPECT_NEAR(motor->stallTorque * motor->g, motor->maxVel,
                0.15 * motor->maxVel)
        << motor->name;
  }
  EXPECT_GT(num_motors, 0);
}

TEST_F(ComponentTest, DatabaseCreatesEveryClass) {
  for (int i = 0; i < theSynDB.numDBClasses(); i++) {
    dbClassList *list = theSynDB.getClassDB(i);
    for (int j = 0; j < list->numEntries(); j++) {
      const char *name = list->getEntry(j)->nameFunc();
      SCOPED_TRACE(name);
      synObject *object = list->createByName(name);
      ASSERT_NE(object, nullptr);
      EXPECT_STREQ(object->className(), name);
      EXPECT_EQ(object->classID(), list->objClassID(name));
      delete object;
    }
  }
  EXPECT_EQ(theSynDB.getClassDB("unknown"), nullptr);
}

}  // namespace
