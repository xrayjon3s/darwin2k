#include <synIvDisp.h>
#include <time.h>
#include <path.h>
#include "jmorrow/robot.C"
#include <coriolis/material.h>
#include <Inventor/sensors/SoTimerSensor.h>
#include <Inventor/nodes/SoTranslation.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>

static IvBodySystem *bs2;

void addBodies(IvBodySystem *bs) {
  sim_world_t *world = create_sim_world();
  RigidBody *part = &(world->controlledPart.grip_part);

  load_geometry(*world,"jmorrow/puma_table");

  bs->add(*part);
  //bs->remove(world->frozen_part);

}

void main(int argc, char *argv[]) {
  bs2 = new IvBodySystem("Test");

  // set body system parameters
  bs2->bounce = true;
  bs2->dynamic = true;
  bs2->friction = true;

  // make some geometry
  addBodies(bs2);
  bs2->createDisplays();

  bs2->addWorldAxes();

  bs2->updateDisplay = true;
  bs2->drawScene();
  bs2->print("test.iv");

  

  XEvent event;
  while(1) {
    while (XPending(SoXt::getDisplay())) {
      SoXt::nextEvent(SoXt::getAppContext(), &event);
      SoXt::dispatchEvent(&event);
    }
  }
}
