//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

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
