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
// CVS ID:
//   $Id: cdTest.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: cdTest.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <synIvDisp.h>
#include <collision.h>
#include <configuration.h>
#include <parseCfg.h>
#include <stdlib.h>
#include <obsUtil.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>

char *bigCfgStr[] = {
    "(fixedBase ((var -1 3 5 25)"
    "(var -1 3 5 24)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0.1 0.8 3 2)"
    "(const 0.1 0.8 3 2)"
    "(var 0.01 1 3 4))"
    " ((var 0 (1 0 left (var 0 270 2 3)))))",
    "(elbowLink ((const 0.1 0.8 3 1))"
    " ((var 1 (2 1 left (var 0 270 2 2)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 5))"
    " ((var 0 (3 1 left (var 0 270 2 0)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 3))"
    " ((var 0 (4 0 left (var 0 270 2 1)))))",
    "(elbowLink ((const 0.1 0.8 3 1))"
    " ((var 1 (5 0 left (var 0 270 2 2)))))",
    "(prismaticTube ((var 0 1 2 0)"
    "(var 0 1 2 0)"
    "(var 0.1 0.4 3 0)"
    "(var 0.003 0.01 3 3)"
    "(var 0.1 1.0 3 7))"
    " ((var 1 (6 1 left (var 0 270 2 0)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 1))"
    " ((var 0 (7 1 left (var 0 270 2 2)))))",
    "(inlineRevolute ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.5 3 2))"
    " ((var 0 (8 1 left (var 0 270 2 0)))))",
    "(elbowLink ((const 0.1 0.8 3 1))"
    " ((var 0 (9 1 left (var 0 270 2 1)))))",
    "(prismaticTube ((var 0 1 2 0)"
    "(var 0 1 2 0)"
    "(var 0.1 0.4 3 0)"
    "(var 0.003 0.01 3 3)"
    "(var 0.1 1.0 3 7))"
    " ((var 0 (10 1 left (var 0 270 2 0)))))",
    "(inlineRevolute ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.5 3 5))"
    " ((var 0 (11 0 left (var 0 270 2 1)))))",
    "(simpleTool ((const 0.05 0.1 3 0))"
    " ())",
    NULL};

char *cfgStr[] = {
    "(fixedBase ((var -1 3 5 14)"
    "(var -1 3 5 10)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0 1 1 0)"
    "(const 0.1 0.8 3 2)"
    "(const 0.1 0.8 3 2)"
    "(var 0.01 1 3 0))"
    " ((var 0 (1 1 left (var 0 270 2 0)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 2))"
    " ((var 0 (2 1 left (var 0 270 2 1)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 0))"
    " ((var 0 (3 1 left (var 0 270 2 2)))))",
    "(inlineRevolute ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.5 3 5))"
    " ((var 0 (4 1 left (var 0 270 2 1)))))",
    "(prismaticBeam3 ((var 0.4 1 3 0)"
    "(const 0.1 0.8 3 1))"
    " ((var 0 (5 0 left (var 0 270 2 2)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 1))"
    " ((var 1 (6 1 left (var 0 270 2 3)))))",
    "(elbowJoint ((const 0.1 0.8 3 1)"
    "(const 0.1 0.8 3 1)"
    "(var 0.01 0.8 3 0))"
    " ((var 0 (7 0 left (var 0 270 2 1)))))",
    "(simpleTool ((const 0.05 0.1 3 0))"
    " ())",
    NULL};

IvBodySystem *bs;
collisionDetector *cd;
configuration *cfg;

serialChain *getChainSelection(configuration *cfg) {
  int i;

  logPrintf("Which chain (0-%d)? ", cfg->chains->n - 1);
  scanf("%d", &i);
  if (i < 0 || i >= cfg->chains->n) return NULL;
  return cfg->getChain(i);
}

joint *getJointSelection(serialChain *c) {
  int i;

  logPrintf("Which joint (0-%d)? ", c->joints->n - 1);
  scanf("%d", &i);
  if (i < 0 || i >= c->joints->n) return NULL;
  return c->getJoint(i);
}

void updateAndCheck(void) {
  cfg->mech->setPoseFromJoints();
  bs->drawScene();
  bs->handleXEvents();

  int nc = cd->checkCollisions();
  if (nc) logPrintf("---collision---\n");
  fflush(stdout);
}

void keypressCB(void *dummy, SoEventCallback *eventCB) {
  const SoEvent *event = eventCB->getEvent();
  serialChain *c = NULL;
  joint *jt = NULL;
  enum { CHAIN, BASE, NONE } mode = NONE;
  ;

  bs->viewer->setViewing(1);
  bs->handleXEvents();

  if (cfg->numChains() > 0) {
    c = cfg->getChain(0);
    jt = c->getJoint(0);
    mode = CHAIN;
  }

  logPrintf("Enter command (q to quit)\n");
  fflush(stdout);
  for (int done = 0; !done;) {
    switch (getchar()) {
      case 'q':
        done = 1;
        break;
      case 'c':
        if ((c = getChainSelection(cfg))) {
          if ((jt = getJointSelection(c))) {
            mode = CHAIN;
          } else
            mode = NONE;
        } else
          mode = NONE;
        break;
      case 'j':
        if ((jt = getJointSelection(c))) {
          mode = CHAIN;
        } else
          mode = NONE;
        break;
      case 's':
        if (mode != CHAIN) {
          logPrintf("Pick a chain first.\n");
          continue;
        }
        logPrintf(
            "New value (%.1f-%.1f): ",
            (jt->type == joint::PRISMATIC ? jt->min : jt->min * 180.0 / M_PI),
            (jt->type == joint::PRISMATIC ? jt->max : jt->max * 180.0 / M_PI));
        scanf("%lf", &jt->val);
        updateAndCheck();
        break;
      case '+':
        if (jt) {
          jt->val += jt->type == joint::PRISMATIC ? 0.1 : 10 * M_PI / 180.0;
          if (jt->useLimits && jt->val > jt->max) jt->val = jt->max;
          updateAndCheck();
        } else {
          logPrintf("Press s to select a serial chain & joint.\n");
        }
        break;
      case '-':
        if (jt) {
          jt->val -= jt->type == joint::PRISMATIC ? 0.1 : 10 * M_PI / 180.0;
          if (jt->useLimits && jt->val < jt->min) jt->val = jt->min;
          updateAndCheck();
        } else {
          logPrintf("Press s to select a serial chain & joint.\n");
        }
        break;
    }
  }
}

void initObstacles(collisionDetector *cd) {
  polyhedronObstacle *p = makeBoxObstacle(triple(1, 1, 1), triple(2, 2, 2));
  cdPolyhedronObstacle *cdp = new cdPolyhedronObstacle(p);

  cd->addObject(cdp);
}

void setupObstacleDisplays(collisionDetector *cd, IvBodySystem *bs) {
  for (int i = 0; i < cd->objects->n; i++) {
    if (IS_OF_TYPE(cd->getObject(i), cdPolyhedronObstacle, 1)) {
      cdPolyhedronObstacle *o = (cdPolyhedronObstacle *)cd->getObject(i);
      polyObstacleDisplay *pd = new polyObstacleDisplay(o->o, bs);
    }
  }
}

int main(int argc, char *argv[]) {
  ptrList obstacles;

  bs = new IvBodySystem;
  cd = new collisionDetector;

  if (argc == 2) {
    if (parseObstacleFile(argv[1], &obstacles)) {
      cd->addObjects(&obstacles);
    }
  } else {
    initObstacles(cd);
  }

  cfg = parseConfigurationStrings(bigCfgStr);
  cfg->init(bs);

  addCfgToCD(cfg, cd);

  //
  // set up display stuff
  //
  bs->createDisplays();
  bs->addWorldAxes();
  bs->drawScene();
  bs->viewer->viewAll();

  setupObstacleDisplays(cd, bs);

  SoEventCallback *myEventCB = new SoEventCallback;
  myEventCB->addEventCallback(SoKeyboardEvent::getClassTypeId(), keypressCB,
                              NULL);
  bs->scene->addChild(myEventCB);

  while (1) {
    bs->handleXEvents();
  }

  return 1;
}
