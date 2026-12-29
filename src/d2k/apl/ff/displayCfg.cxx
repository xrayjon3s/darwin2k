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
//   $Id: displayCfg.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: displayCfg.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <time.h>
#include <stdlib.h>
#include <configuration.h>
#include <synDB.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <sriController.h>
#include <matrixAux.h>
#include <synIvDisp.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>

int logCount = 0;
int idcount = 0;
ptrList cfgs;

void readCfgs(char *fname, ptrList *cfgs, componentDB *compDB) {
  FILE *fp = fopen(fname, "r");
  configuration *cfg;

  if (!fp) {
    printf("Couldn't open configuration file %s\n", fname);
    exit(-1);
  }

  while ((cfg = readConfigurationFile(fp, compDB))) {
    printf("read configuration:\n");
    writeCfg(cfg, stdout);
    cfgs->addPtr(cfg);
    cfg->id = idcount++;
    break;
  }
  fclose(fp);
}

serialChain *getChainSelection(configuration *cfg) {
  int i;

  printf("Which chain (0-%d)? ", cfg->chains->n - 1);
  scanf("%d", &i);
  if (i < 0 || i >= cfg->chains->n) return NULL;
  return cfg->getChain(i);
}

joint *getJointSelection(serialChain *c) {
  int i;

  printf("Which joint (0-%d)? ", c->joints->n - 1);
  scanf("%d", &i);
  if (i < 0 || i >= c->joints->n) return NULL;
  return c->getJoint(i);
}

int done;

void keypressCB(void *dummy, SoEventCallback *eventCB) {
  const SoEvent *event = eventCB->getEvent();
  IvBodySystem *bs = (IvBodySystem *)dummy;
  serialChain *c = NULL;
  joint *jt = NULL;
  int i;
  enum { CHAIN, BASE, NONE } mode = NONE;
  ;
  configuration *cfg;
  char str[200];

  if (SO_KEY_PRESS_EVENT(event, P)) {
    bs->viewer->setViewing(1);
    bs->handleXEvents();
    if (cfgs.n > 1) {
      printf("Which cfg (0-%d, -1 to abort)? ", cfgs.n - 1);
      fflush(stdout);
      scanf("%d", &i);
      if (i < 0 || i >= cfgs.n) return;
    } else
      i = 0;
    cfg = (configuration *)(cfgs.list[i]);

    if (cfg->numChains() > 0) {
      c = cfg->getChain(0);
      jt = c->getJoint(0);
      mode = CHAIN;
    }

    printf("Enter command (q to quit)\n");
    fflush(stdout);
    for (done = 0; !done;) {
      switch (getchar()) {
        case 'w':
          sprintf(str, "cfg%d.rgb", logCount);
          bs->saveFrame(str);
          sprintf(str, "cfg%d.iv", logCount);
          bs->print(str);
          logCount++;
          break;
        case 'x':
          done = 2;
          exit(-1);
          break;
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
            printf("Pick a chain first.\n");
            continue;
          }
          printf(
              "New value (%.1f-%.1f): ",
              (jt->type == joint::PRISMATIC ? jt->min : jt->min * 180.0 / M_PI),
              (jt->type == joint::PRISMATIC ? jt->max
                                            : jt->max * 180.0 / M_PI));
          scanf("%lf", &jt->val);
          jt->val *= M_PI / 180;
          c->updateCfgVarsFromJoints();
          cfg->updatePose();
          bs->drawScene();
          break;
        case '+':
          if (jt) {
            jt->val += jt->type == joint::PRISMATIC ? 0.1 : 10 * M_PI / 180.0;
            c->updateCfgVarsFromJoints();
            cfg->updatePose();
            bs->drawScene();
          } else {
            printf("Press s to select a serial chain & joint.\n");
          }
          break;
        case '-':
          if (jt) {
            jt->val -= jt->type == joint::PRISMATIC ? 0.1 : 10 * M_PI / 180.0;
            c->updateCfgVarsFromJoints();
            cfg->updatePose();
            bs->drawScene();
          } else {
            printf("Press s to select a serial chain & joint.\n");
          }
          break;
      }
    }
  }
}

#define USE_DISPLAY 1

int main(int argc, char *argv[]) {
  componentDB *compDB = NULL;
#if USE_DISPLAY
  IvBodySystem bs;
#else
  BodySystem bs;
#endif
  int i;

  initializeDB(initializeUserEvalDB);

  if (argc != 2 && argc != 3) {
    printf("usage: %s <cfg file> (<componentDB file>)\n", argv[0]);
    exit(-1);
  }
#if USE_DISPLAY
  SoEventCallback *myEventCB = new SoEventCallback;
  myEventCB->addEventCallback(SoKeyboardEvent::getClassTypeId(), keypressCB,
                              &bs);
  bs.scene->addChild(myEventCB);
#endif
  if (argc == 3) {
    compDB = parseComponentFile(argv[2]);
    if (!compDB) {
      printf("Warning: error(s) reading componentDB file %s\n", argv[2]);
    }
  }

  readCfgs(argv[1], &cfgs, compDB);

  for (i = 0; i < cfgs.n; i++) {
    configuration *cfg = (configuration *)(cfgs.list[i]);
    cfg->init(&bs);
    cfg->updateStateFromMech();
    printComponents(cfg);
    printLimits(cfg);

    cfg->updatePose(quaternion(0), triple(i * 4, 0, 0));
    printf("mass: %g\n", cfg->computeMass());

#if USE_DISPLAY
    bs.createDisplays(IvBodySystem::NONE);
    // bs.addWorldAxes();
    bs.drawScene();
    bs.viewer->viewAll();
    bs.viewer->setDrawStyle(SoXtViewer::STILL, SoXtViewer::VIEW_HIDDEN_LINE);
    bs.viewer->setDrawStyle(SoXtViewer::INTERACTIVE,
                            SoXtViewer::VIEW_SAME_AS_STILL);
    cfg->updatePose();
    bs.drawScene();
#endif
  }
#if USE_DISPLAY
  bs.print("scene.iv");

  SoXt::mainLoop();
#endif
  for (i = 0; i < cfgs.n; i++) {
    configuration *cfg = (configuration *)(cfgs.list[i]);
    delete cfg;
  }

  return 1;
}
