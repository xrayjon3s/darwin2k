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

#include <systemIncs.h>  

#include <time.h>
#include <configuration.h>
#include <svals.h>
#include <svOps.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synDisp.h>
#include <evComponent.h>
#include <evaluator.h>
#include <solver.h>
#include <ffController.h>
#include <hexController.h>
#include <pidController.h>
#include <terrain.h>
#include <constraint.h>
#include <collision.h>
#include <intersect.h>
#include <paramParse.h>

#define USE_DISPLAY 1

int useDisplay = 1;
int recordFrames = 0;
const char *animBaseName = "csim";

synDisplay *synDisp;
 
#if USE_DISPLAY
void initDisplay(evaluator *ev, configuration *cfg) {
  if (!useDisplay) return;
  ev->initDisplay();

  synDisp = theSynDisplay;

  synDisp->drawScene();
  synDisp->_paused = 0; 
  if (recordFrames) {
    synDisp->renderFramesToFiles(animBaseName);
  }
  logPrintf("recordFrames = %d\n", recordFrames);
  synDisp->recording = 0;

#if 0
  ptrList cds;
  if (ev->getEvComponentsByClassName(collisionDetector, &cds, 1)) {
    for (int j = 0; j < cds.n; j++) {
      collisionDetector *cd = (collisionDetector *)(cds.list[j]);
      
      for (int i = 0; i < cd->obstacles->n; i++) {
	cdObject *obj = (cdObject *)(cd->obstacles->list[i]);
	if (IS_OF_TYPE(obj, cdPolyhedronObstacle, 1)) {
	  cdPolyhedronObstacle *o = (cdPolyhedronObstacle *)obj;
	  polyObstacleDisplay *pd = new polyObstacleDisplay(o->o, synDisp);
	}
      }
    }
  }
#endif
}

void setPause(int state) {
  if (!useDisplay) return;
  synDisp->_paused = state;
}

#else
int useDisplay = 0;
void initDisplay(evaluator *ev, configuration *cfg) {}
void setPause(int state) {}
#endif

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  double displayDt = 0.03; 
  double kp = 100000, kv = -1, ki = -1;
  int addJointConstraints = 0;
  triple gravity(0, 0, -2);
  const char *dbfilename = "componentDB";
  const char *pfilename = "disp.p";
  int lockRevoluteJoints = 0;

  if (argc < 2 || argc > 4) { 
    printf("usage: %s <cfg file> [<componentDB file>] [<p-file>]\n", argv[0]);
    exit(-1);
  }
  for (i = 2; i < argc; i++) {
    if (strstr(argv[i], ".p")) {
      pfilename = argv[i];
    } else {
      dbfilename = argv[i];
    }
  }

  printf("parsing p-file %s\n", pfilename);
  compDB = parseComponentFile(dbfilename);
  if (!compDB) {
    printf("Error: error(s) reading componentDB file %s\n", argv[2]);
  }

  cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
  if (!cfg) {
    printf("error parsing configuration file %s\n", argv[1]);
    exit(-1);
  }

  //
  // allocate evComponents
  //
  evaluator *ev = evaluator::createEvaluatorFromFile(pfilename);
  if (!ev) exit(-1);

  EVparser.popContext();
  triple initPos;
  quaternion initQ;
  double endTime = 10.0;

  extern int nullspaceVerboseLevel;
  EVparser.QGET_INT(useDisplay);
  EVparser.QGET_INT(lockRevoluteJoints);
  EVparser.getDouble("gX", gravity(0), 1);
  EVparser.getDouble("gY", gravity(1), 1);
  EVparser.getDouble("gZ", gravity(2), 1);
  EVparser.getDouble("initX", initPos(0), 1);
  EVparser.getDouble("initY", initPos(1), 1);
  EVparser.getDouble("initZ", initPos(2), 1);
  EVparser.getDouble("initR", initQ.r, 1);
  EVparser.getDouble("initI", initQ.i, 1);
  EVparser.getDouble("initJ", initQ.j, 1);
  EVparser.getDouble("initK", initQ.k, 1);
  EVparser.QGET_DOUBLE(displayDt);
  EVparser.QGET_DOUBLE(endTime);
  EVparser.GET_INT(recordFrames);
  EVparser.QGET_INT(addJointConstraints);
  if (recordFrames) {
    EVparser.GET_STRING(animBaseName);
  }
  EVparser.QGET_DOUBLE(kp);
  EVparser.QGET_DOUBLE(kv);
  EVparser.QGET_DOUBLE(ki);
  
  if (!ev->init(cfg)) {
    exit(-1);
  }

  cfg->mech->root->Q = initQ;
  cfg->updateState();
  cfg->updatePose();
  double minz = 1e6;
  for (i = 0; i < cfg->numEndPoints(); i++) {
    if (cfg->getEndPoint(i)->xworld(2) < minz) {
      minz = cfg->getEndPoint(i)->xworld(2);
    }
  }
  cfg->updateState();
  (*cfg->pos)(0) += initPos(0);
  (*cfg->pos)(1) += initPos(1);
  (*cfg->pos)(2) += initPos(2) - minz;
  cfg->updatePose();

  DEsolver *s = (DEsolver *)ev->getEvComponentByLabel("dynamicSolver");
  pidController *pid = 
    (pidController *)ev->getEvComponentByClassName(pidController, 1);
  ffController *ffc = 
    (ffController *)ev->getEvComponentByClassName(ffController, 1);
  hexController *hex = 
    (hexController *)ev->getEvComponentByClassName(hexController, 1);
  terrainModel *ter = 
    (terrainModel *)ev->getEvComponentByLabel("terrain");
  
  if (ffc && hex) {
    s->useDynamics = 0;
    logPrintf("using hexController\n");
    s->setController(ffc);
    ffc->active = 1;
    hex->active = 1;
  } else if (pid) {
    s->useDynamics = 1;
    logPrintf("using PID controller\n");
    s->setController(pid);
    pid->active = 1;
    pid->pos = (*cfg->pos);
    pid->vel = 0;
    pid->setTorqueGains(kp, kv, ki);
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    logPrintf("endpoint %d: ", i);
    printTriple(cfg->getEndPoint(i)->xworld);
    logPrintf("\n");
  }

  //
  // initialize dynamics + display
  //
  cfg->gravity = gravity;
  cfg->initializeDynamics(); 
  if (addJointConstraints) {
    for (i = 0; i < cfg->numChains(); i++) {
      c = cfg->getChain(i);
      for (j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
	if (jt->useLimits) {
	  limitConstraint *lc = new limitConstraint(cfg, c, j);
	  cfg->addConstraint(lc);
	  lc->verboseLevel = constraintVerboseLevel;
	}
      }
    }
  }
  if (lockRevoluteJoints) {
    for (i = 0; i < cfg->numChains(); i++) {
      c = cfg->getChain(i);
      for (j = 0; j < c->numJoints(); j++) {
	joint *jt = c->getJoint(j);
	if (jt->type == joint::REVOLUTE) {
	  c->setJointLock(j, 1);
	}
      }
    }
  }

  cfg->computeDynamics();

  if (ev->verboseLevel >= SO_DEBUG) {
    if (cfg->baseIsMobile()) cfg->getBase()->sv->print();
    if (cfg->baseIsMobile()) cfg->getBase()->sv->print(1);
    if (cfg->baseIsMobile()) cfg->getBase()->sv->printFlags();
    
    for (i = 0; i < cfg->numChains(); i++) {
      c = cfg->getChain(i);
      c->sv->print();
      c->sv->print(1);
      c->sv->printFlags();
    }
  }

  //
  // Simulation loop
  //

  initDisplay(ev, cfg);
  if (useDisplay) synDisp->recording = 0;
  if (ev->updateDisplay()) exit(-1); // punt button was hit

  double t = 0;

  clock_t start = clock();

  printf("starting.\n");
  fflush(stdout);
  
  if (useDisplay) synDisp->recording = recordFrames;
  while (t < endTime) {
    t += s->adaptiveStep(displayDt);
    if (ev->updateDisplay()) exit(-1);

    if (hex && hex->active && hex->cycleComplete) {
      logPrintf("cycle complete\n");
      hex->moveToNext = 1;
      if (s->useDynamics == 0) {
	minz = 1e6;
	for (i = 0; i < cfg->numEndPoints(); i++) {
	  if (cfg->getEndPoint(i)->xworld(2) < minz) {
	    minz = cfg->getEndPoint(i)->xworld(2);
	  }
	}
	(*cfg->pos)(2) += -minz;
	cfg->updatePose();
	s->useDynamics = 1;
      }
    }
    
    if (ev->verboseLevel >= SO_DEBUG) {
      if (cfg->baseIsMobile()) cfg->getBase()->sv->print();
      c->sv->print();
      if (cfg->baseIsMobile()) cfg->getBase()->sv->print(1);
      c->sv->print(1);
    }

    if (ev->updateDisplay()) exit(-1);
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  ev->cleanupDisplay();
  ev->cleanup();
  delete cfg;
  ev->cfg = NULL;

  delete ev;
  delete compDB;

  iTri::deleteFreeList();
  intersection::deleteFreeList();
}
