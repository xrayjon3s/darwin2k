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
//   $Id: wtest.cxx,v 1.27 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: wtest.cxx,v $
//   Revision 1.27  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.26  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.25  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.24  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>  

#include <time.h>
#include <dyno.h>
#include <dynoConstraint.h>
#include <dynoInfluence.h>
#include <configuration.h>
#include <parseCfg.h>
#include <synDB.h>
#include <synDisp.h>
#include <d2kComponent.h>
#include <evaluator.h>
#include <dynoSolver.h>
#include <hexController.h>
#include <pidController.h>
#include <terrain.h>
#include <collision.h>
#include <paramParser.h>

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
  if (ev->getEvComponentsByType(collisionDetector, &cds, 1)) {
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

int main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  double displayDt = 0.03; 
  double kp = 100000, kv = -1, ki = -1;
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

  //
  // allocate d2kComponents
  //
  printf("parsing p-file %s\n", pfilename);
  evaluator *ev = evaluator::createEvaluatorFromFile(pfilename);
  if (!ev) exit(-1);

  compDB = parseComponentFile(dbfilename);
  if (!compDB) {
    printf("Error: error(s) reading componentDB file %s\n", argv[2]);
  }

  cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
  if (!cfg) {
    printf("error parsing configuration file %s\n", argv[1]);
    exit(-1);
  }

  theSimParser.popContext();
  triple initPos;
  quaternion initQ;
  double endTime = 10.0;

  extern int nullspaceVerboseLevel;
  theSimParser.QGET_INT(useDisplay);
  theSimParser.QGET_INT(lockRevoluteJoints);
  theSimParser.getDouble("initX", initPos(0), 1);
  theSimParser.getDouble("initY", initPos(1), 1);
  theSimParser.getDouble("initZ", initPos(2), 1);
  theSimParser.getDouble("initR", initQ.r, 1);
  theSimParser.getDouble("initI", initQ.i, 1);
  theSimParser.getDouble("initJ", initQ.j, 1);
  theSimParser.getDouble("initK", initQ.k, 1);
  theSimParser.QGET_DOUBLE(displayDt);
  theSimParser.QGET_DOUBLE(endTime);
  theSimParser.GET_INT(recordFrames);

  initQ.normalize();

  if (recordFrames) {
    theSimParser.GET_STRING(animBaseName);
  }
  theSimParser.QGET_DOUBLE(kp);
  theSimParser.QGET_DOUBLE(kv);
  theSimParser.QGET_DOUBLE(ki);
  
  ptrList cfgs;
  cfgs.addPtr(cfg);

  if (!ev->init(&cfgs)) {
    exit(-1);
  }

  dynamicSystem *ds = ev->ds;

  cfg->mech->root->Q = initQ;
  cfg->updatePose();
  cfg->updateStateFromMech();
  double minz = 1e6;
  for (i = 0; i < cfg->numEndPoints(); i++) {
    if (cfg->getEndPoint(i)->xworld(2) < minz) {
      minz = cfg->getEndPoint(i)->xworld(2);
    }
  }
  logPrintf("minz: %f\n", minz);
  PRINT_TRIPLE(initPos);
  PRINT_TRIPLE(cfg->mech->root->x);
  cfg->mech->root->x += initPos - triple(0, 0, minz);
  PRINT_TRIPLE(cfg->mech->root->x);
  cfg->updatePose();
  PRINT_TRIPLE(cfg->mech->root->x);
  cfg->updateStateFromMech();
  PRINT_TRIPLE(cfg->mech->root->x);

  hexController *hex = 
    getD2kComponentByType(ev, hexController, 1);
  pidController *pid = 
    getD2kComponentByType(ev, pidController, 1);
  terrainModel *ter = 
    (terrainModel *)ev->getComponentByLabel("terrain");
  
  if (hex) {
    logPrintf("using hexController\n");
    hex->active = 1;
  }

  if (pid) {
    logPrintf("using PID controller\n");
    pid->active = 1;
    pid->setTorqueGains(kp, kv, ki);
    pid->pos = cfg->pos;
  }


  for (i = 0; i < cfg->numEndPoints(); i++) {
    logPrintf("endpoint %d: ", i);
    printTriple(cfg->getEndPoint(i)->xworld);
    logPrintf("\n");
  }

  //
  // initialize dynamics + display
  //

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

  //
  // Simulation loop
  //

  initDisplay(ev, cfg);
  if (useDisplay) synDisp->recording = 0;
  if (useDisplay && ev->updateDisplay()) exit(-1); // punt button was hit

  double t = 0;

  double start = getSecs();

  printf("starting.\n");
  fflush(stdout);
  
  if (useDisplay) synDisp->recording = recordFrames;
  while (t < endTime) {
    t += ds->stepForward(displayDt);
    if (useDisplay && ev->updateDisplay()) {
      ev->cleanup();
      delete cfg;
      if (ev->ds) delete ev->ds;
      exit(-1);
    }

    if (hex && hex->active && hex->cycleComplete) {
      logPrintf("cycle complete\n");
      hex->moveToNext = 1;
    }
  }

  double end = getSecs();

  printf("elapsed: %g\n", end-start);
  if (useDisplay) ev->cleanupDisplay();
  ev->cleanup();
  delete cfg;
  if (ev->ds) {
    delete ev->ds;
    ev->ds = NULL;
  }
  ev->cfg = NULL;

  delete ev;
  delete compDB;


  return 1;
}
