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

int useDisplay = 1;
int recordFrames = 0;
const char *animBaseName = "csim";
synDisplay *synDisp = NULL;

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
}

void setPause(int state) {
  if (!useDisplay) return;
  synDisp->_paused = state;
}

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  double displayDt = 0.03; 
  double kp = 100000, kv = -1, ki = -1;
  int addRigidConstraint = 0;
  triple gravity(0, 0, -2);
  const char *dbfilename = "componentDB";
  const char *pfilename = "disp.p";
  int lockRevoluteJoints = 0;
  triple initPos;
  quaternion initQ;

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

  EVparser.GET_INT(recordFrames);
  if (recordFrames) {
    EVparser.GET_STRING(animBaseName);
  }
  EVparser.QGET_INT(addRigidConstraint);
  EVparser.getDouble("initX", initPos(0), 1);
  EVparser.getDouble("initY", initPos(1), 1);
  EVparser.getDouble("initZ", initPos(2), 1);
  EVparser.getDouble("initR", initQ.r, 1);
  EVparser.getDouble("initI", initQ.i, 1);
  EVparser.getDouble("initJ", initQ.j, 1);
  EVparser.getDouble("initK", initQ.k, 1);
  
  if (!ev->init(cfg)) {
    exit(-1);
  }

  cfg->mech->root->Q = initQ;
  cfg->updateState();
  cfg->updatePose();

  cfg->initializeDynamics(); 
  DEsolver *s = (DEsolver *)ev->getEvComponentByLabel("dynamicSolver");
  s->useDynamics = 1;

  
  if (addRigidConstraint) {
    c = cfg->getChain(0);
    if (c) {
      int last = c->links->n-1;
      rigidClosure *rigid = new rigidClosure(cfg, 
					     c->sv->vcDot[last],
					     c->sv->omegaDot[last]);
      rigid->verboseLevel = constraintVerboseLevel;
      cfg->addConstraint(rigid);
      cfg->computeDynamics();
      logPrintf("*** rigid constraint ***\n");
      rigid->print(0);
      rigid->print(1);
    }
  } 

  cfg->updatePose();

  initDisplay(ev, cfg);
  if (ev->updateDisplay()) exit(-1);

  // 
  // initialize constraint
  //

  if (dynamicVerboseLevel >= SO_INFO) {
    if (cfg->baseIsMobile()) cfg->getBase()->sv->print();
    //if (cfg->baseIsMobile()) cfg->getBase()->sv->print(1);
    if (cfg->baseIsMobile()) cfg->getBase()->sv->printFlags();
    
    for (i = 0; i < cfg->numChains(); i++) {
      c = cfg->getChain(i);
      c->sv->print();
      //c->sv->print(1);
      c->sv->printFlags();
    }
  }
  cfg->computeDynamics();

  //
  // simulation loop
  //

  double t = 0;

  clock_t start = clock();

  synDisp->recording = recordFrames;

  while (t < 10.0) {
    int lastSteps = s->numTotalSteps;
    double dt = s->adaptiveStep(displayDt);
    t += dt;
    logPrintf("%g %d\n", dt, s->numTotalSteps-lastSteps);

    if (ev->updateDisplay()) exit(-1); 
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  delete s;
  delete cfg;
  delete compDB;
}
