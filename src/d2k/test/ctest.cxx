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
#include <evaluator.h>
#include <synDB.h>
#include <synIvDisp.h>
#include <evComponent.h>
#include <solver.h>
#include <pidController.h>
#include <constraint.h>
#include <paramParse.h>

#define USE_DISPLAY 1
#if USE_DISPLAY
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#endif
 
int recordFrames = 0;
const char *animBaseName = "csim";

#if USE_DISPLAY
synIvDisplay *synDisp = NULL;

void initDisplay(configuration *cfg) {
  synDisp = new synIvDisplay();

  synDisp->addCfg(cfg, synDisplay::NONE, 1);
  synDisp->addWorldAxes();
  synDisp->drawScene();
  synDisp->viewer->viewAll();
  /*
  synDisp->viewer->setDrawStyle(SoXtViewer::STILL, 
				SoXtViewer::VIEW_HIDDEN_LINE);
				*/
  synDisp->viewer->setDrawStyle(SoXtViewer::INTERACTIVE, 
				SoXtViewer::VIEW_SAME_AS_STILL);
  synDisp->_paused = 1;
  if (recordFrames) {
    synDisp->renderFramesToFiles(animBaseName);
  }
  logPrintf("recordFrames = %d\n", recordFrames);
  synDisp->recording = 0;
}

void updateDisplay(void) {
  synDisp->updateDisplay();
}

void setPause(int state) {
  synDisp->_paused = state;
}

#else
void initDisplay(configuration *cfg) {}
void updateDisplay(void) {}
void setPause(int state) {}
#endif

int initializeUserEvalDB(void) {
  return 1;
}

void main(int argc, char *argv[]) {
  paramParser parser;
  componentDB *compDB = NULL;
  configuration *cfg;
  int i, j;
  serialChain *c;
  initializeDB(initializeEvalDB);
  int addRigidConstraint = 0;
  int addJointConstraints = 0;

  if (argc == 3) compDB = parseComponentFile(argv[2]);
  else compDB = parseComponentFile("componentDB");
  if (!compDB) {
    printf("Error: reading componentDB file %s\n", argc == 3 ? argv[2] :
	   "componentDB");
    exit(-1);
  }

  if (argc > 1) {
    cfg = readConfigurationFile(fopen(argv[1], "r"), compDB);
    if (!cfg) {
      printf("error parsing configuration file %s\n", argv[1]);
      exit(-1);
    }
  } else {
    printf("usage: %s cfg-file [componentDB-file]\n", argv[0]);
    exit(-1);
  }

  double displayDt = 0.03; 
  evaluator *ev = evaluator::createEvaluatorFromFile("constraint.p");

  EVparser.popContext();
  EVparser.QGET_DOUBLE(displayDt);
  EVparser.GET_INT(recordFrames);
  if (recordFrames) {
    EVparser.GET_STRING(animBaseName);
  }
  EVparser.QGET_INT(addRigidConstraint);
  EVparser.QGET_INT(addJointConstraints);
  EVparser.QGET_INT(constraintVerboseLevel);
  EVparser.QGET_INT(constraintUseCorrections);
  EVparser.QGET_INT(constraintApplyImpulses);
  EVparser.QGET_INT(constraintComputeForces);
  
  if (!ev->init(cfg)) {
    exit(-1);
  }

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
    }
  } 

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
  cfg->updatePose();

  initDisplay(cfg);
  updateDisplay();

  // 
  // initialize constraint
  //

  if (configuration::dynamicVerboseLevel >= SO_INFO) {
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

#if 0
  rigid->print();
  rigid->print(1);
  rigid->vDiff->printFlags();
  rigid->omegaDiff->printFlags();
  rigid->fc->printFlags();
  rigid->nc->printFlags();
#endif
  //
  // simulation loop
  //

  double t = 0;

  clock_t start = clock();

#if USE_DISPLAY
  synDisp->recording = recordFrames;
#endif
  while (t < 10.0) {
    int lastSteps = s->numTotalSteps;
    double dt = s->adaptiveStep(displayDt);
    t += dt;
    logPrintf("%g %d\n", dt, s->numTotalSteps-lastSteps);

    updateDisplay();  
  }

  clock_t end = clock();

  printf("elapsed: %g\n", (end-start)/(double)CLOCKS_PER_SEC);
  delete s;
  delete cfg;
  delete compDB;
}
