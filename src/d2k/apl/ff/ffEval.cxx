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

#define D2K_INTERNAL
#include <globals.h> 
#include <configuration.h>
#include <time.h>
#include <paramParser.h>
#include <matrixAux.h>
#include <obstacles.h>
#include <collision.h>
#include <payload.h>
#include <path.h>
#include <solver.h>
#include <ffEval.h>
#include <ffController.h>
#include <ffModules.h>
#include <synDB.h>

DEFINE_CLASS_ID(ffEvaluator);

ffEvaluator::ffEvaluator(void) { 
  ffc = NULL; 
  initTime = 10.0;
  numKinematicPaths = 1;
  useLock = 1;
}

ffEvaluator::~ffEvaluator(void) {
}

int ffEvaluator::readParams(const char *filename) {
  int retval = 1;

  if (!pathEvaluator::readParams(filename)) {
    printf("pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  initTime = simTimeout;
  EVparser.pushContext("ffEvaluator");

  EVparser.QGET_INT(useLock);
  EVparser.QGET_DOUBLE(initTime);
  
  retval &= EVparser.GET_INT(numKinematicPaths);
  EVparser.popContext();

  return retval;
}

int ffEvaluator::postComponentInit(void) {
  int retval = pathEvaluator::postComponentInit();

  ffc = (ffController *)getEvComponentByClassName(ffController, 1);
  
  payload *oru = (payload *)getEvComponentByLabel("ORU");
  payload *sat = (payload *)getEvComponentByLabel("ffSatellite");

  if (cd && oru && sat) {
    if (oru->b && sat->b) {
      oru->b->addIgnoredObject(sat->b);
      sat->b->addIgnoredObject(oru->b);
    } else {
      printf("warning in ffEvaluator::postComponentInit():\n");
      printf("  missing cdBodies for payloads.\n");
    }
  }
  return retval;
}


int ffEvaluator::init(configuration *Cfg) {
  pathEvaluator::init(Cfg);

  for (int i = 0; i < evComponents.n; i++) {
    evComponent *c = getEvComponent(i);
    if (IS_OF_TYPE(c, relativePath, 1)) {
      relativePath *p = (relativePath *)c;
      if (!p->relPayload) {
	p->l = cfg->mech->root;
      }
      p->active = 0;
    } else if (IS_OF_TYPE(c, path, 1)) {
      ((path *)c)->active = 0;
    }
  }
  if (verboseLevel >= SO_INFO) {
    printf("cfg mass: %.1f\n", cfg->computeMass());
  }

  return 1;
}

int ffEvaluator::evaluateConfiguration(void) {
  double displayDt;
  int i, pathnum, reachedEnd;
  timeMetric *tm = NULL;
  linkDeflectionMetric *dm = NULL;
  collisionMetric *cm = NULL;
  int failed = 0;
  clock_t start, end, pstart;
  int dynamicsActive = 0;
  payload *sat = (payload *)getEvComponentByLabel("ffSatellite");
  triple satStartPos;
  double timeout, mass; 
  triple origCG, cg;
  int checkCollisions;


  DEsolver *solver;
  double lastProgressTime;
  
  extern void setMinSV(double);
  displayDt = dt;
  setMinSV(1e-4);

  resetTimer();
  initDisplay();
  updateDisplay(); 


  resetMetrics(&metrics);

  for (i = 0; i < metrics.n; i++) {
    metric *m = getMetric(i);
    if (m->isActive() && IS_OF_TYPE(m, linkDeflectionMetric, 1)) {
      dm = (linkDeflectionMetric *)m;
      printf("Link deflections active.\n");
    } else if (IS_OF_TYPE(m, dynamicPathCompletionMetric, 1)) {
      // turn on dynamics if we're using dynamicPathCompletion.
      dynamicsActive = m->isActive();
      printf("Dynamics active.\n");
    } else if (IS_OF_TYPE(m, collisionMetric, 1)) {
      cm = (collisionMetric *)m;
    } else if (IS_OF_TYPE(m, timeMetric, 1)) {
      tm = (timeMetric *)m;
    }
  }
  if (metrics.n == 0) dynamicsActive = 1;

  ffc->singularCount = 0;
  ffc->lastTime = -1;
    
  cfg->setChainCost(simChainCost);
  cfg->setBaseCost(baseCost);
  cfg->gravity = 0;  
    
  if (cd && (cm || metrics.n == 0) && cd->active) {
    checkCollisions = 1;
    printf("using collision detection.\n");
  }

  solver = dynSolver;
  solver->useDynamics = 0;
  solver->setController(ffc); 

  cfg->initializeDynamics();
    
  currentTime = 0;
  solver->reset();

  for (i = 0; i < metrics.n; i++) {
    metric *m = getMetric(i);
    if (m->isActive()) m->reset();
    else m->setToWorst();
  }

  if (dm && dm->active) {
    cfg->computeLockedTorques = 1;
  } else {
    cfg->computeLockedTorques = 0;
  }

  // make sure state is consistent
  //cfg->updateState();

  start = clock();
  timeout = initTime;

  for (pathnum = 0; pathnum < numBasePoses; pathnum++) {
    pstart = clock();
    *cfg->vel = 0;
    *cfg->acc = 0;
    cfg->updatePose();
    satStartPos = sat->l->x;

    if (pathnum == numKinematicPaths) {
      // finished moving arms to initial pose
      solver = dynSolver;
      solver->useDynamics = dynamicsActive;
      solver->setController(ffc);
      cfg->updatePose(originOrientation, origin);
      timeout = simTimeout;
    }

    for (i = 0; i < cfg->numEndPoints(); i++) {
      genericPath *oldPath = cfg->getEndPoint(i)->p;
      if (oldPath) oldPath->active = 0;
    }

    for (i = 0; i < numPaths(pathnum); i++) {
      genericPath *p = getPath(pathnum, i);
      if (p) {
	cfg->setToolPath(p->endPtNum, p);
	p->reset();
	p->active = 1;
	if (useLock) cfg->setLockFromEndpoint(p->endPtNum, 0, 1);
      }
    }
    for (i = 0; i < cfg->numEndPoints(); i++) {
      endPointRec *pt = cfg->getEndPoint(i);
      if ((!pt->p && pathnum == 0) || (pt->p && pt->p->pathNum < pathnum)) {
	//pt->p->active = 0;
	//pt->useAppliedForce = 0;
	pt->tipForce = pt->tipTorque = 0;

	cfg->setToolPath(i, NULL);
	if (useLock) cfg->setLockFromEndpoint(i, 1, 1);
      }
    }

    reachedEnd = 0;
  
    int firstTime = 1;

    if (!failed) do {
      solver->adaptiveStep(displayDt);
      currentTime = solver->currentTime;

      if (pathnum >= numKinematicPaths ) {
	// only apply metrics after kinematic paths
	if (checkCollisions) cd->checkCollisions();
	if (dm && dm->active) {
	  if (!cfg->computeDeflections()) {
	    logError("skyEvaluator::followPath");
	    logPrintf("  cfg->computeDeflections() failed.\n");
	  }
	}

	applyMetrics(&metrics, this, 0, 1);
	if (verboseLevel >= SO_DEBUG) {
	  if (firstTime) {
	    cfg->computeCG(mass, origCG);
	    firstTime = 0;
	  } else {
	    cfg->computeCG(mass, cg);
	    printf("%g\n", abs(cg-origCG));
	  }
	}
      } else if (pathnum > 0 && cm) {
	// still check collisions & update collisionMetric on all but
	// the first path
	if (checkCollisions) cd->checkCollisions();
	cm->evaluate(this);
      }
      reachedEnd = 1;

      for (i = 0; i < numPaths(pathnum); i++) {
	genericPath *p = getPath(pathnum, i);
	if (p && !p->reachedEnd) {
	  reachedEnd = 0;
	  break;
	}
      }
      if (updateDisplay()) break;
      if (solver->madeProgress) lastProgressTime = solver->currentTime;
      if (dynamicsActive && abs(sat->l->x - satStartPos) > 0.5) {
	reachedEnd = 0;
	failed = 1;
	if (verboseLevel >= SO_INFO) {
	  printf("too much satellite motion from instability.\n");
	}
	break;
      }
    } while (!reachedEnd && /*solver->madeProgress &&*/ 
	     (solver->currentTime - lastProgressTime < 1.0) &&
	     solver->currentTime < timeout && !checkTimeout() && 
	     ctrl->singularCount < 30);
 
    if (!reachedEnd) {
      failed = 1;
      if (verboseLevel >= SO_INFO) {
	printf("Couldn't complete path.\n");
	printf("  madeProgress: %d\n", solver->madeProgress);
	printf("  currentTime: %g  timeout: %g\n", 
	       solver->currentTime, simTimeout);
	printf(" 	 singularCount: %d\n", ctrl->singularCount);
	printf("  checkTimeout(): %d\n", checkTimeout());
      }
    }
    
    // apply non-state-dependent metrics at end of path
    applyMetrics(&metrics, this, 1, 0);
    end = clock();
    if (verboseLevel >= SO_INFO) {
      printf("path time: %.3f seconds\n", (end-pstart)/(float)CLOCKS_PER_SEC);
    }
  }

  end = clock();
  double evalTime = (end-start)/(double)CLOCKS_PER_SEC;
  if (verboseLevel >= SO_INFO) {
    printf("eval time: %.3f seconds\n", evalTime);
    printf("sim time:  %.3f seconds\n", solver->currentTime);
    printf("ratio: %.3f (sim/real)\n", solver->currentTime/evalTime); 
  }
  if (failed) {
    if (verboseLevel >= SO_INFO) {
      printf("setting time to max.\n");
    }
    fflush(stdout);
    if (tm) tm->setToWorst();
  } else {
    if (tm) tm->elapsed = solver->currentTime;
  }

  dynSolver->printNumSteps(stdout);

  cleanupDisplay();

  return 1;
}

int initializeUserEvalDB(void) {
  printf("Adding free-flyer types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, ffBase, NULL);
  ADD_DB_TYPE(module, MEETool, NULL);
  ADD_DB_TYPE(evaluator, ffEvaluator, NULL);
  return 1;
} 

MAKE_C_DB_COVER(Eval);


