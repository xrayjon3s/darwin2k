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

#include <evlocal.h>
#pragma hdrstop

#include <time.h>
#include <pathEvaluator.h>
#include <paramParser.h>
#include <matrixAux.h>
#include <obstacles.h>
#include <collision.h>
#include <payload.h>
#include <path.h>
#include <sriController.h>
#include <solver.h>
#include <motionPlanner.h>

DEFINE_CLASS_ID(pathEvaluator);

pathEvaluator::pathEvaluator(void) {
  mp = NULL; // allocated as needed in evaluateConfiguration();
  ctrl = NULL;
  cd = NULL;
  dynSolver = NULL;
  kinSolver = NULL;

  useDynamicSimulation = 0;
 
  doBaseMoves = 0;
  baseFixed = 0;
  baseCost = 1.0;                 // during normal motion
  simChainCost = 1.0;             // during normal motion
  chainCost = 1.0;                // while finding base pose
  posThresh[0] = 0.1;
  posThresh[1] = 0.001;
  posThresh[2] = 0.001;

  orientationThresh[0] = 1.0*M_PI/180.0;
  orientationThresh[1] = 0.1*M_PI/180.0;
  orientationThresh[2] = 0.01*M_PI/180.0;

  numEndPoints = 0;

  origin = triple(0, 0, 0);
  originOrientation = quaternion(1, 0, 0, 0);

  startState = NULL;
  basePose = NULL;
}

pathEvaluator::~pathEvaluator(void) {
  for (int i = 0; i < paths.n; i++) {
    ptrList *l = (ptrList *)(paths.list[i]);
    delete l;
  }
}

//////////////////////////////////////////////////////////////////////
//
//  void pathEvaluator::init(configuration *Cfg) - allocates memory
//    used only for each evaluation
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::init(configuration *Cfg) {
  int i;

  int retval = evaluator::init(Cfg);

  startState = new vector *[numBasePoses];
  basePose = new double *[numBasePoses];

  for (i = 0; i < numBasePoses; i++) {
    basePose[i] = new double[6];
    startState[i] = new vector(cfg->stateSize);
  }

  normalize(originOrientation);
  cfg->updatePose(originOrientation, origin);
  
  cfg->getBase()->fixed = baseFixed;
  cfg->getBase()->cost = baseCost;

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int pathEvaluator::setVariables(const ptrList *taskParams);
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::setVariables(const ptrList *taskParams) {
  int retval = evaluator::setVariables(taskParams);

  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam = 
      (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "originPosX")) {
      origin(0) = p->val;
    } else if (!strcmp(varname, "originPosY")) {
      origin(1) = p->val;
    } else if (!strcmp(varname, "originPosZ")) {
      origin(2) = p->val;
    } else if (!strcmp(varname, "originOrientationR")) {
      originOrientation.r = p->val;
    } else if (!strcmp(varname, "originOrientationI")) {
      originOrientation.i = p->val;
    } else if (!strcmp(varname, "originOrientationJ")) {
      originOrientation.j = p->val;
    } else if (!strcmp(varname, "originOrientationK")) {
      originOrientation.k = p->val;
    } else if (!strcmp(varname, "originHeading")) {
      double ang = p->val*M_PI/180;
      originOrientation = quaternion(cos(ang/2), sin(ang/2)*triple(0, 0, 1));
    }
  }

  normalize(originOrientation);
  cfg->updatePose(originOrientation, origin);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// pathEvaluator::cleanup(void) - deletes data structures 
//   allocated by init()
//   at the beginning of each simulation.  doesn't delete stuff like
//   paths, which aren't allocated each run.
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::cleanup(void) {
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  in pathEvaluator::cleanup()\n");
  }
  for (int i = 0; i < numBasePoses; i++) {
    if (basePose) delete [] basePose[i];
    if (startState) delete startState[i];
  }
  if (basePose) delete [] basePose;
  if (startState) delete [] startState;

  startState = NULL;
  basePose = NULL;

  return evaluator::cleanup();
}

int pathEvaluator::readParams(const char *filename) {
  char str[40];
  int retval = 1;
  
  if (!evaluator::readParams(filename)) {
    logError("pathEvaluator::readParams");
    logPrintf("  evaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  EVparser.pushContext("pathEvaluator");

  retval &= EVparser.GET_INT(useDynamicSimulation);
  retval &= EVparser.GET_INT(numEndPoints);
  retval &= EVparser.GET_INT(numBasePoses);

  EVparser.getInt("doBaseMoves", doBaseMoves);
  EVparser.getInt("baseFixed", baseFixed);
  EVparser.getDouble("baseCost", baseCost);
  EVparser.getDouble("simChainCost", simChainCost);
  EVparser.getDouble("chainCost", chainCost);

  if (!baseFixed) {
    for (int i = 0; i < 3; i++) {
      sprintf(str, "posThresh%d", i);
      EVparser.getDouble(str, posThresh[i]);
      
      sprintf(str, "orientationThresh%d", i);
      EVparser.getDouble(str, orientationThresh[i]);
    }
  }

  EVparser.getDouble("originPosX", origin(0));
  EVparser.getDouble("originPosY", origin(1));
  EVparser.getDouble("originPosZ", origin(2));

  EVparser.getDouble("originOrientationR", originOrientation.r);
  EVparser.getDouble("originOrientationI", originOrientation.i);
  EVparser.getDouble("originOrientationJ", originOrientation.j);
  EVparser.getDouble("originOrientationK", originOrientation.k);
  
  EVparser.popContext();

  return retval;
}

int pathEvaluator::postComponentInit(void) {
  int i;
  
  cd = (collisionDetector *)getEvComponentByLabel("collisionDetector");
  if (!cd) {
    cd = (collisionDetector *)getEvComponentByClassName(collisionDetector, 1);
  }
  mp = (motionPlanner *)getEvComponentByClassName(motionPlanner, 1);
  ctrl = (sriController *)getEvComponentByClassName(sriController, 1);
  kinSolver = (DEsolver *)getEvComponentByLabel("kinematicSolver"); 
  dynSolver = (DEsolver *)getEvComponentByLabel("dynamicSolver");
  mpSolver = (DEsolver *)getEvComponentByLabel("plannerSolver");
  
  if (!kinSolver) kinSolver = dynSolver;
  if (!dynSolver) dynSolver = kinSolver;
  if (!mpSolver) mpSolver = kinSolver;
  if (!ctrl) {
    logError("pathEvaluator::postComponentInit");
    logPrintf("  sriController required.\n");
    return 0;
  }

  if (!dynSolver || !kinSolver) {
    logError("pathEvaluator::postComponentInit");
    logPrintf("  no DEsolver specified for kinSolver or dynSolver\n");
    return 0;
  }

  ptrList tempPaths;
  getEvComponentsByClassName(path, &tempPaths, 1);

  for (i = 0; i < numBasePoses; i++) {
    ptrList *l = new ptrList(numEndPoints);
    paths.addPtr(l);
    l->n = numEndPoints;
    bzero(l->list, l->n*sizeof(void *));
  }

  for (i = 0; i < tempPaths.n; i++) {
    path *p = (path *)(tempPaths.list[i]);
    if (p->pathNum < numBasePoses) {
      ptrList *l = (ptrList *)(paths.list[p->pathNum]);
      l->list[p->endPtNum] = p;
    } else {
      logError("pathEvaluator::postComponentInit");
      logPrintf("  path %s->pathNum = %d, which is greater than numBasePoses [%d].\n",
	     p->label, p->pathNum, numBasePoses);
      return 0;
    }
  }

  return 1;
}

int pathEvaluator::findBasePoses(void) {
  int i, j;
  int reachedStart;
  double lastDt;
  double lastProgressTime;
  
  cfg->trackEndpointChanges = 1;

  vector *initPose = cfg->mech->allocateStateVector();
  cfg->mech->saveState(*initPose);

  //
  // find base pose
  //
  lastProgressTime = 0;
  for (i = 0; i < numBasePoses; i++) {
    cfg->mech->setState(*initPose);
    // set tool paths
    for (j = 0; j < numPaths(i); j++) { 
      genericPath *p = getPath(i, j);
      p->reset();
      cfg->setToolPath(p->endPtNum, p);
    }
    
    if (!cfg->getBase()->isFixed()) {
      //
      // first, allow only base movement
      //
      ctrl->setMode(sriController::FIND_BASE_POSE);
      //ctrl->minRate = posThresh[0];
      ctrl->lastTime = -1;
      cfg->setBaseCost(baseCost);
    
      do {
	lastDt = kinSolver->adaptiveStep(dt);
	updateDisplay();
	reachedStart = 1;
	for (j = 0; j < numPaths(i); j++) {
	  if (!getPath(i, j)->reachedStart) {
	    reachedStart = 0;
	    break; 
	  }
	}
	if (kinSolver->madeProgress) lastProgressTime = kinSolver->currentTime;
      } while ((cfg->dposition/lastDt > posThresh[0] || 
		cfg->dorientation/lastDt > orientationThresh[0] ||
		kinSolver->madeProgress) &&
	       (kinSolver->currentTime - lastProgressTime < 1.0) &&
	       kinSolver->currentTime < simTimeout &&
	       !checkTimeout() &&
	       !reachedStart && ctrl->singularCount < 10);
    }



    //	
    // now, allow base motion and serial chain motion
    //
    
    cfg->setBaseCost(1.0);
    ctrl->setMode(sriController::FIND_MECH_POSE);
    if (cfg->getBase()->isFixed()) {
      cfg->setChainCost(1.0);
    } else {
      cfg->setChainCost(chainCost);
    }
    //ctrl->minRate = posThresh[0];
    ctrl->lastTime = -1;

    do {
      lastDt = kinSolver->adaptiveStep(dt);
      updateDisplay();
      reachedStart = 1;
      for (j = 0; j < numPaths(i); j++) {
	if (!getPath(i, j)->reachedStart) {
	  reachedStart = 0;
	  break;
	}
      }
      if (kinSolver->madeProgress) lastProgressTime = kinSolver->currentTime;
    } while ((cfg->dposition/lastDt > posThresh[1] || 
	      cfg->dorientation/lastDt > orientationThresh[1] ||
	     kinSolver->madeProgress) &&
	     (kinSolver->currentTime - lastProgressTime < 1.0) &&
	     kinSolver->currentTime < simTimeout &&
	     !checkTimeout() && 
	     !reachedStart && ctrl->singularCount < 10);
    
    if (!reachedStart) {
      if (verboseLevel >= SO_INFO) {
	logPrintf("  vel:   %g  thresh: %g\n", cfg->dposition/lastDt, 
		  posThresh[1]);
	logPrintf("  omega: %g  thresh: %g\n", cfg->dorientation/lastDt, 
		  orientationThresh[1]);
	logPrintf("  madeProgress: %d\n", kinSolver->madeProgress);
	logPrintf("  singularCount: %d\n", ctrl->singularCount);
	logPrintf("  checkTimeout(): %d\n", checkTimeout());
      }
      delete initPose;
      return i;
    }
    if (isNan(cfg->mech->root->x)) {
      logWarning("pathEvaluator::findBasePose");
      logPrintf("Couldn't find base pose--NaN\n");
      delete initPose;
      return i;
    }

    cfg->getState(startState[i]->elem(), 0);

    ((baseModule *)(cfg->base))->getKinematicState(basePose[i]);
  }

  delete initPose;

  return i;
}


int pathEvaluator::evaluateConfiguration(void) {
  double displayDt;
  int i, pathnum, reachedEnd;
  vector jointCmds;
  double stability, actualDt;
  timeMetric *tm = NULL;
  dynamicPathCompletionMetric *dpc = NULL;
  stabilityMetric *sm = NULL;
  linkDeflectionMetric *dm = NULL;
  int foundPoses = 0;
  int failed = 0;
  int poseForPath = 0;
  clock_t c0, c1, c2, c3;
  int dynamicsActive;
  DEsolver *solver;
  vector currentState;
  double lastProgressTime;
  
  extern void setMinSV(double);

  displayDt = dt;

  setMinSV(1e-4);

  resetTimer();

  initDisplay();
  updateDisplay(); 

  solver = kinSolver;
  solver->setController(ctrl);

  c0 = clock();
  foundPoses = findBasePoses();
  resetMetrics(&metrics);

  currentState.resize(cfg->stateSize);

  if (foundPoses == 0) {
    if (verboseLevel >= SO_INFO) logPrintf("Couldn't find initial pose.\n");
    for (i = 0; i < metrics.n; i++) {
      metric *m = getMetric(i);
      m->setToWorst();
    }
    return 1;
  }  
  c1 = clock();

  for (i = 0; i < metrics.n; i++) {
    metric *m = getMetric(i);
    if (m->isActive() && IS_OF_TYPE(m, stabilityMetric, 1)) { 
      sm = (stabilityMetric *)m;
    } else if (m->isActive() && IS_OF_TYPE(m, linkDeflectionMetric, 1)) {
      dm = (linkDeflectionMetric *)m;
    } else if (IS_OF_TYPE(m, dynamicPathCompletionMetric, 1)) {
      // turn off dynamics if we're not using dynamicPathCompletion.
      dynamicsActive = m->isActive();
      dpc = (dynamicPathCompletionMetric *)m;
    } else if (IS_OF_TYPE(m, timeMetric, 1)) {
      tm = (timeMetric *)m;
    }
  }

  ctrl->singularCount = 0;
  cfg->trackEndpointChanges = 1;
  //ctrl->minRate = posThresh[2]/10;
  ctrl->lastTime = -1;
  solver->currentTime = 0;
    
  cfg->setChainCost(simChainCost);
  cfg->setBaseCost(baseCost);
    
  if (foundPoses < numBasePoses) {
    failed = 1;
  } 

  if (cd) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("using collision detection.\n");
    }
  }

  if (useDynamicSimulation) {
    dynamicsActive = 1;
  }

  int numPasses = useDynamicSimulation && dynamicsActive ? 2 : 1;

  int pass;
  for (pass = 0; pass < numPasses && !failed; pass++) {
    // NOTE: pass == 1  iff  we're currently doing dynamic simulation
    // (this is used as a test in several places)

    if (dpc) dpc->setToWorst();

    if (pass == 1) {
      solver = dynSolver;
      solver->useDynamics = 1;
      if (dynSolver != kinSolver) solver->setController(ctrl); 
      if (useDynamicSimulation) {
	// by default, dynamics are active if useDynamicSimulation is true
	cfg->initializeDynamics();
      }
    }
    
    solver->reset();

    for (i = 0; i < metrics.n; i++) {
      metric *m = getMetric(i);
      if (m->isActive()) m->reset();
      else m->setToWorst();
    }


    for (pathnum = 0; pathnum < numBasePoses; pathnum++) {
      if (pathnum < foundPoses) {
	if (verboseLevel >= SO_INFO) {
	  logPrintf("base pose %d\n", pathnum);
	}
	*cfg->vel = 0;
	*cfg->acc = 0;

	cfg->setState(startState[pathnum]->elem(), 0); 

	if (ctrl->mode != sriController::NORMAL) {
	  ctrl->setMode(sriController::NORMAL);
	}
	poseForPath = 1;
      } else {
	poseForPath = 0;
	failed = 1;
      }

      for (i = 0; i < numPaths(pathnum); i++) {
	genericPath *p = getPath(pathnum, i);
	cfg->setToolPath(p->endPtNum, p);
#if 0
	if (p->usePayload && p->pl) {
	  endPointRec *endPt = cfg->getEndPoint(p->endPtNum);
	  endPt->usePayload = 1;
	  endPt->pl = p->pl;
	  if (!p->pl->alignConnectorToPose(endPt->xworld, endPt->qworld, 
					   p->payloadConnectorID)) {
	    logError("pathEvaluator::evaluateConfiguration");
	    logPrintf("  couldn't align payload %s to tool %d\n",
		   p->pl->label, p->endPtNum);
	  } 
	}
#endif 
	p->reset();
      }

      reachedEnd = 0;
  
      if (poseForPath) do {
	actualDt = solver->adaptiveStep(displayDt);
	currentTime = solver->currentTime;

	if (cd) cd->checkCollisions();
	if (pass == 0) cfg->computeTorques();
	if (dm && dm->active) {
	  if (!cfg->computeDeflections()) {
	    logError("skyEvaluator::followPath");
	    logPrintf("  cfg->computeDeflections() failed.\n");
	  }
	}

	applyMetrics(&metrics, this, 0, 1);

	if (cfg->getBase()->isFixed() == 0) {
	  if (sm) stability = sm->val[sm->len-1];
	  else stability = cfg->computeEnergyStability();
	} else stability = 1;

	reachedEnd = 1;
	for (i = 0; i < numPaths(pathnum); i++) {
	  if (!getPath(pathnum, i)->reachedEnd) { 
	    reachedEnd = 0;
	    break;
	  }
	}
	if (updateDisplay()) break;
	if (solver->madeProgress) lastProgressTime = solver->currentTime;
      } while (!reachedEnd && 
	       (cfg->dposition/actualDt > posThresh[2] || 
		cfg->dorientation/actualDt > orientationThresh[2] ||
		solver->madeProgress) &&
	       (solver->currentTime - lastProgressTime < 1.0) &&
	       solver->currentTime < simTimeout && !checkTimeout() && 
	       ctrl->singularCount < 30 && stability > 0);

      if (!reachedEnd) {
	failed = 1;
	if (verboseLevel >= SO_INFO) {
	  logPrintf("Couldn't complete path.\n");
	  logPrintf("  vel:   %g  thresh: %g\n", cfg->dposition/actualDt, 
		    posThresh[2]);
	  logPrintf("  omega: %g  thresh: %g\n", cfg->dorientation/actualDt, 
		    orientationThresh[2]);
	  logPrintf("  madeProgress: %d\n", solver->madeProgress);
	  logPrintf("  currentTime: %g  timeout: %g\n", 
		    solver->currentTime, simTimeout);
	  logPrintf("  singularCount: %d  stability: %g\n",
		    ctrl->singularCount, stability);
	  logPrintf("  checkTimeout(): %d\n", checkTimeout());
	}
      }

#if 0
      //
      // move to next base position if cfg hasn't failed yet
      //
      if (!failed && doBaseMoves && pathnum < foundPoses-1) {
	// get current joint state 
	cfg->getState(currentState, 0);

	//	
	//	 plan base motion between paths
	//		
	baseModule *base = (baseModule *)cfg->base;
	if (mp) {
	  //
	  // use motion planner to plan base motion
	  //
	  double baseStartState[6];
	  double actualDt;
	  mp->allocateMaps();
	
	  // get initial state and plan path
	  base->getKinematicState(baseStartState);
	  ptrList *cmds = mp->planPath(baseStartState, basePose[pathnum+1]);

	  if (cmds) {
	    // compute differential joint commands
	    jointCmds = (cfgState[pathnum+1] - cfgState[pathnum])/
	      cmds->n;
	  
	    while (!ctrl->moveToState(cmds, jointCmds, actualDt) &&
		   solver->currentTime < simTimeout && 
		   ctrl->singularCount < 50 && !checkTimeout()) { 
	      if (updateDisplay()) {
		failed = 1;
		break;
	      }
	      if (pass == 0) cfg->computeTorques();
	      if (dm) cfg->computeDeflections();
	      currentTime = solver->currentTime;
	      applyMetrics(&metrics, this, 0, 1);
	      if (sm) stability = sm->val[sm->len-1];
	      else stability = cfg->computeEnergyStability();
	      if (stability <= 0) {
		if (verboseLevel >= SO_INFO) {
		  logPrintf("tipover\n");
		}
		failed = 1;
		break;
	      }
	    }
	    delete cmds;
	  } else {
	    if (verboseLevel >= SO_INFO) {
	      logPrintf("Couldn't find path.\n");
	    }
	    failed = 1;
	  }
	} else {
	  if (verboseLevel >= SO_WARNING) {
	    logWarning("pathEvaluator::evaluateConfiguration");
	    logPrintf("  no motion planner, but base is not free-flying.\n");
	}
      }
#endif

      // apply non-state-dependent metrics at end of path
      if (pass == 0) cfg->computeTorques();
      if (dm) cfg->computeDeflections();
      applyMetrics(&metrics, this, 1, 0);
    }
    if (pass == 0) c2 = clock();
    else c3 = clock();
  }

  if (failed) {
    if (verboseLevel >= SO_INFO) logPrintf("setting time to max.\n");
    if (tm) tm->setToWorst();
  } else {
    if (tm) tm->elapsed = solver->currentTime;
  }

  if (verboseLevel >= SO_INFO) {
    kinSolver->printNumSteps(logFP);
    if (dynSolver != kinSolver) dynSolver->printNumSteps(logFP);
    if (mpSolver != kinSolver) mpSolver->printNumSteps(logFP);

    logPrintf("findBasePoses: %g seconds\n", (c1-c0)/(double)CLOCKS_PER_SEC);
    logPrintf("eval:          %g seconds\n", (c2-c1)/(double)CLOCKS_PER_SEC);
    if (pass == 1) {
      // no dynamic simulation
      logPrintf("total:         %g seconds\n", (c2-c0)/(double)CLOCKS_PER_SEC);
    } else {
      logPrintf("dynamic eval:  %g seconds\n", (c3-c2)/(double)CLOCKS_PER_SEC);
      logPrintf("total:         %g seconds\n", (c3-c0)/(double)CLOCKS_PER_SEC);
    }
  }
  cleanupDisplay();

  return 1;
}






