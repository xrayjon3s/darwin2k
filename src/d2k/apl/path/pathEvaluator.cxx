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
//   $Id: pathEvaluator.cxx,v 1.7 2003/03/01 18:06:17 xrayjones Exp $
//
// Change history:
//   $Log: pathEvaluator.cxx,v $
//   Revision 1.7  2003/03/01 18:06:17  xrayjones
//   updated
//
//   Revision 1.6  2003/02/12 21:16:55  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.5  2002/02/06 02:34:47  xrayjones
//   Fixed bug
//
//   Revision 1.4  2002/01/31 07:51:44  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.3  2002/01/30 03:55:52  xrayjones
//   Lots of changes
//
//   Revision 1.2  2002/01/29 08:10:15  xrayjones
//   Reorganization
//
//   Revision 1.1  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.19  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.18  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.17  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <paramParser.h>
#include <darwin2k.h>
#include <time.h>
#include <pathEvaluator.h>
#include <matrixAux.h>
#include <collision.h>
#include <path.h>
#include <sriController.h>
#include <metrics.h>

DEFINE_CLASS_ID(pathEvaluator);

pathEvaluator::pathEvaluator(void) {
  ctrl = NULL;
  cd = NULL;

  findPosesForPaths = 1;
  doBaseMoves = 0;
  baseFixed = 0;
  baseCost = 1.0;      // during normal motion
  simChainCost = 1.0;  // during normal motion
  chainCost = 1.0;     // while finding base pose
  posThresh[0] = 0.1;
  posThresh[1] = 0.001;
  posThresh[2] = 0.001;

  orientationThresh[0] = 1.0 * M_PI / 180.0;
  orientationThresh[1] = 0.1 * M_PI / 180.0;
  orientationThresh[2] = 0.01 * M_PI / 180.0;

  numEndPoints = 0;

  origin = triple(0, 0, 0);
  originOrientation = quaternion(1, 0, 0, 0);

  startState = NULL;
  basePose = NULL;
}

pathEvaluator::~pathEvaluator(void) {
  for (int i = 0; i < isize(paths); i++) {
    std::vector<genericPath *> *l = paths[i];
    delete l;
  }
}

//////////////////////////////////////////////////////////////////////
//
//  void pathEvaluator::init(std::vector<configuration *> *Cfgs) - allocates
//  memory
//    used only for each evaluation
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::init(std::vector<configuration *> *Cfgs) {
  int i, retval = 1;

  if (!evaluator::init(Cfgs)) return 0;

  startState = new vector *[numBasePoses];
  basePose = new double *[numBasePoses];

  for (i = 0; i < numBasePoses; i++) {
    basePose[i] = new double[6];
    startState[i] = new vector(cfg->mech->stateSize);
  }

  normalize(originOrientation);
  cfg->updatePose(originOrientation, origin);

  cfg->getBase()->cost = baseCost;

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int pathEvaluator::setVariables(const std::vector<param *> *taskParams);
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = evaluator::setVariables(taskParams);

  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "originPosX")) {
      origin(0) = p->val;
    } else if (!strcmp(varname, "originPosY")) {
      origin(1) = p->val;
    } else if (!strcmp(varname, "originPosZ")) {
      origin(2) = p->val;
    } else if (!strcmp(varname, "originOrientationR")) {
      originOrientation.w() = p->val;
    } else if (!strcmp(varname, "originOrientationI")) {
      originOrientation.x() = p->val;
    } else if (!strcmp(varname, "originOrientationJ")) {
      originOrientation.y() = p->val;
    } else if (!strcmp(varname, "originOrientationK")) {
      originOrientation.z() = p->val;
    } else if (!strcmp(varname, "originHeading")) {
      double ang = p->val * M_PI / 180;
      originOrientation =
          quaternion(cos(ang / 2), sin(ang / 2) * triple(0, 0, 1));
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
    if (basePose) delete[] basePose[i];
    if (startState) delete startState[i];
  }
  if (basePose) delete[] basePose;
  if (startState) delete[] startState;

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

  theSimParser.pushContext("pathEvaluator");

  retval &= theSimParser.GET_INT(numEndPoints);
  retval &= theSimParser.GET_INT(numBasePoses);

  theSimParser.getInt("findPosesForPaths", findPosesForPaths);
  theSimParser.getInt("doBaseMoves", doBaseMoves);
  theSimParser.getInt("baseFixed", baseFixed);
  theSimParser.getDouble("baseCost", baseCost);
  theSimParser.getDouble("simChainCost", simChainCost);
  theSimParser.getDouble("chainCost", chainCost);

  if (!baseFixed) {
    for (int i = 0; i < 3; i++) {
      sprintf(str, "posThresh%d", i);
      theSimParser.getDouble(str, posThresh[i]);

      sprintf(str, "orientationThresh%d", i);
      theSimParser.getDouble(str, orientationThresh[i]);
    }
  }

  theSimParser.getDouble("originPosX", origin(0));
  theSimParser.getDouble("originPosY", origin(1));
  theSimParser.getDouble("originPosZ", origin(2));

  theSimParser.getDouble("originOrientationR", originOrientation.w());
  theSimParser.getDouble("originOrientationI", originOrientation.x());
  theSimParser.getDouble("originOrientationJ", originOrientation.y());
  theSimParser.getDouble("originOrientationK", originOrientation.z());

  theSimParser.popContext();

  return retval;
}

int pathEvaluator::postComponentCreationHook(void) {
  int i;

  cd = (collisionDetector *)getComponentByLabel("collisionDetector");
  if (!cd) {
    cd = getComponentByType(collisionDetector, 1);
  }
  ctrl = getComponentByType(sriController, 1);

  if (!ctrl) {
    logError("pathEvaluator::postComponentCreationHook");
    logPrintf("  sriController required.\n");
    return 0;
  }

  std::vector<d2kComponent *> tempPaths;
  getComponentsByType(path, &tempPaths, 1);

  for (i = 0; i < numBasePoses; i++) {
    paths.push_back(new std::vector<genericPath *>(numEndPoints));
  }

  for (i = 0; i < isize(tempPaths); i++) {
    path *p = (path *)(tempPaths[i]);
    if (p->pathNum < numBasePoses) {
      std::vector<genericPath *> *l = paths[p->pathNum];
      (*l)[p->endPtNum] = p;
    } else {
      logError("pathEvaluator::postComponentCreationHook");
      logPrintf(
          "  path %s->pathNum = %d, which is greater than numBasePoses [%d].\n",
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
  int madeProgress;

  if (!findPosesForPaths) {
    return numBasePoses;
  }

  vector *initPose = new vector(cfg->mech->stateSize);
  cfg->mech->getState(initPose->elem(), NULL);

  //
  // find base pose
  //
  lastProgressTime = 0;
  for (i = 0; i < numBasePoses; i++) {
    cfg->mech->setState(initPose->elem(), NULL);
    // set tool paths
    for (j = 0; j < numPaths(i); j++) {
      genericPath *p = getPath(i, j);
      p->reset();
      setToolPath(cfg, p->endPtNum, p);
    }

    if (cfg->getBase()->baseType != baseModule::FIXED_BASE) {
      //
      // first, allow only base movement
      //
      ctrl->setMode(sriController::FIND_BASE_POSE);
      // ctrl->minRate = posThresh[0];
      ctrl->lastTime = -1;
      cfg->setBaseCost(baseCost);

      do {
        lastDt = ds->stepForward(dt);
        updateDisplay();
        reachedStart = 1;
        for (j = 0; j < numPaths(i); j++) {
          if (!getPath(i, j)->reachedStart) {
            reachedStart = 0;
            break;
          }
        }
        madeProgress = 0;
        if (ctrl->madeProgress(ds->currentTime())) {
          lastProgressTime = ds->currentTime();
          madeProgress = 1;
        }
      } while ((ds->currentTime() - lastProgressTime < 1.0) &&
               ds->currentTime() < simTimeout && !checkTimeout() &&
               !reachedStart && ctrl->singularCount < 10);
    }

    //
    // now, allow base motion and serial chain motion
    //

    cfg->setBaseCost(1.0);
    ctrl->setMode(sriController::FIND_MECH_POSE);
    if (cfg->getBase()->baseType == baseModule::FIXED_BASE) {
      cfg->setChainCost(1.0);
    } else {
      cfg->setChainCost(chainCost);
    }
    // ctrl->minRate = posThresh[0];
    ctrl->lastTime = -1;

    do {
      lastDt = ds->stepForward(dt);
      updateDisplay();
      reachedStart = 1;
      for (j = 0; j < numPaths(i); j++) {
        if (!getPath(i, j)->reachedStart) {
          reachedStart = 0;
          break;
        }
      }
      madeProgress = 0;
      if (ctrl->madeProgress(ds->currentTime())) {
        lastProgressTime = ds->currentTime();
        madeProgress = 1;
      }
    } while ((ds->currentTime() - lastProgressTime < 1.0) &&
             ds->currentTime() < simTimeout && !checkTimeout() &&
             !reachedStart && ctrl->singularCount < 10);

    if (!reachedStart) {
      if (verboseLevel >= SO_INFO) {
        logPrintf("  madeProgress: %d\n", madeProgress);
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

    cfg->mech->getState(startState[i]->elem(), 0);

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
  vector currentState;
  double lastProgressTime;
  int madeProgress;

  extern void setMinSV(double);

  displayDt = dt;

  setMinSV(1e-4);

  resetTimer();

  updateDisplay();

  c0 = clock();
  foundPoses = findBasePoses();
  resetMetrics(&metrics);

  currentState.resize(cfg->mech->stateSize);

  if (foundPoses == 0) {
    if (verboseLevel >= SO_INFO) logPrintf("Couldn't find initial pose.\n");
    for (i = 0; i < isize(metrics); i++) {
      metric *m = getMetric(i);
      m->setToWorst();
    }
    return 1;
  }
  c1 = clock();

  for (i = 0; i < isize(metrics); i++) {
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
  // ctrl->minRate = posThresh[2]/10;
  ctrl->lastTime = -1;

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

  int numPasses = useDynamicSimulation && dynamicsActive ? 2 : 1;

  int pass;
  for (pass = 0; pass < numPasses && !failed; pass++) {
    // NOTE: pass == 1  iff  we're currently doing dynamic simulation
    // (this is used as a test in several places)

    if (dpc) dpc->setToWorst();

    if (pass == 1) {
      ds->setMode(dynamicSystem::DYNAMIC);
    }

    ds->reset();

    for (i = 0; i < isize(metrics); i++) {
      metric *m = getMetric(i);
      if (m->isActive())
        m->reset();
      else
        m->setToWorst();
    }

    lastProgressTime = ds->currentTime();
    for (pathnum = 0; pathnum < numBasePoses; pathnum++) {
      // clear paths
      for (i = 0; i < cfg->numEndPoints(); i++) {
        setToolPath(cfg, i, NULL);
      }

      if (pathnum < foundPoses) {
        if (verboseLevel >= SO_INFO) {
          logPrintf("base pose %d\n", pathnum);
        }
        if (findPosesForPaths) {
          cfg->vel = 0;
          cfg->mech->acc = 0;

          cfg->mech->setState(startState[pathnum]->elem(), 0);
        }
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
        if (!p) continue;
        setToolPath(cfg, p->endPtNum, p);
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

      // lock unused chains
      for (i = 0; i < cfg->numEndPoints(); i++) {
        endPointRec *endPt = cfg->getEndPoint(i);
        if (endPt->userData && IS_OF_TYPE(endPt->userData, genericPath, 1)) {
          cfg->setLockFromEndpoint(endPt, 0, 0);
        } else {
          cfg->setLockFromEndpoint(endPt, 1, 0);
        }
      }

      reachedEnd = 0;
      madeProgress = 0;

      if (poseForPath) do {
          actualDt = ds->stepForward(displayDt);
          ds->currentTime();

          if (cd) cd->checkCollisions();
          if (pass == 0) cfg->computeTorques(gravity);

          applyMetrics(&metrics, this, 0, 1);

          if (cfg->getBase()->baseType != baseModule::FIXED_BASE) {
            if (sm)
              stability = sm->val[sm->len - 1];
            else
              stability = cfg->computeEnergyStability(gravity);
          } else
            stability = 1;

          reachedEnd = 1;
          for (i = 0; i < numPaths(pathnum); i++) {
            genericPath *p = getPath(pathnum, i);
            if (!p) continue;

            if (!p->reachedEnd) {
              reachedEnd = 0;
              break;
            }
          }
          if (updateDisplay()) break;
          if (ctrl->madeProgress(ds->currentTime())) {
            lastProgressTime = ds->currentTime();
            madeProgress = 1;
          }
        } while (!reachedEnd && (ds->currentTime() - lastProgressTime < 1.0) &&
                 ds->currentTime() < simTimeout && !checkTimeout() &&
                 ctrl->singularCount < 30 && stability > 0);

      if (!reachedEnd) {
        failed = 1;
        if (verboseLevel >= SO_INFO) {
          logPrintf("Couldn't complete path.\n");
          logPrintf("  madeProgress: %d\n", madeProgress);
          logPrintf("  currentTime(): %g  timeout: %g\n", ds->currentTime(),
                    simTimeout);
          logPrintf("  singularCount: %d  stability: %g\n", ctrl->singularCount,
                    stability);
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
		   ds->currentTime() < simTimeout && 
		   ctrl->singularCount < 50 && !checkTimeout()) { 
	      if (updateDisplay()) {
		failed = 1;
		break;
	      }
	      if (pass == 0) cfg->computeTorques(gravity);
	      currentTime() = ds->currentTime();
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
      if (pass == 0) cfg->computeTorques(gravity);
      applyMetrics(&metrics, this, 1, 0);
    }
    if (pass == 0)
      c2 = clock();
    else
      c3 = clock();
  }

  if (failed) {
    if (verboseLevel >= SO_INFO) logPrintf("setting time to max.\n");
    if (tm) tm->setToWorst();
  } else {
    if (tm) tm->elapsed = ds->currentTime();
  }

  if (verboseLevel >= SO_INFO) {
#if 0
    logPrintf("findBasePoses: %g seconds\n", (c1-c0)/(double)CLOCKS_PER_SEC);
    logPrintf("eval:          %g seconds\n", (c2-c1)/(double)CLOCKS_PER_SEC);
    if (pass == 1) {
      // no dynamic simulation
      logPrintf("total:         %g seconds\n", (c2-c0)/(double)CLOCKS_PER_SEC);
    } else {
      logPrintf("dynamic eval:  %g seconds\n", (c3-c2)/(double)CLOCKS_PER_SEC);
      logPrintf("total:         %g seconds\n", (c3-c0)/(double)CLOCKS_PER_SEC);
    }
#endif
  }
  if (display) display->cleanup();

  return 1;
}

int initializeUserpathEvalDB(void) {
  printf("Adding path evaluator types.\n");
  fflush(stdout);
  ADD_DB_TYPE(d2kSimulator, pathEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(pathEval);
