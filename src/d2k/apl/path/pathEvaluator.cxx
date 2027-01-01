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
#include <motionPlanner.h>
#include <path.h>
#include <sriController.h>
#include <metrics.h>

DEFINE_CLASS_ID(pathEvaluator);

pathEvaluator::pathEvaluator(void) {
  ctrl = NULL;
  cd = NULL;
  mp = NULL;

  findPosesForPaths = 1;
  doBaseMoves = 0;
  baseVel = 1.0;
  baseOmega = M_PI / 4;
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
}

//////////////////////////////////////////////////////////////////////
//
//  void pathEvaluator::init(std::vector<configuration *> *Cfgs) - allocates
//  memory
//    used only for each evaluation
//
//////////////////////////////////////////////////////////////////////
int pathEvaluator::init(std::vector<configuration *> *Cfgs) {
  int retval = 1;

  if (!evaluator::init(Cfgs)) return 0;

  startState.assign(numBasePoses, vector(cfg->mech->stateSize));
  basePose.resize(numBasePoses);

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
    const char *varname = taskParam->varName.c_str();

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
  startState.clear();
  basePose.clear();

  return evaluator::cleanup();
}

int pathEvaluator::readParams(const char *filename) {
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
  if (doBaseMoves) {
    theSimParser.getQuantity("baseVel", "m_per_s", baseVel, 1);
    theSimParser.getQuantity("baseOmega", "rad_per_s", baseOmega, 1);
    if (baseVel <= 0 || baseOmega <= 0) {
      logError("pathEvaluator::readParams");
      logPrintf("  baseVel and baseOmega must be positive.\n");
      retval = 0;
    }
  }
  theSimParser.getInt("baseFixed", baseFixed);
  theSimParser.getDouble("baseCost", baseCost);
  theSimParser.getDouble("simChainCost", simChainCost);
  theSimParser.getDouble("chainCost", chainCost);

  if (!baseFixed) {
    std::vector<double> pos, orientation;
    theSimParser.getQuantity("posThresh", "m", pos);
    theSimParser.getQuantity("orientationThresh", "rad", orientation);
    for (int i = 0; i < 3 && i < isize(pos); i++) posThresh[i] = pos[i];
    for (int i = 0; i < 3 && i < isize(orientation); i++) {
      orientationThresh[i] = orientation[i];
    }
  }

  initialJointPos.clear();
  theSimParser.getDoubles("initialJointPos", initialJointPos, 1);
  theSimParser.getQuantity("originPos", "m", origin);
  theSimParser.getQuaternion("originOrientation", originOrientation);

  theSimParser.popContext();

  return retval;
}

int pathEvaluator::postComponentCreationHook(void) {
  int i;

  // this finds the components that the task parameters are for
  if (!evaluator::postComponentCreationHook()) return 0;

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

  mp = getComponentByType(motionPlanner, 1);
  if (doBaseMoves && (!mp || !findPosesForPaths)) {
    logError("pathEvaluator::postComponentCreationHook");
    logPrintf("  doBaseMoves needs a motionPlanner and findPosesForPaths.\n");
    return 0;
  }

  std::vector<d2kComponent *> tempPaths;
  getComponentsByType(path, &tempPaths, 1);

  for (i = 0; i < numBasePoses; i++) {
    paths.emplace_back(numEndPoints);
  }

  for (i = 0; i < isize(tempPaths); i++) {
    path *p = (path *)(tempPaths[i]);
    if (p->pathNum < numBasePoses) {
      paths[p->pathNum][p->endPtNum] = p;
    } else {
      logError("pathEvaluator::postComponentCreationHook");
      logPrintf(
          "  path %s->pathNum = %d, which is greater than numBasePoses [%d].\n",
          p->label.c_str(), p->pathNum, numBasePoses);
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

  const size_t numJoints = cfg->mech->numJoints();
  if (!initialJointPos.empty() && initialJointPos.size() != numJoints) {
    logError("pathEvaluator::findBasePoses");
    logPrintf("  initialJointPos has %d values for %d joints\n",
              isize(initialJointPos), cfg->mech->numJoints());
    return 0;
  }
  for (int i = 0; i < isize(initialJointPos); i++) {
    cfg->mech->getJoint(i)->pos(0) = initialJointPos[i];
  }

  vector initPose(cfg->mech->stateSize);
  cfg->mech->getState(initPose.elem(), NULL);

  //
  // find base pose
  //
  lastProgressTime = 0;
  for (i = 0; i < numBasePoses; i++) {
    cfg->mech->setState(initPose.elem(), NULL);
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
        int error = 0;
        lastDt = ds->stepForward(dt, &error);
        if (error == dynamicSystem::STEP_STUCK) return i;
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
               !reachedStart);
      // A base alone can't move the tools in all directions, so that is always
      // singular.
      ctrl->singularCount = 0;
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
      int error = 0;
      lastDt = ds->stepForward(dt, &error);
      if (error == dynamicSystem::STEP_STUCK) return i;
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
      return i;
    }
    if (isNan(cfg->mech->root->x)) {
      logWarning("pathEvaluator::findBasePose");
      logPrintf("Couldn't find base pose--NaN\n");
      return i;
    }

    cfg->mech->getState(startState[i].elem(), 0);

    ((baseModule *)(cfg->base))->getKinematicState(basePose[i].data());
  }

  return i;
}

int pathEvaluator::moveBase(int nextPath, stabilityMetric *sm) {
  mechanism *mech = cfg->mech;
  link *root = mech->root;

  vector from(mech->stateSize), state(mech->stateSize);
  const vector &to = startState[nextPath];
  mech->getState(from.elem(), NULL);

  typedef std::array<double, 3> pose;  // x, y, and heading
  pose start, goal;
  mech->setState(to.elem(), NULL);
  mp->getState(goal.data());
  const double goalZ = root->x(2);
  mech->setState(from.elem(), NULL);
  mp->getState(start.data());
  const double startZ = root->x(2);

  std::vector<int> cmds;
  if (!mp->planPath(start.data(), goal.data(), cmds)) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("Couldn't find a way for the base to path %d.\n", nextPath);
    }
    return 0;
  }

  // The planner's way ends somewhere in the cell of the goal.
  std::vector<pose> way(1, start);
  for (int cmd : cmds) {
    double next[6];
    mp->integrateCommand(cmd, way.back().data(), next);
    way.push_back({next[0], next[1], next[2]});
  }
  way.push_back(goal);

  std::vector<double> times(1, 0);
  for (int i = 1; i < isize(way); i++) {
    const pose &p = way[i - 1];
    pose &q = way[i];
    q[2] = p[2] + remainder(q[2] - p[2], 2 * M_PI);
    times.push_back(times.back() +
                    std::max(hypot(q[0] - p[0], q[1] - p[1]) / baseVel,
                             fabs(q[2] - p[2]) / baseOmega));
  }

  // it follows no path on the way, but it keeps the payload
  for (int i = 0; i < cfg->numEndPoints(); i++) setToolPath(cfg, i, NULL);

  const double duration = times.back();
  int numBase = mech->stateSize;  // elements of the state before the joints
  for (int i = 0; i < mech->numJoints(); i++)
    numBase -= mech->getJoint(i)->dim();

  const int numSteps = std::max(1, (int)ceil(duration / dt));
  int segment = 1;
  for (int step = 1; step <= numSteps; step++) {
    const double t = duration * step / numSteps;
    while (segment < isize(way) - 1 && times[segment] < t) segment++;
    const double segmentTime = times[segment] - times[segment - 1];
    const double part =
        segmentTime > 0 ? (t - times[segment - 1]) / segmentTime : 1;
    const double done = duration > 0 ? t / duration : 1;
    const pose &p = way[segment - 1], &q = way[segment];

    double base[3];
    for (int i = 0; i < 3; i++) base[i] = p[i] + part * (q[i] - p[i]);
    mp->setState(base);
    root->x(2) = startZ + done * (goalZ - startZ);
    mech->getState(state.elem(), NULL);
    for (int i = numBase; i < mech->stateSize; i++) {
      state[i] = from[i] + done * (to[i] - from[i]);
    }
    mech->setState(state.elem(), NULL);
    cfg->updatePose();  // for the tools and their payloads

    ds->advanceTime(duration / numSteps);
    if (cd) cd->checkCollisions();
    cfg->vel = 0;
    mech->acc = 0;
    cfg->computeTorques(gravity);
    applyMetrics(&metrics, this, 0, 1);

    const double stability =
        sm ? sm->val[sm->len - 1] : cfg->computeEnergyStability(gravity);
    if (stability <= 0) {
      if (verboseLevel >= SO_INFO) logPrintf("tipover\n");
      return 0;
    }
    if (updateDisplay()) return 0;
    if (ds->currentTime() >= simTimeout || checkTimeout()) return 0;
  }
  return 1;
}

int pathEvaluator::evaluateConfiguration(void) {
  double displayDt;
  int i, pathnum, reachedEnd;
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
  bool stranded = false;  // the base can't get to the next path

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

      if (pathnum < foundPoses && !stranded) {
        if (verboseLevel >= SO_INFO) {
          logPrintf("base pose %d\n", pathnum);
        }
        if (findPosesForPaths) {
          cfg->vel = 0;
          cfg->mech->acc = 0;

          cfg->mech->setState(startState[pathnum].elem(), 0);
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
		   p->pl->label.c_str(), p->endPtNum);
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
          int error = 0;
          actualDt = ds->stepForward(displayDt, &error);
          if (error == dynamicSystem::STEP_STUCK) {
            reachedEnd = 0;
            break;
          }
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

      if (!failed && doBaseMoves && pathnum < foundPoses - 1) {
        if (!moveBase(pathnum + 1, sm)) failed = stranded = true;
        lastProgressTime = ds->currentTime();
        ctrl->lastTime = -1;
      }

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
