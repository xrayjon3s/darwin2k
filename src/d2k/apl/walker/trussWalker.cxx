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
#include <dynoUser.h>
#include <dynoAux.h>
#include <darwin2k.h>
#include <paramParser.h>
#include <configuration.h>
#include <metrics.h>
#include <path.h>
#include <payload.h>
#include "trussWalker.h"
#include "trussPath.h"
#include <collision.h>
#include <ffController.h>
#include <time.h>
#include <bases.h>

DEFINE_CLASS_ID(trussWalker);

int trussWalker::readWalkingParams(void) {
  int retval = 1;

  // there's no up or down in orbit
  gravity = 0;
  useGravity = 0;

  theSimParser.QGET_INT(computeLinkPath);
  retval &= theSimParser.GET_DOUBLE(walkingWeight);
  retval &= theSimParser.GET_DOUBLE(transitionWeight);
  retval &= theSimParser.GET_QUANTITY(approachDist, "m");
  retval &= theSimParser.GET_QUANTITY(transitionDist, "m");
  retval &= theSimParser.GET_QUANTITY(stride, "m");
  retval &= theSimParser.GET_QUANTITY(viaTol, "m");
  retval &= theSimParser.GET_QUANTITY(angleTol, "rad");
  retval &= theSimParser.GET_QUANTITY(tol, "m");
  retval &= theSimParser.GET_QUANTITY(vTol, "m_per_s");
  retval &= theSimParser.GET_QUANTITY(hOffset, "m");
  retval &= theSimParser.GET_QUANTITY(vOffset, "m");
  retval &= theSimParser.GET_QUANTITY(approachAngle, "rad");
  retval &= theSimParser.GET_QUANTITY(pathTimeout, "s");
  retval &= theSimParser.GET_INT(firstGraspPoint);

  if (firstGraspPoint < 0 || firstGraspPoint > 1) {
    if (verboseLevel >= SO_ERRORS) {
      printf("error in trussWalker::readWalkingParams():\n");
      printf("  bad firstGraspPoint %d (should be 0 or 1)\n", firstGraspPoint);
    }
    retval = 0;
  }
  return retval;
}

relativePath *trussWalker::findPath(const char *label) {
  auto *found = (relativePath *)getComponentByLabel(label);
  if (!found) {
    if (verboseLevel > SO_NONE) {
      printf("error in trussWalker::findPath():\n");
      printf("  couldn't get relativePath '%s'.\n", label);
    }
    return NULL;
  }
  found->usePayload = 0;
  found->l = truss->l;
  found->computeLinkPath = 0;
  for (int i = 0; i < found->np; i++) {
    found->waypt[i] = 0;
    found->orientation[i] = 0;
  }
  return found;
}

// called at the end of initializeComponents()
int trussWalker::postComponentCreationHook(void) {
  truss = findTruss();
  if (!truss) {
    if (verboseLevel > SO_NONE) {
      printf("error in trussWalker::postComponentCreationHook():\n");
      printf("  couldn't get the truss.\n");
    }
    return 0;
  }
  ffc = getComponentByType(ffController, 1);
  if (!ffc) {
    if (verboseLevel > SO_NONE) {
      printf("error in trussWalker::postComponentCreationHook():\n");
      printf("  couldn't get ffController.\n");
    }
    return 0;
  }
  p = findPath("gaitPath");
  if (!p) return 0;

  trussInitialX = truss->originPos;
  trussInitialQ = truss->initialQ;

  return pathEvaluator::postComponentCreationHook();
}

int trussWalker::init(std::vector<configuration *> *Cfgs) {
  if (!pathEvaluator::init(Cfgs)) return 0;

  if (!IS_OF_TYPE(cfg->getModule(0), virtualBase, 1)) {
    if (verboseLevel > SO_NONE) {
      printf("error in trussWalker::init(): base must be a virtualBase.\n");
      fflush(stdout);
    }
    return 0;
  }
  fixedPt = movingPt = baseEndPt = toolEndPt = NULL;
  movingHandIsFree = 0;
  return 1;
}

// setVariables is called after init(cfgs)
int trussWalker::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  const int retval = pathEvaluator::setVariables(taskParams);

  for (const taskParamRecord *taskParam : *taskParams) {
    const param *value = taskParam->p;
    const std::string &varName = taskParam->varName;

    if (varName == "stride") {
      stride = value->val;
    } else if (varName == "hOffset") {
      hOffset = value->val;
    } else if (varName == "vOffset") {
      vOffset = value->val;
    } else if (varName == "viaTol") {
      viaTol = value->val;
    } else if (varName == "transitionDist") {
      transitionDist = value->val;
    } else if (varName == "approachDist") {
      approachDist = value->val;
    } else if (varName == "approachAngle") {
      approachAngle = value->val;
    } else if (varName == "firstGraspPoint") {
      firstGraspPoint = value->ival & 1;
    } else if (varName == "computeLinkPath") {
      computeLinkPath = value->ival & 1;
    }
  }

  return retval;
}

int trussWalker::numWalkingHands(void) const { return cfg->numEndPoints(); }

void trussWalker::startEvaluation(void) {
  extern void setMinSV(double);

  setMinSV(1e-4);

  initializeCfgAndTrussPoses();

  resetTimer();
  resetMetrics(&metrics);
  updateDisplay();

  // ffController moves only the arms, also during the kinematic initial move
  ctrl->active = 0;
  ffc->active = 1;
  ffc->singularCount = 0;
  ffc->lastTime = -1;

  cfg->setChainCost(1.0);
  cfg->setBaseCost(1.0);

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);
  if (tpm) tpm->completed = 0;
}

void trussWalker::finishEvaluation(int success) {
  if (success) return;
  timeMetric *tm = getMetricByName(timeMetric);
  if (tm) tm->setToWorst();
}

void trussWalker::initializeCfgAndTrussPoses(void) {
  // so that the truss moves along with the hand that holds it
  ds->setMode(dynamicSystem::KINEMATIC);

  cfg->setPayload(firstGraspPoint, truss);
  truss->alignConnectorToPose(cfg->getEndPoint(firstGraspPoint)->xworld,
                              cfg->getEndPoint(firstGraspPoint)->qworld, 0);
  tmatrix origPose, bodyToWorld, rootToWorld;

  // move the truss, and the robot with it, back to the truss's initial pose
  composeTmatrix(origPose, trussInitialQ, trussInitialX);
  truss->l->getOriginPose(bodyToWorld);
  cfg->mech->root->getOriginPose(rootToWorld);

  quaternion newQ;
  triple newX;
  decomposeTmatrix(newQ, newX,
                   origPose * tmatrix::inverse(bodyToWorld) * rootToWorld);

  cfg->updatePose(newQ, newX);
}

void trussWalker::convertToRootCoords(triple &p, quaternion &q) {
  tmatrix tool1ToBase;
  tmatrix tool2ToBase;
  tmatrix bodyToTool1;
  tmatrix linkToBody;
  tmatrix targetToLink;
  tmatrix targetToTool1;
  tmatrix tool1ToTarget;

  // compose tool2ToBase: mapping from baseEndPt TCP to base link origin
  composeTmatrix(tool2ToBase, baseEndPt->tool->qlink, baseEndPt->tool->xlink);

  // compose targetToLink (p & q relative to payload link origin)
  composeTmatrix(targetToLink, q, p);
  // compose linkToBody
  composeTmatrix(linkToBody, quaternion(0), -truss->l->com);
  // compose bodyToTool
  composeTmatrix(bodyToTool1, truss->qrel,
                 truss->qrel * truss->xrel * (~truss->qrel));

  // compose targetToTool
  targetToTool1 = bodyToTool1 * linkToBody * targetToLink;
  tool1ToTarget = tmatrix::inverse(targetToTool1);

  // we want targetToBase = tool2ToBase
  // tool1ToBase * bodyToTool1 * linkToBody * targetToLink = tool2ToBase
  // tool1ToBase = tool2ToBase*(bodyToTool1 * linkToBody * ~targetToLink)
  //             = tool2ToBase*tool1ToTarget
  tool1ToBase = tool2ToBase * tool1ToTarget;

  decomposeTmatrix(q, p, tool1ToBase);

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TMATRIX(tool2ToBase);
    PRINT_TMATRIX(targetToLink);
    PRINT_TMATRIX(linkToBody);
    PRINT_TMATRIX(bodyToTool1);
    PRINT_TMATRIX(targetToTool1);
    PRINT_TMATRIX(tool1ToTarget);
    PRINT_TMATRIX(tool1ToBase);
  }
}

void trussWalker::initializePath(relativePath *p, int newPhase) {
  p->reset();
  if (newPhase == trussPath::MOVING_END) {
    // tool is moving; phase = 0
    // p's points are computed relative to the truss
    p->l = truss->l;
    if (computeLinkPath) p->computeLinkPath = 0;
    p->usePayload = 0;
    p->pl = NULL;

    setToolPath(cfg, toolEndPt, p);
    truss->computeToolCoords(baseEndPt->xworld, baseEndPt->qworld);
    cfg->setPayload(baseEndPt, truss);
  } else {
    // base is moving; phase = 1
    // p's points are relative to the truss; must convert them to be
    // relative to the base
    p->l = cfg->mech->root;
    if (computeLinkPath) p->computeLinkPath = 1;
    p->usePayload = 1;
    p->alignPayload = 0;
    p->pl = truss;

    setToolPath(cfg, toolEndPt, p);
    truss->computeToolCoords(toolEndPt->xworld, toolEndPt->qworld);
    cfg->setPayload(baseEndPt, NULL);

    for (int i = 0; i < p->np; i++) {
      convertToRootCoords(p->waypt[i], p->orientation[i]);
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    cfg->mech->printDynamics(1);
    PRINT_MATRIX(cfg->mech->M);
  }
}

void trussWalker::updatePhase(int newPhase) {
  phase = newPhase;
  if (phase == trussPath::MOVING_END) {
    fixedPt = baseEndPt;
    movingPt = toolEndPt;
  } else {
    fixedPt = toolEndPt;
    movingPt = baseEndPt;
  }
}

int trussWalker::initializeTrussPath(relativePath *p, trussPath *tp,
                                     int newPhase) {
  int more = tp->computeNextTarget(fixedPt, movingPt, truss, p, stride,
                                   newPhase, tol, angleTol, vTol, viaTol);

  initializePath(p, newPhase);

  return more;
}

int trussWalker::initializeTransitionPath(relativePath *p,
                                          const tmatrix &goal) {
  p->np = 3;

  // first point - lift up from current grasp
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->waypt[0] = truss->l->Tinv(movingPt->xworld +
                               movingPt->qworld * triple(0, 0, approachDist) *
                                   (~movingPt->qworld));

  // last point - at goal position
  decomposeTmatrix(p->orientation[2], p->waypt[2], goal);

  // middle point - above goal position
  p->orientation[1] = p->orientation[2];
  p->waypt[1] = p->waypt[2] + p->orientation[2] * triple(0, 0, approachDist) *
                                  (~p->orientation[2]);

  for (int i = 0; i < 3; i++) {
    p->stopAtPoint[i] = 1;
    p->tol[i] = tol;
    p->vTol[i] = vTol;
    p->angleTol[i] = angleTol;
    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(p->waypt[i]);
      PRINT_QUATERNION(p->orientation[i]);
    }
  }
  initializePath(p, phase);

  return 1;
}

int trussWalker::followPath(relativePath *p, int dynamicsActive,
                            int useMetrics) {
  int failed = 0;
  triple trussStartPos = truss->l->x;
  clock_t start = clock();
  triple cg, origCG;
  double mass;
  int firstTime = 1;
  int checkCollisions = 0;
  collisionMetric *cm;
  linkDeflectionMetric *dm = NULL;
  double startTime;
  int madeProgress = 0;

  dm = getMetricByName(linkDeflectionMetric);
  cm = getMetricByName(collisionMetric);
  if (cm && cm->active) checkCollisions = 1;

  // start each path at rest
  cfg->mech->acc = 0;
  cfg->updateStateFromMech();
  cfg->vel = 0;
  cfg->updateMechFromState();

  startTime = ds->currentTime();
  double lastProgressTime = startTime;

  do {
    int error = 0;
    ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK) {
      failed = 1;
      break;
    }
    if (checkCollisions) cd->checkCollisions();
    if (cm && cm->active) cm->evaluate(this);
    if (useMetrics) applyMetrics(&metrics, this, 0, 1);
    if (verboseLevel >= SO_DEBUG) {
      if (firstTime) {
        cfg->computeCG(mass, origCG);
        firstTime = 0;
      } else {
        cfg->computeCG(mass, cg);
        printf("%g\n", abs(cg - origCG));
      }
    }

    if (updateDisplay()) break;

    madeProgress = 0;
    if (ffc->madeProgress(ds->currentTime())) {
      lastProgressTime = ds->currentTime();
      madeProgress = 1;
    }
    if (dynamicsActive && abs(truss->l->x - trussStartPos) > 0.5) {
      failed = 1;
      if (verboseLevel >= SO_WARNINGS) {
        printf("too much truss motion from instability.\n");
      }
      break;
    }
  } while (!failed && !p->reachedEnd &&
           (ds->currentTime() - lastProgressTime < 1.0) &&
           ds->currentTime() < simTimeout && !checkTimeout() &&
           ds->currentTime() - startTime < pathTimeout &&
           ffc->singularCount < 30);

  if (!p->reachedEnd) {
    if (verboseLevel >= SO_INFO) {
      printf("Couldn't complete path.\n");
      printf("  failed: %d\n", failed);
      printf("  madeProgress: %d\n", madeProgress);
      printf("  currentTime: %g  timeout: %g\n", ds->currentTime(), simTimeout);
      printf("  pathTime: %g  pathTimeout: %g\n", ds->currentTime() - startTime,
             pathTimeout);
      printf("  singularCount: %d\n", ffc->singularCount);
      printf("  checkTimeout(): %d\n", checkTimeout());
    }
    failed = 1;
  }

  if (verboseLevel >= SO_INFO) {
    clock_t end = clock();
    printf("path time: %.3f seconds\n", (end - start) / (float)CLOCKS_PER_SEC);
  }

  applyMetrics(&metrics, this, 1, 0);

  return !failed;
}

int trussWalker::walkAlongTruss(trussPath *tp, int doInitialMove) {
  int success = 1;
  int i;
  int firstTime = 1;
  int more = 1;
  double tempStride = stride;
  double completion;
  // whether the moving hand holds on to the truss
  int isFree = doInitialMove || movingHandIsFree;

  if (!fixedPt || !movingPt) {
    // The first time, see which hand is attached to the truss. Later, that may
    // be the one that has to move next: it lets go when the other one is there.
    for (i = 0; i < numWalkingHands(); i++) {
      endPointRec *pt = cfg->getEndPoint(i);
      if (pt->usePayload == 1 && pt->pl == truss) {
        fixedPt = pt;
      } else {
        movingPt = pt;
      }
    }

    if (!fixedPt || !movingPt) {
      if (verboseLevel > SO_NONE) {
        logError("trussWalker::walkAlongTruss");
        logPrintf("  the robot is not already grabbing the truss.\n");
      }
      return 0;
    }

    // set phase based on whether base or tool is attached
    if (fixedPt->l == cfg->mech->root) {
      phase = trussPath::MOVING_END;
      baseEndPt = fixedPt;
      toolEndPt = movingPt;
    } else {
      phase = trussPath::MOVING_BASE;
      baseEndPt = movingPt;
      toolEndPt = fixedPt;
    }
  }

  if (doInitialMove) {
    // a shorter step would need more than the 90 degrees that elbows can bend
    stride = 1.0;
  }

  do {
    if (verboseLevel >= SO_INFO) {
      printf("\n-------------------------\n");
      printf("phase: %s [%d]\n", phase ? "moving tool" : "moving base", phase);
    }
    // setPayload() attaches the truss to the robot in dynamic mode only
    ds->setMode(firstTime && doInitialMove ? dynamicSystem::KINEMATIC
                                           : dynamicSystem::DYNAMIC);
    more = initializeTrussPath(p, tp, phase);

    if (verboseLevel >= SO_DEBUG) {
      cfg->mech->printDynamics(1);
      PRINT_MATRIX(cfg->mech->M);
    }
    if (isFree) {
      // go straight to the approach point
      p->currentPt = p->targetPt = 2;
      p->reachedStart = 1;
      if (doInitialMove) {
        stride = tempStride;
      }
    }
    success = followPath(p, !(firstTime && doInitialMove),
                         !(firstTime && doInitialMove));
    isFree = movingHandIsFree = 0;
    if (success) updatePhase(1 - phase);
    if (firstTime && doInitialMove) {
      // need to reset simulation time
      ds->reset();
      initializeCfgAndTrussPoses();
    }
    firstTime = 0;
  } while (more && success);

  if (success && !more) {
    completion = 1.0;
  } else {
    triple dir = truss->l->T(tp->goal) - truss->l->T(tp->start);
    dir /= abs(dir);
    completion = ((fixedPt->xworld - truss->l->T(tp->start)) * dir) / tp->len;
    if (completion > 1.0) {
      if (verboseLevel >= SO_INFO) {
        printf("Bogus completion: %g\n", completion);
        PRINT_TRIPLE(fixedPt->xworld);
        PRINT_TRIPLE(dir);
        PRINT_TRIPLE(truss->l->T(tp->goal));
        PRINT_TRIPLE(truss->l->T(tp->start));
      }
      completion = 0;
    }
    if (completion < 0) completion = 0;
  }

  walkCompletion = completion;

  if (verboseLevel >= SO_INFO) {
    printf("walkAlongTruss: completion = %.3f  (success = %d)\n", completion,
           success);
    fflush(stdout);
  }
  return success;
}
