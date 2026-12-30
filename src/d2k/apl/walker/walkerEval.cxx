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
//   $Id: walkerEval.cxx,v 1.17 2002/01/29 20:01:39 xrayjones Exp $
//
// Change history:
//   $Log: walkerEval.cxx,v $
//   Revision 1.17  2002/01/29 20:01:39  xrayjones
//   More fixes for reorganization
//
//   Revision 1.16  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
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
#include "walkerEval.h"
#include "walkerComponents.h"
#include "walkerModules.h"
#include <synDB.h>
#include <path.h>
#include <collision.h>
#include <ffController.h>
#include <time.h>
#include <bases.h>
#include <dynoSvals.h>

DEFINE_CLASS_ID(walkerEvaluator);

//////////////////////////////////////////////////////////////////////
//
// walkerEvaluator stuff
//
//////////////////////////////////////////////////////////////////////
walkerEvaluator::walkerEvaluator(void) {
  stopAfterWalking = 0;
  computeLinkPath = 0;
}

walkerEvaluator::~walkerEvaluator(void) {}

int walkerEvaluator::readParams(const char *filename) {
  int retval = 1;

  if (!pathEvaluator::readParams(filename)) {
    printf("pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }
  gravity = 0;
  useGravity = 0;

  retval &= theSimParser.pushContext("walkerEvaluator");

  stopAfterWalking = 0;
  theSimParser.QGET_INT(stopAfterWalking);
  theSimParser.QGET_INT(computeLinkPath);
  retval &= theSimParser.GET_DOUBLE(walkingWeight);
  retval &= theSimParser.GET_DOUBLE(transitionWeight);
  retval &= theSimParser.GET_QUANTITY(approachDist, "m");
  retval &= theSimParser.GET_QUANTITY(transitionDist, "m");
  retval &= theSimParser.GET_QUANTITY(inspectionStandoff, "m");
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
      printf("warning in walkEvaluator::readParams():\n");
      printf("  bad firstGraspPoint %d (should be 0 or 1)\n", firstGraspPoint);
      retval = 0;
    }
  }

  theSimParser.popContext();

  return retval;
}

// called at the end of initializeComponents()
int walkerEvaluator::postComponentCreationHook(void) {
  truss = getComponentByType(panelSection, 1);
  ffc = getComponentByType(ffController, 1);
  p = (relativePath *)getComponentByLabel("gaitPath");

  if (!p) {
    if (verboseLevel > SO_NONE) {
      printf("error in walkerEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get relativePath 'gaitPath'.\n");
    }
    return 0;
  }
  if (!ffc) {
    if (verboseLevel > SO_NONE) {
      printf("error in walkerEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get ffController.\n");
    }
    return 0;
  }
  if (!truss) {
    if (verboseLevel > SO_NONE) {
      printf("error in walkerEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get panelSection 'truss'.\n");
    }
    return 0;
  }

  p->usePayload = 0;
  p->l = truss->l;
  p->computeLinkPath = 0;
  for (int i = 0; i < p->np; i++) {
    p->waypt[i] = 0;
    p->orientation[i] = 0;
  }

  trussInitialX = truss->originPos;
  trussInitialQ = truss->initialQ;

  return pathEvaluator::postComponentCreationHook();
}

int walkerEvaluator::init(std::vector<configuration *> *Cfgs) {
  int retval = pathEvaluator::init(Cfgs);

  if (!retval) return 0;

  if (!IS_OF_TYPE(cfg->getModule(0), virtualBase, 1)) {
    if (verboseLevel > SO_NONE) {
      printf("error in walkerEvaluator::init(): ");
      printf("base must be a virtualBase.\n");
      fflush(stdout);
    }
    return 0;
  }

  truss->setConnectorPosition(panelSection::LOWER, 0, 0, 0.3);

  return retval;
}

void walkerEvaluator::initializeCfgAndTrussPoses(void) {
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

// called after evaluateConfiguration to free memory allocated in init()
int walkerEvaluator::cleanup(void) { return pathEvaluator::cleanup(); }

// setVariables is called after init(cfgs)
int walkerEvaluator::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = pathEvaluator::setVariables(taskParams);

  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName.c_str();

    if (!strcmp(varname, "stride")) {
      stride = p->val;
    } else if (!strcmp(varname, "hOffset")) {
      hOffset = p->val;
    } else if (!strcmp(varname, "vOffset")) {
      vOffset = p->val;
    } else if (!strcmp(varname, "viaTol")) {
      viaTol = p->val;
    } else if (!strcmp(varname, "transitionDist")) {
      transitionDist = p->val;
    } else if (!strcmp(varname, "approachDist")) {
      approachDist = p->val;
    } else if (!strcmp(varname, "approachAngle")) {
      approachAngle = p->val;
    } else if (!strcmp(varname, "inspectionStandoff")) {
      inspectionStandoff = p->val;
    } else if (!strcmp(varname, "firstGraspPoint")) {
      firstGraspPoint = p->ival & 1;
    } else if (!strcmp(varname, "computeLinkPath")) {
      computeLinkPath = p->ival & 1;
    }
  }

  return retval;
}

void walkerEvaluator::convertToRootCoords(triple &p, quaternion &q) {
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

void walkerEvaluator::initializePath(relativePath *p, int newPhase) {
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

void walkerEvaluator::updatePhase(int newPhase) {
  phase = newPhase;
  if (phase == trussPath::MOVING_END) {
    fixedPt = baseEndPt;
    movingPt = toolEndPt;
  } else {
    fixedPt = toolEndPt;
    movingPt = baseEndPt;
  }
}

int walkerEvaluator::initializeTrussPath(relativePath *p, trussPath *tp,
                                         int newPhase) {
  int more = tp->computeNextTarget(fixedPt, movingPt, truss, p, stride,
                                   newPhase, tol, angleTol, vTol, viaTol);

  initializePath(p, newPhase);

  return more;
}

int walkerEvaluator::initializeTransitionPath(relativePath *p, int newPhase,
                                              int type, int side, int idx,
                                              double l, double twist,
                                              double roll) {
  tmatrix frame;
  p->np = 3;

  // first point - lift up from current grasp
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->waypt[0] = truss->l->Tinv(movingPt->xworld +
                               movingPt->qworld * triple(0, 0, approachDist) *
                                   (~movingPt->qworld));

  // last point - at goal position
  truss->computeFramePosition(frame, type, side, idx, l, twist, roll);
  decomposeTmatrix(p->orientation[2], p->waypt[2], frame);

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

int walkerEvaluator::initializeRotationPath(relativePath *p) {
  tmatrix frame;
  p->np = 3;

  // first point - lift up from current grasp
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->waypt[0] = truss->l->Tinv(movingPt->xworld +
                               movingPt->qworld * triple(0, 0, approachDist) *
                                   (~movingPt->qworld));

  // second point - rotate 90 deg about truss axis
  p->orientation[1] =
      (~truss->l->Q) * movingPt->qworld *
      quaternion(cos(M_PI / 4), sin(M_PI / 4) * triple(0, 1, 0));
  p->waypt[1] = truss->l->Tinv(movingPt->xworld +
                               p->orientation[1] * triple(0, 0, approachDist) *
                                   (~p->orientation[1]));

  // 3th point - grip
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 1,
                              0.8 + inspectionStandoff, 0, M_PI / 2);
  decomposeTmatrix(p->orientation[2], p->waypt[2], frame);
  /*
  p->orientation[2] = p->orientation[1];
  p->waypt[2] = truss->l->Tinv(movingPt->xworld);
  */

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

int walkerEvaluator::initializeInspectionPath(relativePath *p) {
  tmatrix frame;
  p->np = 3;

  // first point - lift up from current grasp
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->waypt[0] = truss->l->Tinv(movingPt->xworld +
                               movingPt->qworld * triple(0, 0, approachDist) *
                                   (~movingPt->qworld));

  // second point - rotate 90 deg about truss axis
  p->orientation[1] =
      (~truss->l->Q) * movingPt->qworld *
      quaternion(cos(M_PI / 4), sin(M_PI / 4) * triple(0, 1, 0));
  p->waypt[1] = truss->l->Tinv(movingPt->xworld +
                               p->orientation[1] * triple(0, 0, approachDist) *
                                   (~p->orientation[1]));

  // 3th point - move to standoff above truss junction
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0, 0, M_PI);
  decomposeTmatrix(p->orientation[2], p->waypt[2], frame);
  p->waypt[2] += triple(p->orientation[2] * triple(0, 0, approachDist) *
                        (~p->orientation[2]));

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

int walkerEvaluator::initializeInspectionPath2(relativePath *p) {
  tmatrix frame;
  p->np = 4;

  // first point
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 0, -0.3, 0,
                              3 * M_PI / 4);
  decomposeTmatrix(p->orientation[0], p->waypt[0], frame);

  // second point
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 0, -0.3, 0,
                              5 * M_PI / 4);
  decomposeTmatrix(p->orientation[1], p->waypt[1], frame);

  // third point
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.3, 0,
                              5 * M_PI / 4);
  decomposeTmatrix(p->orientation[2], p->waypt[2], frame);

  // fourth point
  truss->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.3, 0,
                              3 * M_PI / 4);
  decomposeTmatrix(p->orientation[3], p->waypt[3], frame);

  // set tolerances
  for (int i = 0; i < 4; i++) {
    p->waypt[i] +=
        triple(p->orientation[i] * triple(0, 0, 0.3) * (~p->orientation[i]));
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

int walkerEvaluator::followPath(relativePath *p, int dynamicsActive,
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

int walkerEvaluator::walkAlongTruss(trussPath *tp, int doInitialMove) {
  int success = 1;
  int i;
  int firstTime = 1;
  int more = 1;
  double tempStride = stride;
  double completion;

  fixedPt = NULL;
  movingPt = NULL;
  //
  // first, see which endpoint is attached to the truss
  //
  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPointRec *pt = cfg->getEndPoint(i);
    if (pt->usePayload == 1 && pt->pl == truss) {
      fixedPt = pt;
    } else {
      movingPt = pt;
    }
    if (fixedPt && movingPt) break;
  }

  //
  // die if not attached
  //
  if (!fixedPt) {
    if (verboseLevel > SO_NONE) {
      printf("error in walkerEvaluator::walkAlongTruss():\n");
      printf("  walker is not already grabbing truss.\n");
      fflush(stdout);
    }
    return 0;
  }

  //
  // set phase based on whether base or tool is attached
  //
  if (fixedPt->l == cfg->mech->root) {
    phase = trussPath::MOVING_END;
    baseEndPt = fixedPt;
    toolEndPt = movingPt;
  } else {
    phase = trussPath::MOVING_BASE;
    baseEndPt = movingPt;
    toolEndPt = fixedPt;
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
    if (firstTime) {
      p->currentPt = p->targetPt = 2;
      p->reachedStart = 1;
      if (doInitialMove) {
        stride = tempStride;
      }
    }
    success = followPath(p, !(firstTime && doInitialMove),
                         !(firstTime && doInitialMove));
    if (success) updatePhase(1 - phase);
    if (firstTime && doInitialMove) {
      // need to reset simulation time
      ds->reset();
      initializeCfgAndTrussPoses();
      firstTime = 0;
    }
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
  }

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);
  if (tpm) tpm->completed = completion * walkingWeight;

  if (verboseLevel >= SO_INFO) {
    printf("walkAlongTruss: completion = %.3f  (success = %d)\n", completion,
           success);
    fflush(stdout);
  }
  return success;
}

// evaluates the configuration set by init()
int walkerEvaluator::evaluateConfiguration(void) {
  tmatrix frame;
  int success = 1;
  extern void setMinSV(double);
  double completion = 0.0;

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

  ///////////////////////////////////
  // walk along truss segment
  ///////////////////////////////////

  trussSegment *seg = truss->getSegment(panelSection::LOWER, 0, 0);
  trussPath *tp = new trussPath(seg->p1, seg->p2, seg->q, hOffset, vOffset,
                                approachDist, approachAngle, transitionDist);
  tp->verboseLevel = verboseLevel;

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);
  if (tpm) tpm->completed = 0;

  success = walkAlongTruss(tp, 1);
  completion += walkingWeight;
  delete tp;

  if (stopAfterWalking) {
    if (verboseLevel >= SO_INFO) {
      printf("walkerEval::evaluateConfiguration(): stopping after walking.\n");
    }
  } else {
    //////////////////////////////////////////////////////////////////
    // move to  cross beam
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeTransitionPath(p, phase, panelSection::VERTICAL, 0, 1, 1.0, 0,
                               0);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // move to second lower beam
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeTransitionPath(p, phase, panelSection::LOWER, 0, 1, 0.8, 0, 0);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // rotate around
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeTransitionPath(p, phase, panelSection::LOWER, 0, 1,
                               0.8 + inspectionStandoff, 0, 0);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // rotate around
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeTransitionPath(p, phase, panelSection::LOWER, 0, 1, 0.8, 0,
                               M_PI / 2);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // rotate around
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeRotationPath(p);

      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // inspect joint
    //////////////////////////////////////////////////////////////////
    if (success) {
      initializeInspectionPath(p);

      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      // NOTE: no phase change
    }
    completion += transitionWeight;
  }

  if (tpm) tpm->completed /= completion;
  if (!success) {
    timeMetric *tm = getMetricByName(timeMetric);
    if (tm) tm->setToWorst();
  }

  return success;
}

int initializeUserwalkerEvalDB(void) {
  printf("Adding walker eval types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, walkerGripper, NULL);
  ADD_DB_TYPE(d2kComponent, panelSection, NULL);
  ADD_DB_TYPE(d2kSimulator, walkerEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(walkerEval);
