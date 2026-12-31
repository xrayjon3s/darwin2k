#define D2K_INTERNAL
#include <globals.h>
#include <d2kComponent.h>
#include <paramParser.h>
#include <configuration.h>
#include <metrics.h>
#include <path.h>
#include "skyEval.h"
#include "skyComponents.h"
#include "skyModules.h"
#include <synDB.h>
#include <dynoUser.h>

DEFINE_CLASS_ID(skyEvaluator);

int skyEvaluator::readParams(const char *filename) {
  if (!pathEvaluator::readParams(filename)) {
    printf("pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  int retval = theSimParser.pushContext("skyEvaluator");

  retval &= readWalkingParams();
  retval &= theSimParser.GET_DOUBLE(graspWeight);
  retval &= theSimParser.GET_DOUBLE(pullWeight);
  retval &= theSimParser.GET_QUANTITY(dragDist, "m");
  retval &= theSimParser.getQuantity("dragAngle0", "rad", dragAngle[0]);
  retval &= theSimParser.getQuantity("dragAngle1", "rad", dragAngle[1]);
  retval &= theSimParser.getQuantity("dragAngle2", "rad", dragAngle[2]);
  retval &= theSimParser.GET_QUANTITY(grabApproach, "m");
  retval &= theSimParser.GET_QUANTITY(grabAngle, "rad");
  theSimParser.QGET_QUANTITY(transitionReach, "m");
  theSimParser.QGET_QUANTITY(pullMargin, "m");
  theSimParser.getQuantity("twistAngle1", "rad", twistAngle[1], 1);
  theSimParser.getQuantity("twistAngle2", "rad", twistAngle[2], 1);

  theSimParser.getInt("numSegments", numSegments, 1);
  if (numSegments < 1 || numSegments > trussSection::NUM_SEGMENTS) {
    logError("skyEvaluator::readParams");
    logPrintf("  numSegments must be from 1 to %d.\n",
              trussSection::NUM_SEGMENTS);
    retval = 0;
  }

  theSimParser.popContext();

  return retval;
}

payload *skyEvaluator::findTruss(void) {
  structure = getComponentByType(trussSection, 1);
  return structure;
}

// called at the end of initializeComponents()
int skyEvaluator::postComponentCreationHook(void) {
  if (!trussWalker::postComponentCreationHook()) return 0;

  beam = getComponentByType(trussPayload, 1);
  if (!beam) {
    if (verboseLevel > SO_NONE) {
      logError("skyEvaluator::postComponentCreationHook");
      logPrintf("  couldn't get a trussPayload.\n");
    }
    return 0;
  }
  payloadPath = findPath("payloadPath");
  return payloadPath != NULL;
}

int skyEvaluator::init(std::vector<configuration *> *Cfgs) {
  if (!trussWalker::init(Cfgs)) return 0;

  if (cfg->numEndPoints() != 3) {
    if (verboseLevel > SO_NONE) {
      logError("skyEvaluator::init");
      logPrintf("  the robot has %d hands instead of 3.\n",
                cfg->numEndPoints());
    }
    return 0;
  }
  payloadPt = cfg->getEndPoint(2);
  structure->setConnectorPosition(0, 0);
  return 1;
}

// setVariables is called after init(cfgs)
int skyEvaluator::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  const int retval = trussWalker::setVariables(taskParams);

  for (const taskParamRecord *taskParam : *taskParams) {
    const double val = taskParam->p->val;
    const std::string &varName = taskParam->varName;

    if (varName == "dragDist") {
      dragDist = val;
    } else if (varName == "dragAngle0") {
      dragAngle[0] = val;
    } else if (varName == "dragAngle1") {
      dragAngle[1] = val;
    } else if (varName == "dragAngle2") {
      dragAngle[2] = val;
    } else if (varName == "grabAngle") {
      grabAngle = val;
    } else if (varName == "grabApproach") {
      grabApproach = val;
    } else if (varName == "transitionReach") {
      transitionReach = val;
    } else if (varName == "pullMargin") {
      pullMargin = val;
    } else if (varName == "twistAngle1") {
      twistAngle[1] = val;
    } else if (varName == "twistAngle2") {
      twistAngle[2] = val;
    }
  }

  return retval;
}

void skyEvaluator::setTolerances(relativePath *path) {
  for (int i = 0; i < path->np; i++) {
    path->stopAtPoint[i] = 1;
    if (path->useSameTol && i > 0) continue;
    path->tol[i] = tol;
    path->vTol[i] = vTol;
    path->angleTol[i] = angleTol;
  }
}

void skyEvaluator::setPayloadPoint(int i, int segment, double dist) {
  tmatrix frame;
  structure->computeFramePosition(frame, segment, dist, 0, dragAngle[segment]);
  frame *= tmatrix(0, 0, 0, 0, 0, dragDist);
  decomposeTmatrix(payloadPath->orientation[i], payloadPath->waypt[i], frame);
}

int skyEvaluator::takeInitialPose(void) {
  tmatrix frame;

  updatePhase(trussPath::MOVING_END);
  // step onto the first tube, and hold the third hand where it will carry the
  // payload
  p->np = 1;
  structure->computeFramePosition(frame, 0, stride, 0);
  decomposeTmatrix(p->orientation[0], p->waypt[0], frame);
  setTolerances(p);
  initializePath(p, phase);

  payloadPath->reset();
  payloadPath->np = 1;
  payloadPath->l = truss->l;
  setPayloadPoint(0, 0, stride / 2);
  setTolerances(payloadPath);
  setToolPath(cfg, payloadPt, payloadPath);

  const int success = followPath(p, 0, 0) && (payloadPath->reachedEnd ||
                                              followPath(payloadPath, 0, 0));

  // this isn't part of the task
  ds->reset();
  setToolPath(cfg, toolEndPt, NULL);
  setToolPath(cfg, payloadPt, NULL);
  initializeCfgAndTrussPoses();
  return success;
}

int skyEvaluator::grabPayload(void) {
  tmatrix frame, approach;

  payloadPath->reset();
  payloadPath->np = 2;
  payloadPath->l = beam->l;
  payloadPath->usePayload = 0;
  payloadPath->pl = NULL;

  beam->computeFramePosition(frame, 0, grabAngle);
  approach = frame * tmatrix(0, 0, 0, 0, 0, grabApproach);
  decomposeTmatrix(payloadPath->orientation[0], payloadPath->waypt[0],
                   approach);
  decomposeTmatrix(payloadPath->orientation[1], payloadPath->waypt[1], frame);
  setTolerances(payloadPath);

  setToolPath(cfg, payloadPt, payloadPath);
  return followPath(payloadPath);
}

void skyEvaluator::startPull(int segment) {
  payloadPath->reset();
  payloadPath->np = 2;
  payloadPath->l = truss->l;
  payloadPath->computeLinkPath = 0;
  // this attaches the payload to the hand, if it isn't yet
  payloadPath->usePayload = 1;
  payloadPath->alignPayload = 0;
  payloadPath->pl = beam;

  const double margin = pullMargin < 0 ? approachDist : pullMargin;
  setPayloadPoint(0, segment, margin);
  setPayloadPoint(1, segment, structure->len - margin);
  setTolerances(payloadPath);

  setToolPath(cfg, payloadPt, payloadPath);
}

int skyEvaluator::carryPayload(int segment, double start) {
  const trussSegment *seg = structure->getSegment(segment);
  const double twist = twistAngle[segment];
  const quaternion q =
      seg->q * quaternion(cos(twist / 2), sin(twist / 2) * triple(0, 0, 1));
  trussPath tp(seg->p1 + start * seg->y, seg->p2, q, hOffset, vOffset,
               approachDist, approachAngle, transitionDist);
  tp.verboseLevel = verboseLevel;

  startPull(segment);
  if (!walkAlongTruss(&tp, 0)) {
    // encourage the start of another step
    walkCompletion += 0.7 * p->completion() * stride / tp.len;
    if (walkCompletion > 1) walkCompletion = 1;
    return 0;
  }
  return payloadPath->reachedEnd || followPath(payloadPath);
}

int skyEvaluator::moveToSegment(int segment) {
  tmatrix frame;
  structure->computeFramePosition(frame, segment, transitionReach,
                                  twistAngle[segment]);
  // The robot needs all of its freedom to turn, so that the third arm keeps its
  // joints as they are, and takes the payload along.
  payloadPt->userData = NULL;
  initializeTransitionPath(p, frame);
  const int success = followPath(p);
  updatePhase(1 - phase);
  return success;
}

// evaluates the configuration set by init()
int skyEvaluator::evaluateConfiguration(void) {
  startEvaluation();

  const int n = numSegments;
  const double total = graspWeight + n * (walkingWeight + pullWeight) +
                       (n - 1) * transitionWeight;
  double completed = 0;

  // the first hand is at the root, and holds on to the truss
  baseEndPt = cfg->getEndPoint(0);
  toolEndPt = cfg->getEndPoint(1);
  int success = takeInitialPose();
  if (!success && verboseLevel >= SO_INFO) {
    logPrintf("skyEvaluator: couldn't reach the initial pose.\n");
  }

  if (success) {
    // setPayload() attaches the truss to the robot in dynamic mode only
    cfg->setPayload(baseEndPt, NULL);
    ds->setMode(dynamicSystem::DYNAMIC);
    cfg->setPayload(baseEndPt, truss);
    truss->computeToolCoords(baseEndPt->xworld, baseEndPt->qworld);

    success = grabPayload();
    movingHandIsFree = 1;
    if (success) completed += graspWeight;
  }

  for (int segment = 0; success && segment < n; segment++) {
    if (segment > 0) {
      success = moveToSegment(segment);
      completed += p->completion() * transitionWeight;
      if (!success) break;
    }
    walkCompletion = 0;
    success = carryPayload(segment, segment > 0 ? transitionReach : 0);
    completed += walkCompletion * walkingWeight;
    if (success) completed += pullWeight;
  }

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);
  if (tpm && total > 0) tpm->completed = completed / total;
  finishEvaluation(success);

  return success;
}

int initializeUserskyEvalDB(void) {
  printf("Adding sky eval types.\n");
  fflush(stdout);
  addSkyModules();
  ADD_DB_TYPE(d2kComponent, trussSection, NULL);
  ADD_DB_TYPE(d2kComponent, trussPayload, NULL);
  ADD_DB_TYPE(d2kSimulator, skyEvaluator, NULL);
  return 1;
}

MAKE_C_DB_COVER(skyEval);
