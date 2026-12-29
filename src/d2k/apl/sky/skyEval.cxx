#define D2K_INTERNAL
#include <globals.h>
#include <d2kComponent.h>
#include <paramParser.h>
#include <configuration.h>
#include <metrics.h>
#include <path.h>
#include <skyEval.h>
#include <skyComponents.h>
#include <skyModules.h>
#include <synDB.h>
#include <path.h>
#include <dynoSolver.h>
#include <collision.h>
#include <ffController.h>
#include <time.h>
#include <bases.h>
#include <dynoSvals.h>

DEFINE_CLASS_ID(skyEvaluator);

//////////////////////////////////////////////////////////////////////
//
// skyEvaluator stuff
//
//////////////////////////////////////////////////////////////////////
skyEvaluator::skyEvaluator(void) {
  //  stopAfterWalking = 0;
  computeLinkPath = 0;
}

skyEvaluator::~skyEvaluator(void) {}

int skyEvaluator::readParams(const char *filename) {
  int retval = 1;

  if (!pathEvaluator::readParams(filename)) {
    printf("pathEvaluator::readParams(%s) failed.\n", filename);
    return 0;
  }

  retval &= theSimParser.pushContext("skyEvaluator");

  //  stopAfterWalking = 0;
  //  theSimParser.QGET_INT(stopAfterWalking);
  theSimParser.QGET_INT(computeLinkPath);
  retval &= theSimParser.GET_DOUBLE(walkingWeight);
  retval &= theSimParser.GET_DOUBLE(transitionWeight);
  retval &= theSimParser.GET_DOUBLE(graspWeight);
  retval &= theSimParser.GET_DOUBLE(pullWeight);
  retval &= theSimParser.GET_DOUBLE(approachDist);
  retval &= theSimParser.GET_DOUBLE(transitionDist);
  retval &= theSimParser.GET_DOUBLE(stride);
  retval &= theSimParser.GET_DOUBLE(viaTol);
  retval &= theSimParser.GET_DOUBLE(angleTol);
  retval &= theSimParser.GET_DOUBLE(tol);
  retval &= theSimParser.GET_DOUBLE(vTol);
  retval &= theSimParser.GET_DOUBLE(hOffset);
  retval &= theSimParser.GET_DOUBLE(vOffset);
  retval &= theSimParser.GET_DOUBLE(approachAngle);
  retval &= theSimParser.GET_DOUBLE(pathTimeout);
  retval &= theSimParser.GET_DOUBLE(dragDist);
  retval &= theSimParser.GET_DOUBLE(dragAngle0);
  retval &= theSimParser.GET_DOUBLE(dragAngle1);
  retval &= theSimParser.GET_DOUBLE(dragAngle2);
  retval &= theSimParser.GET_DOUBLE(grabDist);
  retval &= theSimParser.GET_DOUBLE(grabApproach);
  retval &= theSimParser.GET_DOUBLE(grabAngle);

  firstGraspPoint = 0;

  theSimParser.popContext();

  return retval;
}

// called at the end of initializeComponents()
int skyEvaluator::postComponentCreationHook(void) {
  truss = getComponentByType(this, trussSection, 1);
  payload = getComponentByType(this, trussPayload, 1);
  ffc = getComponentByType(this, ffController, 1);
  p = (relativePath *)getComponentByLabel("gaitPath");
  p_payload = (relativePath *)getComponentByLabel("payloadPath");

  if (!p) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get relativePath 'gaitPath'.\n");
    }
    return 0;
  }
  if (!p_payload) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get relativePath 'payloadPath'.\n");
    }
    return 0;
  }
  if (!ffc) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get ffController.\n");
    }
    return 0;
  }
  if (!truss) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get trussSection 'truss'.\n");
    }
    return 0;
  }
  if (!payload) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::postComponentCreationHook():\n");
      printf("  couldn't get trussPayload 'payload'.\n");
    }
    return 0;
  }

  int i;

  p->usePayload = 0;
  p->l = truss->l;
  p->computeLinkPath = 0;
  for (i = 0; i < p->np; i++) {
    p->waypt[i] = 0;
    p->orientation[i] = 0;
  }

  p_payload->usePayload = 0;
  p_payload->l = truss->l;
  p_payload->computeLinkPath = 0;
  for (i = 0; i < p_payload->np; i++) {
    p_payload->waypt[i] = 0;
    p_payload->orientation[i] = 0;
  }

  trussInitialX = truss->l->x;
  trussInitialQ = truss->l->Q;

  payloadInitialX = payload->l->x;
  payloadInitialQ = payload->l->Q;

  return pathEvaluator::postComponentCreationHook();
}

int skyEvaluator::init(ptrList *Cfgs) {
  int retval = pathEvaluator::init(Cfgs);

  // init everything that could possibly need initing
  firstGraspPoint = 0;
  phase = 0;
  /*truss = NULL;
    payload = NULL;
    ffc = NULL;
    p = NULL;
    p_payload = NULL; */
  fixedPt = movingPt = baseEndPt = toolEndPt = payloadPt = NULL;
  useDynamicSimulation = 1;

  if (useDynamicSimulation) cfg->initializeDynamics();

  if (!IS_OF_TYPE(cfg->getModule(0), virtualBase, 1)) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::init(): ");
      printf("base must be a virtualBase.\n");
      fflush(stdout);
    }
    return 0;
  }

  truss->setConnectorPosition(0, 0, 0, 0 /*.3*/);
  payload->setConnectorPosition(0, 0);

  return retval;
}

void skyEvaluator::initializeCfgAndTrussPoses(void) {
  cfg->setPayload(firstGraspPoint, truss);
  truss->alignConnectorToPose(cfg->getEndPoint(firstGraspPoint)->xworld,
                              cfg->getEndPoint(firstGraspPoint)->qworld, 0);
  tmatrix origPose;
  tmatrix rootToWorld;
  tmatrix bodyToWorld;
  tmatrix rootToWorld2;
  tmatrix worldToBody;

  composeTmatrix(origPose, trussInitialQ, trussInitialX);
  composeTmatrix(bodyToWorld, truss->l->Q, truss->l->x);
  composeTmatrix(rootToWorld, cfg->mech->root->Q, cfg->mech->root->x);

  worldToBody = bodyToWorld;
  worldToBody.invert();
  rootToWorld2 = origPose * worldToBody * rootToWorld;

  quaternion newQ;
  triple newX;
  decomposeTmatrix(newQ, newX, rootToWorld2);

  cfg->updatePose(newQ, newX - newQ * cfg->mech->root->com * (~newQ));
  PRINT_TRIPLE(trussInitialX);
  PRINT_TRIPLE(truss->l->x);
  PRINT_QUATERNION(trussInitialQ);
  PRINT_QUATERNION(truss->l->Q);

  PRINT_TRIPLE(payload->l->x);
  PRINT_QUATERNION(payload->l->Q);
}

// called after evaluateConfiguration to free memory allocated in init()
int skyEvaluator::cleanup(void) { return pathEvaluator::cleanup(); }

// setVariables is called after init(cfgs)
int skyEvaluator::setVariables(const ptrList *taskParams) {
  int retval = pathEvaluator::setVariables(taskParams);

  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam =
        (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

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
    } else if (!strcmp(varname, "dragDist")) {
      dragDist = p->val;
    } else if (!strcmp(varname, "dragAngle0")) {
      dragAngle0 = p->val;
    } else if (!strcmp(varname, "dragAngle1")) {
      dragAngle1 = p->val;
    } else if (!strcmp(varname, "dragAngle2")) {
      dragAngle2 = p->val;
    } else if (!strcmp(varname, "grabDist")) {
      grabDist = p->val;
    } else if (!strcmp(varname, "grabAngle")) {
      grabAngle = p->val;
    } else if (!strcmp(varname, "grabApproach")) {
      grabApproach = p->val;
    }
  }

  return retval;
}

void skyEvaluator::convertToRootCoords(triple &p, quaternion &q) {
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

void skyEvaluator::initializePath(relativePath *p, int newPhase) {
  p->reset();
  if (newPhase == trussPath::MOVING_END) {
    // tool is moving; phase = 0
    // p's points are computed relative to the truss
    p->l = truss->l;
    if (computeLinkPath) p->computeLinkPath = 0;
    p->usePayload = 0;
    p->pl = NULL;

    cfg->setToolPath(toolEndPt, p);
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

    cfg->setToolPath(toolEndPt, p);
    truss->computeToolCoords(toolEndPt->xworld, toolEndPt->qworld);
    cfg->setPayload(baseEndPt, NULL);

    for (int i = 0; i < p->np; i++) {
      convertToRootCoords(p->waypt[i], p->orientation[i]);
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    cfg->computeDynamics();
    cfg->getBase()->sv->print();
    cfg->getChain(0)->sv->print();
    PRINT_MATRIX(*cfg->M);
  }
}

void skyEvaluator::updatePhase(int newPhase) {
  phase = newPhase;
  if (phase == trussPath::MOVING_END) {
    fixedPt = baseEndPt;
    movingPt = toolEndPt;
  } else {
    fixedPt = toolEndPt;
    movingPt = baseEndPt;
  }
}

int skyEvaluator::initializeTrussPath(relativePath *p, trussPath *tp,
                                      int newPhase) {
  int more = tp->computeNextTarget(fixedPt, movingPt, truss, p, stride,
                                   newPhase, tol, angleTol, vTol, viaTol);

  initializePath(p, newPhase);

  return more;
}

int skyEvaluator::initializeTransitionPath(relativePath *p, int newPhase,
                                           double idx, double l, double twist,
                                           double roll) {
  tmatrix frame;
  p->np = 3;

  // first point - lift up from current grasp
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
  p->waypt[0] = truss->l->Tinv(movingPt->xworld +
                               movingPt->qworld * triple(0, 0, approachDist) *
                                   (~movingPt->qworld));

  // last point - at goal position
  truss->computeFramePosition(frame, idx, l, twist, roll);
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

int skyEvaluator::followPath(relativePath *p, int dynamicsActive,
                             int useMetrics) {
  int failed = 0;
  triple trussStartPos = truss->l->x;
  clock_t start = clock();
  dynoSolver *solver;
  double lastProgressTime;
  triple cg, origCG;
  double mass;
  int firstTime = 1;
  int checkCollisions = 0;
  collisionMetric *cm;
  linkDeflectionMetric *dm = NULL;
  double startTime;

  if (kinSolver == dynSolver) dynamicsActive = 1;

  if (dynamicsActive)
    solver = dynSolver;
  else
    solver = kinSolver;

  if (verboseLevel >= SO_DEBUG) {
    printf("dynamicsActive: %d useDynamics = %d\n", dynamicsActive,
           solver->useDynamics);
    fflush(stdout);
  }

  dm = getMetricByName(linkDeflectionMetric);
  cm = getMetricByName(collisionMetric);
  if (cm && cm->active) checkCollisions = 1;

  *cfg->vel = 0;
  *cfg->acc = 0;
  cfg->updatePose();

  startTime = solver->currentTime;

  do {
    solver->adaptiveStep(dt);
    currentTime = solver->currentTime;

    if (checkCollisions) cd->checkCollisions();
    if (cm && cm->active) cm->evaluate(this);
    if (dm && dm->active) {
      if (!cfg->computeDeflections()) {
        logError("skyEvaluator::followPath");
        logPrintf("  cfg->computeDeflections() failed.\n");
      }
    }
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

    //    updatePathDisplay();
    if (updateDisplay()) break;
    if (solver->madeProgress) lastProgressTime = solver->currentTime;
    if (dynamicsActive && abs(truss->l->x - trussStartPos) > 0.5) {
      failed = 1;
      if (verboseLevel >= SO_WARNINGS) {
        printf("too much truss motion from instability.\n");
      }
      break;
    }
  } while (!failed && !p->reachedEnd &&
           (solver->currentTime - lastProgressTime < 1.0) &&
           solver->currentTime < simTimeout && !checkTimeout() &&
           solver->currentTime - startTime < pathTimeout &&
           ctrl->singularCount < 30);

  if (!p->reachedEnd) {
    if (verboseLevel >= SO_INFO) {
      printf("Couldn't complete path.\n");
      printf("  failed: %d\n", failed);
      printf("  madeProgress: %d\n", solver->madeProgress);
      printf("  currentTime: %g  timeout: %g\n", solver->currentTime,
             simTimeout);
      printf("  pathTime: %g  pathTimeout: %g\n",
             solver->currentTime - startTime, pathTimeout);
      printf("  singularCount: %d\n", ctrl->singularCount);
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

int skyEvaluator::walkAlongTruss(trussPath *tp, int doInitialMove) {
  int success = 1;
  int i;
  int firstTime = 1;
  int more = 1;
  double tempStride = stride;
  double completion, oldcompletion;
  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);

  fixedPt = NULL;
  movingPt = NULL;
  //
  // first, see which endpoint is attached to the truss
  //
  for (i = 0; i < (cfg->numEndPoints() - 1); i++) {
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
      printf("error in skyEvaluator::walkAlongTruss():\n");
      printf("  sky is not already grabbing truss.\n");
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
    stride = 0.6;
  }

  do {
    if (verboseLevel >= SO_INFO) {
      printf("\n-------------------------\n");
      printf("phase: %s [%d]\n", phase ? "moving tool" : "moving base", phase);
    }
    more = initializeTrussPath(p, tp, phase);

    if (verboseLevel >= SO_DEBUG) {
      cfg->computeDynamics();
      cfg->getBase()->sv->print();
      cfg->getChain(0)->sv->print();
      PRINT_MATRIX(*cfg->M);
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
    if (0 && firstTime && doInitialMove) {  // don't want this
      // need to reset simulation time
      currentTime = 0;
      dynSolver->reset();
      if (kinSolver != dynSolver) {
        if (verboseLevel >= SO_INFO) {
          printf("resetting truss pose.\n");
          fflush(stdout);
        }
        initializeCfgAndTrussPoses();
      }
      firstTime = 0;
    }
    if (firstTime) firstTime = 0;

    /* encouragement to make steps */
    if (tpm && success) {
      double num_strides = tp->len / stride;
      tpm->completed += (0.8 / num_strides) * walkingWeight;
    }

    //    printf("a movingPt to xworld = %e\n",(abs(movingPt->xworld -
    //    p->waypt[3]))); printf("a fixedPt to xworld =
    //    %e\n",(abs(fixedPt->xworld - p->waypt[3])));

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

  // encouragement to move in general
  if (!success && tpm) {
    /*    triple dir = truss->l->T(tp->goal) - truss->l->T(tp->start);
          dir /= abs(dir);
          completion = ((movingPt->xworld -
       truss->l->T(tp->start))*dir)/tp->len;
          tpm->completed += completion * .2 * walkingWeight; */
    // if (tpm) printf("completion 1 %e %e\n",completion, tpm->completed);

    /*    if (phase == trussPath::MOVING_END) {
          completion = 1.0 - (abs(movingPt->xworld - p->waypt[3]) /
          abs(fixedPt->xworld - p->waypt[3]));
          printf("moving end, completion = %e\n",completion);
          }
          else {
          completion = 1.0 - (abs(movingPt->xworld - p->waypt[3]) /
          abs(fixedPt->xworld - p->waypt[3]));
          printf("moving base, completion = %e\n",completion);
          }*/
    //    printf("movingPt to xworld = %e\n",(abs(movingPt->xworld -
    //    p->waypt[3]))); printf("fixedPt to xworld = %e\n",(abs(fixedPt->xworld
    //    - p->waypt[3])));

    double num_strides = tp->len / stride;

    completion = p->completion();

    printf("completion = %e\n", completion);
    tpm->completed += completion * (0.7 / num_strides) * walkingWeight;
  }

  if (verboseLevel >= SO_INFO) {
    printf("walkAlongTruss: completion = %.3f  (success = %d)\n", completion,
           success);
    fflush(stdout);
  }
  return (success && p_payload->reachedEnd);
}

// reach out to grab payload
int skyEvaluator::grabPayload(void) {
  int success = 1;
  int i;

  printf("grabangle = %e\n", grabAngle);

  int checkCollisions = 0;

  fixedPt = cfg->getEndPoint(0);
  movingPt = cfg->getEndPoint(1);
  payloadPt = cfg->getEndPoint(2);

  // die if not attached
  if (!fixedPt->usePayload || (fixedPt->pl != truss)) {
    if (verboseLevel > SO_NONE) {
      printf("error in skyEvaluator::walkAlongTruss():\n");
      printf("  sky is not already grabbing truss.\n");
      fflush(stdout);
    }
    return 0;
  }

  tmatrix frame;
  p->np = 2;

  //  printf("distance %f, angle %f\n",grabApproach, grabAngle);

  // last point - at goal position
  payload->computeFramePosition(frame, 0, grabAngle);
  decomposeTmatrix(p->orientation[1], p->waypt[1], frame);

  // middle point - above goal position
  p->orientation[0] = p->orientation[1];
  p->waypt[0] = p->waypt[1] + triple(-grabApproach * sin(grabAngle), 0,
                                     grabApproach * cos(grabAngle));

  // p->orientation[1]*
  /*triple(-grabApproach * cos(grabAngle + M_PI/2), 0, grabApproach *
   * sin(grabAngle + M_PI/2))**/
  //    (~p->orientation[1]);

  for (i = 0; i < 2; i++) {
    p->stopAtPoint[i] = 1;
    p->tol[i] = tol;
    p->vTol[i] = vTol;
    p->angleTol[i] = angleTol;
    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(p->waypt[i]);
      PRINT_QUATERNION(p->orientation[i]);
    }
  }

  // p->reset();

  p->l = payload->l;
  p->computeLinkPath = 0;
  p->usePayload = 0;
  p->pl = NULL;

  cfg->setToolPath(payloadPt, p);
  truss->computeToolCoords(fixedPt->xworld, fixedPt->qworld);
  cfg->setPayload(fixedPt, truss);
  // cfg->setToolPath(payloadPt, NULL);

  // success = followPath(p, 1, 1);

  payload->computeToolCoords(payloadPt->xworld, payloadPt->qworld);
  cfg->setPayload(payloadPt, payload);

  cfg->setToolPath(payloadPt, NULL);

  // return success;
  return 1;
}

// Initialize path to pull payload along truss
void skyEvaluator::pullPayloadPath(int segnum) {
  int i;
  int dragAngle;

  fixedPt = NULL;
  movingPt = NULL;

  if (segnum == 0) dragAngle = dragAngle0;
  if (segnum == 1) dragAngle = dragAngle1;
  if (segnum == 2) dragAngle = dragAngle2;

  //
  // first, see which endpoint is attached to the truss
  //
  for (i = 0; i < (cfg->numEndPoints() - 1); i++) {
    endPointRec *pt = cfg->getEndPoint(i);
    if (pt->usePayload == 1 && pt->pl == truss) {
      fixedPt = pt;
    } else {
      movingPt = pt;
    }
    if (fixedPt && movingPt) break;
  }
  payloadPt = cfg->getEndPoint(2);

  // Set the path of the payload end affector
  tmatrix frame;
  p_payload->np = 2;

  // First point, above one end of truss
  truss->computeFramePosition(frame, segnum, approachDist, 0, dragAngle);
  decomposeTmatrix(p_payload->orientation[0], p_payload->waypt[0], frame);

  p_payload->waypt[0] += p_payload->orientation[0] * triple(0, 0, dragDist) *
                         (~p_payload->orientation[0]);

  // Second point, above opposite end of truss
  truss->computeFramePosition(frame, segnum, -1 * approachDist, 0, dragAngle);
  decomposeTmatrix(p_payload->orientation[1], p_payload->waypt[1], frame);

  p_payload->waypt[1] += p_payload->orientation[1] * triple(0, 0, dragDist) *
                         (~p_payload->orientation[1]);

  for (i = 0; i < 2; i++) {
    p_payload->stopAtPoint[i] = 1;
    p_payload->tol[i] = tol;
    p_payload->vTol[i] = vTol;
    p_payload->angleTol[i] = angleTol;
    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(p_payload->waypt[i]);
      PRINT_QUATERNION(p_payload->orientation[i]);
    }
  }

  p_payload->l = truss->l;
  p_payload->computeLinkPath = 0;
  p_payload->usePayload = 1;
  p_payload->pl = payload;

  cfg->setToolPath(payloadPt, p_payload);
  // cfg->setToolPath(payloadPt, NULL);
  truss->computeToolCoords(fixedPt->xworld, fixedPt->qworld);
  cfg->setPayload(fixedPt, truss);
}

// evaluates the configuration set by init()
int skyEvaluator::evaluateConfiguration(void) {
  tmatrix frame;
  int success = 1;
  int curseg;
  extern void setMinSV(double);

  setMinSV(1e-4);

  initializeCfgAndTrussPoses();

  printf("finished initializecfgandtrussposes\n");

  resetTimer();

  resetMetrics(&metrics);

  initDisplay();
  updateDisplay();

  ffc->singularCount = 0;
  ffc->lastTime = -1;

  cfg->setChainCost(1.0);
  cfg->setBaseCost(1.0);
  cfg->useLimits = 0;
  cfg->gravity = 0;

  dynSolver->useDynamics = useDynamicSimulation;
  dynSolver->setController(ffc);

  if (kinSolver != dynSolver) {
    kinSolver->useDynamics = 0;
    kinSolver->setController(ffc);
  }

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);
  tpm->completed = 0;

  // Reach out to grab the payload (test manipulation ability)
  printf("attempting to grab payload\n");
  success = grabPayload();

  if (success) tpm->completed = graspWeight;

  // walk along truss segment 0
  curseg = 0;
  success = 1;

  if (success) {
    printf("walking along truss\n");
    // initialize payload path
    pullPayloadPath(curseg);

    trussSegment *seg = truss->getSegment(curseg);
    trussPath *tp = new trussPath(seg->p1, seg->p2, seg->q, hOffset, vOffset,
                                  approachDist, approachAngle, transitionDist);
    tp->verboseLevel = verboseLevel;

    success = walkAlongTruss(tp, 0);

    delete tp;

    if (success) tpm->completed = graspWeight + walkingWeight + pullWeight;
  }

  // move to second truss
  curseg = 1;

  if (success) {
    printf("attempting move to second truss\n");
    initializeTransitionPath(p, phase, curseg, 1.0, 0, 0);
    printf("figured out a path\n");
    success = followPath(p);

    updatePhase(1 - phase);

    if (success)
      tpm->completed =
          graspWeight + walkingWeight + pullWeight + transitionWeight;
  }

  // walk along second truss
  if (success) {
    // initialize payload path
    pullPayloadPath(curseg);

    trussSegment *seg = truss->getSegment(curseg);

    trussPath *tp =
        new trussPath(p->waypt[2], seg->p2, seg->q, hOffset, vOffset,
                      approachDist, approachAngle, transitionDist);

    tp->verboseLevel = verboseLevel;

    success = walkAlongTruss(tp, 0);

    delete tp;

    if (success)
      tpm->completed =
          graspWeight + 2 * walkingWeight + 2 * pullWeight + transitionWeight;
  }

  // move to third truss
  curseg = 2;
  if (success) {
    printf("attempting move to third truss\n");
    initializeTransitionPath(p, phase, curseg, 1.0, 0, 0);
    printf("figured out a path\n");
    success = followPath(p);

    updatePhase(1 - phase);

    if (success)
      tpm->completed = graspWeight + 2 * walkingWeight + 2 * pullWeight +
                       2 * transitionWeight;
  }

  // walk along third truss
  if (success) {
    // initialize payload path
    pullPayloadPath(curseg);

    trussSegment *seg = truss->getSegment(curseg);

    trussPath *tp =
        new trussPath(p->waypt[2], seg->p2, seg->q, hOffset, vOffset,
                      approachDist, approachAngle, transitionDist);

    tp->verboseLevel = verboseLevel;

    success = walkAlongTruss(tp, 0);

    delete tp;

    if (success)
      tpm->completed = graspWeight + 3 * walkingWeight + 3 * pullWeight +
                       2 * transitionWeight;
  }

  if (!success) {
    timeMetric *tm = getMetricByName(timeMetric);
    if (tm) tm->setToWorst();
  }

  cleanupDisplay();

  printf("completed: %e\n", tpm->completed);

  return success;
}

int initializeUserEvalDB(void) {
  printf("Adding sky eval types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, elbowLink2, NULL);
  ADD_DB_TYPE(module, tLink, NULL);
  ADD_DB_TYPE(module, skyLink1, NULL);
  ADD_DB_TYPE(module, skyLink2, NULL);
  ADD_DB_TYPE(module, skyLink3, NULL);
  ADD_DB_TYPE(module, skyLink4, NULL);
  ADD_DB_TYPE(module, skyGripper, NULL);
  ADD_DB_TYPE(module, skyGrip2, NULL);
  ADD_DB_TYPE(d2kComponent, trussSection, NULL);
  ADD_DB_TYPE(d2kComponent, trussPayload, NULL);
  ADD_DB_TYPE(evaluator, skyEvaluator, NULL);
  ADD_DB_TYPE(module, skyHub, NULL);
  return 1;
}
