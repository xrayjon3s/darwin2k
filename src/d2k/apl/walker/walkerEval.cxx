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
#include "trussPath.h"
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

  retval &= theSimParser.pushContext("walkerEvaluator");

  stopAfterWalking = 0;
  theSimParser.QGET_INT(stopAfterWalking);
  retval &= theSimParser.GET_QUANTITY(inspectionStandoff, "m");
  retval &= readWalkingParams();

  theSimParser.popContext();

  return retval;
}

payload *walkerEvaluator::findTruss(void) {
  panel = getComponentByType(panelSection, 1);
  return panel;
}

int walkerEvaluator::init(std::vector<configuration *> *Cfgs) {
  if (!trussWalker::init(Cfgs)) return 0;

  panel->setConnectorPosition(panelSection::LOWER, 0, 0, 0.3);
  return 1;
}

// setVariables is called after init(cfgs)
int walkerEvaluator::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  const int retval = trussWalker::setVariables(taskParams);

  for (const taskParamRecord *taskParam : *taskParams) {
    if (taskParam->varName == "inspectionStandoff") {
      inspectionStandoff = taskParam->p->val;
    }
  }

  return retval;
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
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 1,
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
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0, 0, M_PI);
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
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 0, -0.3, 0,
                              3 * M_PI / 4);
  decomposeTmatrix(p->orientation[0], p->waypt[0], frame);

  // second point
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 0, -0.3, 0,
                              5 * M_PI / 4);
  decomposeTmatrix(p->orientation[1], p->waypt[1], frame);

  // third point
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.3, 0,
                              5 * M_PI / 4);
  decomposeTmatrix(p->orientation[2], p->waypt[2], frame);

  // fourth point
  panel->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.3, 0,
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

// evaluates the configuration set by init()
int walkerEvaluator::evaluateConfiguration(void) {
  tmatrix frame;
  int success = 1;
  double completion = 0.0;

  startEvaluation();

  ///////////////////////////////////
  // walk along truss segment
  ///////////////////////////////////

  trussSegment *seg = panel->getSegment(panelSection::LOWER, 0, 0);
  trussPath *tp = new trussPath(seg->p1, seg->p2, seg->q, hOffset, vOffset,
                                approachDist, approachAngle, transitionDist);
  tp->verboseLevel = verboseLevel;

  taskCompletionMetric *tpm = getMetricByName(taskCompletionMetric);

  success = walkAlongTruss(tp, 1);
  if (tpm) tpm->completed = walkCompletion * walkingWeight;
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
      panel->computeFramePosition(frame, panelSection::VERTICAL, 0, 1, 1.0, 0,
                                  0);
      initializeTransitionPath(p, frame);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // move to second lower beam
    //////////////////////////////////////////////////////////////////
    if (success) {
      panel->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.8, 0, 0);
      initializeTransitionPath(p, frame);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // rotate around
    //////////////////////////////////////////////////////////////////
    if (success) {
      panel->computeFramePosition(frame, panelSection::LOWER, 0, 1,
                                  0.8 + inspectionStandoff, 0, 0);
      initializeTransitionPath(p, frame);
      success = followPath(p);
      if (success && tpm) tpm->completed += transitionWeight;
      updatePhase(1 - phase);
    }
    completion += transitionWeight;

    //////////////////////////////////////////////////////////////////
    // rotate around
    //////////////////////////////////////////////////////////////////
    if (success) {
      panel->computeFramePosition(frame, panelSection::LOWER, 0, 1, 0.8, 0,
                                  M_PI / 2);
      initializeTransitionPath(p, frame);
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
  finishEvaluation(success);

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
