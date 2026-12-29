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
//   $Id: stackerPath.cxx,v 1.6 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: stackerPath.cxx,v $
//   Revision 1.6  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <stackLocal.h>
#pragma hdrstop

#include <paramParser.h>
#include <stackerPath.h>
#include <payload.h>

int stackerPath::readParams(paramParser *p) {
  int j;

  np = 15;
  waypt = new triple[15];
  orientation = new quaternion[15];
  stopAtPoint = new int[15];

  for (j = 0; j < 15; j++) {
    stopAtPoint[j] = 1;
  }
  endPtNum = 0;
  pathNum = 0;

  usePayload = 1;
  payloadConnectorID = 0;
  p->GET_STRING(payloadLabel);
  payloadLabel = copyString(payloadLabel);
  armCost = 10.0;

  p->GET_DOUBLE(tol);
  p->GET_DOUBLE(angleTol);
  p->GET_DOUBLE(vTol);
  p->GET_DOUBLE(vel);
  p->GET_DOUBLE(omega);
  p->GET_DOUBLE(maxOmegaDot);
  p->GET_DOUBLE(maxAcc);
  p->QGET_DOUBLE(armCost);

  pdThresh = 1.2 * vel * vel / (2 * maxAcc);
  kv = (-2 * vel + 2 * sqrt(vel * vel + 4 * maxAcc * pdThresh)) / pdThresh;
  kp = kv * kv / 4;

  printf("pdThresh: %.3f  kv: %.3f  kp: %.3f\n", pdThresh, kv, kp);

  qpdThresh = 1.2 * omega * omega / (2 * maxOmegaDot);
  qkv = (-2 * omega + 2 * sqrt(omega * omega + 4 * maxOmegaDot * qpdThresh)) /
        qpdThresh;
  qkp = qkv * qkv / 4;

  printf("qpdThresh: %.3f  qkv: %.3f  qkp: %.3f\n", qpdThresh, qkv, qkp);

  return 1;
}

int stackerPath::simInit(evaluator *ev) {
  int retval = d2kComponent::simInit(ev);

  pl = (payload *)sim->getComponentByLabel(payloadLabel);
  if (!pl) {
    printf("Error in path::simInit():\n");
    printf("  Couldn't find payload %s\n", payloadLabel);
    return 0;
  }

  return retval;
}

int stackerPath::setVariables(const ptrList *taskParams) {
  int retval = path::setVariables(taskParams);

  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam =
        (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varName = taskParam->varName;

    if (!strcmp(varName, "armCost")) {
      armCost = p->val;
    }
  }
  return retval;
}

int stackerPath::init(ptrList *cfgs) {
  module *mod = cfg->getModule(0);
  stackerBase *base;

  if (!IS_OF_TYPE(mod, stackerBase, 1)) {
    printf("error in stackerPath::init(): base must be a stackerBase.\n");
    return 0;
  }
  base = (stackerBase *)mod;

  if (IS_OF_TYPE(cfg->getModule(1), stackerGantry, 1)) {
    usingGantry = 1;
  } else
    usingGantry = 0;

  int z = base->nz - 1;
  int y = base->ny - 1;

  // start at goal
  base->getGoalPosition(waypt[0], orientation[0]);

  // move to bin 0, 0 (place carrier)
  base->getBinApproachPosition(0, 0, waypt[1], orientation[1]);
  base->getBinGoalPosition(0, 0, waypt[2], orientation[2]);
  base->getBinApproachPosition(0, 0, waypt[3], orientation[3]);

  // move to bin y, 0 (get carrier)
  base->getBinApproachPosition(y, 0, waypt[4], orientation[4]);
  base->getBinGoalPosition(y, 0, waypt[5], orientation[5]);
  base->getBinApproachPosition(y, 0, waypt[6], orientation[6]);

  // move to goal
  base->getGoalPosition(waypt[7], orientation[7]);

  // move to bin 0, z (place carrier)
  base->getBinApproachPosition(0, z, waypt[8], orientation[8]);
  base->getBinGoalPosition(0, z, waypt[9], orientation[9]);
  base->getBinApproachPosition(0, z, waypt[10], orientation[10]);

  // move to bin y, z (get carrier)
  base->getBinApproachPosition(y, z, waypt[11], orientation[11]);
  base->getBinGoalPosition(y, z, waypt[12], orientation[12]);
  base->getBinApproachPosition(y, z, waypt[13], orientation[13]);

  // move to goal
  base->getGoalPosition(waypt[14], orientation[14]);

  pl->alignConnectorToPose(waypt[0], orientation[0], 0);

  return 1;
}

int stackerPath::movingToNextBin(void) {
  if (targetPt == 0 || targetPt == 1 || targetPt == 4 || targetPt == 7 ||
      targetPt == 8 || targetPt == 11 || targetPt == 14)
    return 1;
  return 0;
}

void stackerPath::getPoint(int i, triple &pos, quaternion &q) {
  int j;
  enum { NONE = 0, ARM = 1, GANTRY = 2 };

  pos = waypt[i];
  q = orientation[i];
  if (usingGantry) {
    int setLock = NONE;
    double cost;

    if (targetPt == 0 || targetPt == 7 || targetPt == 8) {
      // moving arm & gantry simultaneously
      cost = armCost;
      cfg->clearLock();
    } else {
      // only moving arm or ganty
      cost = 1.0;
      cfg->allocateLock();
      if (movingToNextBin()) {
        // just moving gantry; lock arm
        setLock = ARM;
      } else {
        // just moving arm; lock gantry
        setLock = GANTRY;
      }
    }
    cfg->setChainCost(cost);

    // set cost for gantry joints to 1.0
    for (j = 0; j < cfg->chains->n; j++) {
      serialChain *c = cfg->getChain(j);
      if (!c->parent) {
        // serial chain is rooted at base; 1st 2 joints are gantry's
        c->cost(0) = c->cost(1) = 1.0;
        if (setLock == NONE) break;

        for (int k = 0; k < c->numJoints(); k++) {
          if (k < 2) {
            // gantry joints; lock when setLock == GANTRY
            if (setLock == GANTRY)
              cfg->locked[k + c->offset] = 1;
            else
              cfg->locked[k + c->offset] = 0;
          } else {
            // arm joints; lock when setLock == ARM
            if (setLock == ARM)
              cfg->locked[k + c->offset] = 1;
            else
              cfg->locked[k + c->offset] = 0;
          }
        }
      } else {
        // serial chain doesn't contain gantry
        for (int k = 0; k < c->numJoints(); k++) {
          // lock joint if setLock == ARM
          if (setLock == ARM)
            cfg->locked[k + c->offset] = 1;
          else
            cfg->locked[k + c->offset] = 0;
        }
      }
    }
  }
}
