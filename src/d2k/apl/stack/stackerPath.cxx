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

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <configuration.h>
#include <paramParser.h>
#include <stackModules.h>
#include <stackerPath.h>
#include <synDB.h>

DEFINE_CLASS_ID(stackerPath);

stackerPath::stackerPath(void) {
  usingGantry = 0;
  armCost = 10.0;
}

int stackerPath::readParams(paramParser *p) {
  // The path depends on the stackerBase, so there's no file; init() sets it.
  np = 15;
  int retval = readMotionParams(p);
  p->QGET_DOUBLE(armCost);
  return retval;
}

int stackerPath::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  std::vector<taskParamRecord *> others;
  for (taskParamRecord *taskParam : *taskParams) {
    if (taskParam->varName == "armCost") {
      armCost = taskParam->p->val;
    } else {
      others.push_back(taskParam);
    }
  }
  return path::setVariables(&others);
}

void stackerPath::setWaypoints(const stackerBase *base) {
  const int z = base->nz - 1;
  const int y = base->ny - 1;
  int i = 0;

  // approach a bin, enter it, and leave it
  auto visitBin = [&](int column, int row) {
    base->getBinApproachPosition(column, row, waypt[i], orientation[i]);
    i++;
    base->getBinGoalPosition(column, row, waypt[i], orientation[i]);
    i++;
    base->getBinApproachPosition(column, row, waypt[i], orientation[i]);
    i++;
  };
  auto visitGoal = [&] {
    base->getGoalPosition(waypt[i], orientation[i]);
    i++;
  };

  visitGoal();
  visitBin(0, 0);  // place carrier
  visitBin(y, 0);  // get carrier
  visitGoal();
  visitBin(0, z);  // place carrier
  visitBin(y, z);  // get carrier
  visitGoal();
  stopAtPoint.assign(np, 1);
}

int stackerPath::init(std::vector<configuration *> *cfgs) {
  if (!path::init(cfgs)) return 0;
  configuration *robot = (*cfgs)[0];

  if (!IS_OF_TYPE(robot->getModule(0), stackerBase, 1)) {
    logError("stackerPath::init");
    logPrintf("  the base must be a stackerBase.\n");
    return 0;
  }
  setWaypoints((const stackerBase *)robot->getModule(0));
  usingGantry = robot->numModules() > 1 &&
                IS_OF_TYPE(robot->getModule(1), stackerGantry, 1);
  return 1;
}

int stackerPath::movingToNextBin(void) const {
  switch (targetPt) {
    case 0:
    case 1:
    case 4:
    case 7:
    case 8:
    case 11:
    case 14:
      return 1;
    default:
      return 0;
  }
}

vector stackerPath::computeVel(double dt, quaternion *outputFrame) {
  // this may choose a new target
  const vector v = path::computeVel(dt, outputFrame);
  if (usingGantry) updateJoints();
  return v;
}

void stackerPath::updateJoints(void) {
  // The robot has to turn around between the rack and the platform, and moves
  // the arm and the gantry at the same time. In front of the rack, the gantry
  // moves from bin to bin, and the arm moves in and out.
  const bool useBoth =
      targetPt <= 1 || targetPt == 7 || targetPt == 8 || targetPt == 14;
  const bool useArm = useBoth || !movingToNextBin();
  const bool useGantry = useBoth || movingToNextBin();

  cfg->setChainCost(useBoth ? armCost : 1.0);
  for (int i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);
    for (int k = 0; k < c->numJoints(); k++) {
      joint *jt = c->getJoint(k);
      const bool isGantry =
          jt->owner && IS_OF_TYPE(jt->owner, stackerGantry, 1);
      if (isGantry) c->cost(k) = 1.0;
      const int lock = isGantry ? !useGantry : !useArm;
      for (int j = 0; j < jt->dim(); j++) {
        if (jt->isLocked(j) != lock) jt->setLock(j, lock);
      }
    }
  }
}

int initializeUserstackEvalDB(void) {
  printf("Adding stacker eval types.\n");
  fflush(stdout);
  addStackerModules();
  ADD_DB_TYPE(d2kComponent, stackerPath, NULL);
  return 1;
}

MAKE_C_DB_COVER(stackEval);
