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
//   $Id: sriController.cxx,v 1.16 2003/01/07 17:42:38 xrayjones Exp $
//
// Change history:
//   $Log: sriController.cxx,v $
//   Revision 1.16  2003/01/07 17:42:38  xrayjones
//   Fixed uninitialized return value in init()
//
//   Revision 1.15  2002/01/29 06:16:32  xrayjones
//   Reorganizing
//
//   Revision 1.14  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.13  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <path.h>
#include <svd.h>
#include <sriController.h>
#include <jointController.h>
#include <sri.h>

DEFINE_CLASS_ID(sriController);

sriController::sriController(void) {
  ignoreLimitThresh = 0.1;
  gradientStepSize = 0.001;
  doGradientDescent = 1;

  lastOmega = -1;
  mu = 0.1;
  minSingularValue = 0.05;
  minRate = 0.0001;
  lambda0 = 0.0003;
  singularCount = 0;
  mode = NORMAL;

  lastTime = -1;
  reachedFirst = 0;

  dirP = NULL;

  // arrays for measuring progress
  lastNumEndPts = -1;
  lastCompletion = 0;
  lastVelCmd = NULL;
  lastPos = NULL;
  lastQ = NULL;

  cfg = NULL;

  jtCtrl = NULL;
  jointControllerName = NULL;
}

sriController::~sriController(void) {
  if (dirP) delete dirP;

  if (lastCompletion) delete[] lastCompletion;
  if (lastVelCmd) delete[] lastVelCmd;
  if (lastPos) delete[] lastPos;
  if (lastQ) delete[] lastQ;
}

int sriController::init(std::vector<configuration *> *Cfgs) {
  int i, retval = 1;

  if (!controller::init(Cfgs)) {
    return 0;
  }

  resizeVector(dx, cfg->J->nrows());
  resizeVector(velCmd, cfg->vel.size());
  resizeVector(cost, cfg->vel.size());
  resizeVector(maxVel, cfg->vel.size());

  if (lastNumEndPts != cfg->numEndPoints()) {
    if (lastNumEndPts > 0) {
      // need to delete existing arrays
      delete[] lastCompletion;
      delete[] lastVelCmd;
      delete[] lastPos;
      delete[] lastQ;
    }
    lastNumEndPts = cfg->numEndPoints();
    lastCompletion = new double[lastNumEndPts];
    lastVelCmd = new vector[lastNumEndPts];
    lastPos = new triple[lastNumEndPts];
    lastQ = new quaternion[lastNumEndPts];

    for (i = 0; i < lastNumEndPts; i++) {
      lastCompletion[i] = 0;
      lastPos[i] = 0;
      lastQ[i] = 0;
    }
  }

  singularCount = 0;
  lastOmega = -1;
  mode = NORMAL;
  lastTime = -1;
  reachedFirst = 0;

  return retval;
}

int sriController::readParams(paramParser *parser) {
  parser->QGET_DOUBLE(mu);
  parser->QGET_DOUBLE(minSingularValue);
  parser->QGET_DOUBLE(lambda0);
  parser->QGET_DOUBLE(ignoreLimitThresh);
  parser->QGET_DOUBLE(gradientStepSize);
  parser->QGET_DOUBLE(minRate);
  parser->QGET_INT(doGradientDescent);
  if (parser->QGET_STRING(jointControllerName)) {
    jointControllerName = copyString(jointControllerName);
  }

  return controller::readParams(parser);
}

int sriController::madeProgress(double currentTime) {
  int i, j;
  endPointRec *endPt;
  vector gv(6);
  int _madeProgress = 0;

  reachedFirst = 1;

  if (lastTime >= 0) {
    //
    // see if any tools have reached the next target point in their paths
    //
    for (i = 0; i < cfg->numEndPoints(); i++) {
      // get relevant data
      endPt = cfg->getEndPoint(i);
      genericPath *p = (genericPath *)(endPt->userData);
      if (!p) continue;

      if (p->completion() != lastCompletion[i]) {
        _madeProgress = 1;
        break;
      }

      //
      // compute velocity towards target point for each tool
      //
      double cmdVel = abs(lastVelCmd[i]);
      triple vel = (endPt->xworld - lastPos[i]) / (currentTime - lastTime);
      triple omega =
          computeOmega(lastQ[i], endPt->qworld, currentTime - lastTime);
      lastPos[i] = endPt->xworld;
      lastQ[i] = endPt->qworld;
      for (j = 0; j < 3; j++) {
        gv(j) = vel(j);
        gv(j + 3) = omega(j);
      }

      double dot = 0;

      if (abs(gv) > minRate) {
        dot = fabs(gv * lastVelCmd[i]) / (abs(gv) * cmdVel);
      }

      if (dot > 0.1 || cmdVel < 1e-2) {
        _madeProgress = 1;
        break;
      }
#if 0
      else {
	logPrintf("sriController::madeProgress(): dot: %g  cmdVel: %g\n",  
	       dot, cmdVel);
      }
#endif
    }
  }

  if (mode == FIND_MECH_POSE) {
    for (i = 0; i < cfg->numEndPoints(); i++) {
      // get relevant data
      endPt = cfg->getEndPoint(i);
      genericPath *p = (genericPath *)(endPt->userData);

      if (!p->reachedStart) {
        reachedFirst = 0;
      }
    }
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPt = cfg->getEndPoint(i);
    if (endPt->userData)
      lastCompletion[i] = ((genericPath *)(endPt->userData))->completion();
  }

  lastTime = currentTime;

  return _madeProgress;
}

int sriController::simInit(d2kSimulator *Sim) {
  int i;

  if (!controller::simInit(Sim)) {
    logError("sriController::simInit");
    logPrintf("  controller::simInit() failed\n");
    return 0;
  }

  if (jointControllerName) {
    jtCtrl = (jointController *)sim->getComponentByLabel(jointControllerName);
    if (!jtCtrl) {
      logError("sriController::simInit");
      logPrintf("  couldn't find simComponent named %s\n", jointControllerName);
      return 0;
    }
  }

  return 1;
}

int sriController::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = controller::setVariables(taskParams);

  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "mu")) {
      mu = p->val;
    } else if (!strcmp(varname, "minSingularValue")) {
      minSingularValue = p->val;
    } else if (!strcmp(varname, "lambda0")) {
      lambda0 = p->val;
    } else if (!strcmp(varname, "ignoreLimitThresh")) {
      ignoreLimitThresh = p->val;
    } else if (!strcmp(varname, "gradientStepSize")) {
      gradientStepSize = p->val;
    } else if (!strcmp(varname, "doGradientDescent")) {
      doGradientDescent = p->ival;
    }
  }

  return retval;
}

void sriController::setMode(sriControllerMode m) {
  mode = m;

  switch (mode) {
    case FIND_BASE_POSE:
      cfg->setMotionMode(configuration::BASE_ONLY);
      if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(1);
      break;
    case FIND_MECH_POSE:
      cfg->setMotionMode(configuration::ALL);
      if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(1);
      break;
    case NORMAL:
      cfg->setMotionMode(configuration::ALL);
      if (cfg->base->isBase()) ((baseModule *)(cfg->base))->setFullMotion(0);
      break;
  }
  lastOmega = 1.0;
}

int sriController::computeTorqueCommand(double currentTime, int &accComputed) {
  int i;

  computeAccelerationCommand(currentTime);
  if (jtCtrl) {
    Tcmd = 0;
    accComputed = 0;

    for (i = 0; i < velCmd.size(); i++) {
      joint *jt = cfg->getJointByDOF(i);
      if (!jt) continue;
      singleJointController *sjc = jtCtrl->ctrl(jt);
      if (sjc->getMode() != singleJointController::VELOCITY) {
        sjc->setVelocityCommand(velCmd(i));
      } else {
        jtCtrl->ctrl(jt)->v = velCmd(i);
      }
    }
  } else {
    mech->getDynamicEquations(NULL, NULL);
    Tcmd = mech->M * accCmd + mech->V;
    accComputed = 1;
  }

  return 1;
}

int sriController::computeAccelerationCommand(double currentTime) {
  triple pt, pt2, v;
  int j, k, offset;
  double scale;
  endPointRec *endPt;
  triple endPoint;
  quaternion qtool;
  int hasNullspace, singular, ignoringDirections;
  int numUsedEndpoints = 0;

  offset = 0;
  singular = 0;
  ignoringDirections = 0;

  // compute jacobian, and joint commands from SRI/SVD
  cfg->computeJacobian();
  dx = (*cfg->J) * cfg->vel;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\n\nsriController::computeAccelerationCommand\n");
    PRINT_MATRIX(*cfg->J);
  }

  // compute desired endpoint velocities
  for (j = 0; j < cfg->numEndPoints(); j++) {
    // get relevant data
    endPt = cfg->getEndPoint(j);

    if (endPt->userData) {
      FIXME();
      genericPath *mypath = (genericPath *)(endPt->userData);

      // get vector containing endpoint velocity
      vector dxblock;

      // compute endpoint motion for next pt on path
      for (k = 0; k < 3; k++) {
        mypath->lastVel(k) = dx(offset + k);
        mypath->lastOmega(k) = dx(offset + k + 3);
      }

      dxblock = mypath->computeVel(maxDt());
      lastVelCmd[j] = dxblock;
      // insert it into vector for whole mechanism
      for (k = 0; k < dxblock.size(); k++) {
        dx(offset) = dxblock(k);
        offset++;
      }

      if (IS_OF_TYPE(mypath, path, 1)) {
        if (((path *)mypath)->P) ignoringDirections = 1;
      }
      numUsedEndpoints++;
    }
  }

  if (!numUsedEndpoints && verboseLevel >= SO_WARNINGS) {
    logWarning("sriController::computeAccelerationCommand");
    logPrintf("  no endpoint paths specified.\n");
  }

  if (ignoringDirections) {
    if (!dirP) composeProjectionMatrix();

    *cfg->J = (*dirP) * (*cfg->J);
    dx = (*dirP) * dx;
  }

  velCmd = computeSRIJointDiffs(cfg->J, dx, lastOmega, mu, lambda0, singular,
                                hasNullspace, &nullSpace, NULL, NULL,
                                minSingularValue);
  if (verboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(cfg->vel);
    PRINT_VECTOR(velCmd);
    PRINT_VECTOR(*cfg->J * velCmd);
    PRINT_VECTOR(dx);
    logPrintf("lastOmega: %.4f mu:%.4f lambda0: %.4f singular: %d hasNS: %d\n",
              lastOmega, mu, lambda0, singular, hasNullspace);
  }

  if (singular != 0) {
    singularCount++;
    if (verboseLevel >= SO_INFO) {
      logPrintf("singularCount: %d\n", singularCount);
    }
    fflush(stdout);
  }

  if (doGradientDescent && hasNullspace == 1) {
    // do redunancy optimization to avoid joint limits
    if (limitGradient.size() != velCmd.size()) {
      limitGradient.resize(velCmd.size());
    }

    cfg->computeLimitGradient(limitGradient);

    // if mech is not near joint limits, don't bother w/ trying to avoid them
    if (abs(limitGradient) >= ignoreLimitThresh) {
      if (nullSpace.ncols() > 0) {
        if (P.nrows() != nullSpace.nrows()) {
          P.resize(nullSpace.nrows(), nullSpace.nrows());
        }
        // was ns*inv(nsTns)*nsT
        P = nullSpace * transpose(nullSpace);

        // take step in gradient direction, projected onto NS
        velCmd -= gradientStepSize * P * limitGradient;
      }
    }
  }

  //////////////////////////////////////////////////////
  // limit the velocity vector based on max joint rates
  //////////////////////////////////////////////////////
  scale = 1.0;

  cfg->getCostVector(cost);
  cfg->getMaxVelocityVector(maxVel);

  // make sure max joint velocity is reasonable
  for (j = 0; j < velCmd.size(); j++) {
    double jtVel = fabs(velCmd(j)) / cost(j);
    double mv = (mode == NORMAL ? maxVel(j) : 6.0);
    if (jtVel > mv) {
      double tempScale = maxVel(j) / jtVel;
      if (tempScale < scale) scale = tempScale;
    }
  }

  velCmd *= scale;

  //////////////////////////////////////////////////////
  // compute the acceleration command
  //////////////////////////////////////////////////////
  accCmd = velCmd;
  accCmd -= cfg->vel;
  accCmd /= maxDt();

  return 1;
}

double breakTime = 1e6;

void sriController::composeProjectionMatrix() {
  int i, j, k;
  int offset;
  endPointRec *endPt;
  int size = 6 * cfg->numEndPoints();

  if (!dirP) {
    dirP = new matrix(size, size);
  }

  bzero(dirP->elem(), size * size * sizeof(double));

  offset = 0;

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPt = cfg->getEndPoint(i);
    path *p = (path *)(endPt->userData);

    FIXME();

    if (p && IS_OF_TYPE(p, path, 1) && p->P) {
      // copy matrix from path

      for (j = 0; j < 6; j++) {
        for (k = 0; k < 6; k++) {
          (*dirP)(offset + j, offset + k) = (*p->P)(j, k);
        }
      }
    } else {
      // no projection matrix, or no path, so just use identity matrix

      for (j = 0; j < 6; j++) {
        for (k = 0; k < 6; k++) {
          (*dirP)(offset + j, offset + k) = (j == k) ? 1 : 0;
        }
      }
    }

    offset += 6;
  }

  if (verboseLevel >= SO_DEBUG) {
    VPRINT_MATRIX(*dirP, 1);
  }
}
