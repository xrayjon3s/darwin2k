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
//   $Id: ffController.cxx,v 1.14 2002/01/29 06:16:32 xrayjones Exp $
//
// Change history:
//   $Log: ffController.cxx,v $
//   Revision 1.14  2002/01/29 06:16:32  xrayjones
//   Reorganizing
//
//   Revision 1.13  2002/01/28 17:40:15  xrayjones
//   Minor fixes
//
//   Revision 1.12  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.11  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop

#include <path.h>
#include <svd.h>
#include <sri.h>
#include <ffController.h>
#include <jointController.h>
#include <dynoSvals.h>  //TEMP

DEFINE_CLASS_ID(ffController);

ffController::ffController(void) : sriController() {}

ffController::~ffController(void) {}

int ffController::init(std::vector<configuration *> *Cfgs) {
  int retval = 1;

  if (!sriController::init(Cfgs)) {
    return 0;
  }

  if (!cfg->baseIsMobile()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("ffController::init");
      logPrintf("  base is not mobile.\n");
    }
    return 0;
  }

  base = cfg->getBase();

  baseSize = base->numDOF();
  chainSize = mech->numDOFs - baseSize;

  resizeMatrix(Mcc, chainSize, chainSize);
  resizeMatrix(Mcb, chainSize, baseSize);
  resizeMatrix(Mbc, baseSize, chainSize);
  resizeMatrix(Mbb, baseSize, baseSize);
  resizeMatrix(MbbInv, baseSize, baseSize);

  resizeVector(tb, baseSize);
  resizeVector(kb, baseSize);
  resizeVector(ab, baseSize);

  resizeVector(tc, chainSize);
  resizeVector(kc, chainSize);
  resizeVector(ac, chainSize);

  // can use dx as-is (was resized in sriController::init())
  resizeVector(vc, chainSize);
  resizeMatrix(Jc, cfg->J->nrows(), chainSize);
  unusedRows = new int[cfg->outputDOFs];
  bzero(unusedRows, cfg->outputDOFs * sizeof(int));
  tb = 0;

  return retval;
}

int ffController::cleanup(void) {
  if (!cfg) return 1;
  delete[] unusedRows;

  return sriController::cleanup();
}

int ffController::readParams(paramParser *parser) {
  return sriController::readParams(parser);
}

int ffController::madeProgress(double currentTime) {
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
      if (!endPt->userData || !IS_OF_TYPE(endPt->userData, genericPath, 1)) {
        continue;
      }
      genericPath *p = (genericPath *)(endPt->userData);

      if (p->completion() > lastCompletion[i]) {
        _madeProgress = 1;
        break;
      }

      //
      // compute velocity towards target point for each tool
      //
      quaternion &q = cfg->mech->root->Q;
      quaternion qinv = ~q;

      // transform endpoint pos, orientation to be relative to base
      triple endPtPos = qinv * (endPt->xworld - cfg->mech->root->x) * q;
      quaternion endPtQ = qinv * endPt->qworld;

      double cmdVel = abs(lastVelCmd[i]);
      triple vel = (endPt->xworld - lastPos[i]) / (currentTime - lastTime);
      triple omega =
          computeOmega(lastQ[i], endPt->qworld, currentTime - lastTime);
      lastPos[i] = endPt->xworld;
      lastQ[i] = endPt->qworld;

      if (IS_OF_TYPE(endPt->userData, relativePath, 1) &&
          ((relativePath *)(((genericPath *)(endPt->userData))))->l ==
              cfg->mech->root) {
        vel -= cfg->mech->root->v;
        omega -= cfg->mech->root->omega;
      }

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
    }
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    endPt = cfg->getEndPoint(i);
    if (((genericPath *)(endPt->userData)))
      lastCompletion[i] = ((genericPath *)(endPt->userData))->completion();
  }

  lastTime = currentTime;

  return _madeProgress;
}

int ffController::computeTorqueCommand(double currentTime, int &computedAcc) {
  computeAccelerationCommand(currentTime);

  if (jtCtrl) {
    int i;
    Tcmd = 0;

    PRINT_VECTOR(velCmd);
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
    return 1;
  }

  extractMassMatrixBlocks();

  // compute acceleration of base, assuming 0 base torque
  // pseudoInverse(Mbb, MbbInv);
  // MbbInv = Mbb.inverse();

  // ab = -(MbbInv*(Mbc*ac) + kb);
  if (!choleskySolve(Mbb, ab, -(Mbc * ac + kb), MbbInv, mech->getLock())) {
    doLUD(Mbb, ab, -(Mbc * ac + kb), mech->getLock());
  }

  // compute chain torques
  tc = Mcc * ac + Mcb * ab + kc;

  // copy acceleration into accCmd
  bcopy(ab.elem(), accCmd.elem(), baseSize * sizeof(double));

  // copy torque command into Tcmd
  bzero(Tcmd.elem(), baseSize * sizeof(double));  // base torque is zero
  bcopy(tc.elem(), Tcmd.addr(baseSize), chainSize * sizeof(double));
  computedAcc = 1;

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_VECTOR(ab);
    PRINT_VECTOR(ac);
    PRINT_VECTOR(Tcmd);
  }

  return 1;
}

static void computeBaseVelocityComponent(configuration *cfg, int endPtIndex,
                                         vector &baseVelComp, int offset) {
  int r, c;

  endPointRec *pt = cfg->getEndPoint(endPtIndex);

  for (r = 0; r < 6; r++) {
    baseVelComp(r) = 0;
    for (c = 0; c < 6; c++) {
      baseVelComp(r) += (*cfg->J)(r + offset, c) * cfg->vel(c);
    }
  }
}

int ffController::computeAccelerationCommand(double currentTime) {
  triple pt, pt2, v;
  int i, j, k, offset;
  double scale;
  endPointRec *endPt;
  triple endPoint;
  quaternion qtool;
  int hasNullspace, singular;
  vector baseVelComp(6);
  int subtractBaseVel = 0;
  int *unused = NULL;
  int numUsedEndpoints = 0;
  int ignoringDirections = 0;

  offset = 0;
  singular = 0;

  cfg->computeJacobian();
  computeChainJacobian();
  // bzero(&cfg->vel(0), 6*sizeof(double));
  dx = (*cfg->J) * cfg->vel;
  bzero(unusedRows, cfg->outputDOFs * sizeof(int));
  velCmd = 0;

  // compute desired endpoint velocities
  for (j = 0; j < cfg->numEndPoints(); j++) {
    // get relevant data
    endPt = cfg->getEndPoint(j);

    if (endPt->userData) {
      numUsedEndpoints++;
      subtractBaseVel = 0;
      // get vector containing endpoint velocity
      vector dxblock(6);

      // if the path isn't relative to the base, we should
      // subtract the velocity due to the base's motion
      if (IS_OF_TYPE(endPt->userData, relativePath, 1)) {
        relativePath *p = (relativePath *)(endPt->userData);
        computeBaseVelocityComponent(cfg, j, baseVelComp, offset);

        if (p->l == cfg->mech->root) {
          // path is relative to the base;
          // need to subtract off base velocity from dx
          if (verboseLevel >= SO_DEBUG) {
            PRINT_VECTOR(baseVelComp);
          }
          for (k = 0; k < 6; k++) {
            dx(offset + k) -= baseVelComp(k);
          }
        } else {
          // path is not relative to base, so the path should include
          // effect of base motion on endpoint when computing desired
          // acceleration of endpoint.  in this case, we need to
          // subtract the base's velocity from the commanded velocity
          // later, since the SRI will be used to compute chain velocity
          subtractBaseVel = 1;
        }
      }

      // compute endpoint motion for next pt on path
      for (k = 0; k < 3; k++) {
        ((genericPath *)(endPt->userData))->lastVel(k) = dx(offset + k);
        ((genericPath *)(endPt->userData))->lastOmega(k) = dx(offset + k + 3);
      }

      // dxblock = endPt->userData->computeVel(maxDt(), &base->root->Q);
      dxblock = ((genericPath *)(endPt->userData))->computeVel(maxDt());

      if (IS_OF_TYPE(endPt->userData, path, 1)) {
        if (((path *)(endPt->userData))->P) ignoringDirections = 1;
      }

      lastVelCmd[j] = dxblock;

      if (subtractBaseVel) {
        // path isn't relative to the base, so subtract velocity component
        // due to base.
        dxblock -= baseVelComp;
        if (verboseLevel >= SO_DEBUG) {
          PRINT_VECTOR(baseVelComp);
        }
      }

      // insert it into vector for whole mechanism
      for (k = 0; k < dxblock.size(); k++) {
        dx(offset++) = dxblock(k);
      }
    } else {
      unused = unusedRows;
      // zero the velocity vector
      for (k = 0; k < 6; k++) {
        unusedRows[offset] = 1;
        dx(offset++) = 0;
      }
    }
  }
  if (!numUsedEndpoints && verboseLevel >= SO_WARNINGS) {
    logWarning("ffController::computeAccelerationCommand");
    logPrintf("  no endpoint paths specified.\n");
  }

  if (ignoringDirections) {
    if (!dirP) composeProjectionMatrix();

    Jc = (*dirP) * Jc;
    dx = (*dirP) * dx;
  }

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(Jc);
  }

  vc = computeSRIJointDiffs(
      &Jc, dx, lastOmega, mu, lambda0, singular, hasNullspace, &nullSpace,
      mech->getLock() ? mech->getLock() + baseSize : NULL, unused);

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("diff: %g\n", abs(Jc * vc - dx));
    if (abs(Jc * vc - dx) > abs(dx) * 1e-2) {
      PRINT_VECTOR(vc);
      PRINT_VECTOR(Jc * vc);
      PRINT_VECTOR(dx);
    }
    logPrintf("hasNullspace: %d  singular: %d  mu: %g lambda0: %g\n",
              hasNullspace, singular, mu, lambda0);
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
    if (limitGradient.size() != vc.size()) {
      limitGradient.resize(vc.size());
    }
    vector tempLimitGradient(velCmd.size());

    cfg->computeLimitGradient(tempLimitGradient);
    bcopy(tempLimitGradient.addr(baseSize), limitGradient.elem(),
          chainSize * sizeof(double));

    // if mech is not near joint limits, don't bother w/ trying to avoid them
    if (abs(limitGradient) >= ignoreLimitThresh) {
      if (nullSpace.ncols() > 0) {
        P = nullSpace * transpose(nullSpace);

        // take step in gradient direction, projected onto NS
        vector step = gradientStepSize * P * limitGradient;
        if (abs(step) < abs(vc) * 0.1) {
          vc -= step;
        }
      }
    }
  }

  //////////////////////////////////////////////////////
  // limit the velocity vector based on max joint rates
  //////////////////////////////////////////////////////
  scale = 1.0;

  cfg->getCostVector(cost);
  cfg->getMaxVelocityVector(maxVel);

#if 0
  // make sure max joint velocity is reasonable 
  for (j = 0; j < vc.size(); j++) {
    double jtVel = fabs(vc(j))/cost(j+baseSize);
    double mv = (mode == NORMAL ? maxVel(j+baseSize) : 6.0); 
    if (jtVel > mv) {
      double tempScale = maxVel(j+baseSize)/jtVel;
      if (tempScale < scale) scale = tempScale;
    }
  }
#endif

  vc *= scale;

  //////////////////////////////////////////////////////
  // compute the acceleration command
  //////////////////////////////////////////////////////
  for (i = 0; i < ac.size(); i++) {
    ac(i) = (vc(i) - cfg->vel(i + baseSize)) / maxDt();
  }

  // make sure locked joints aren't moved
  for (i = 0; i < isize(*cfg->chains); i++) {
    serialChain *c = cfg->getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      if (c->getJoint(j)->isLocked(0)) {
        ac(c->offset - baseSize + j) = 0;
      }
    }
  }

  bzero(accCmd.elem(), baseSize * sizeof(double));  // can probably do w/o this
  bcopy(ac.elem(), accCmd.addr(baseSize), chainSize * sizeof(double));

  bzero(velCmd.elem(), baseSize * sizeof(double));
  bcopy(vc.elem(), velCmd.addr(baseSize), chainSize * sizeof(double));

  return 1;
}

void ffController::computeChainJacobian(void) {
  for (int row = 0; row < cfg->J->nrows(); row++) {
    bcopy(&(*cfg->J)(row, baseSize), &Jc(row, 0), Jc.ncols() * sizeof(double));
  }
}

void ffController::extractMassMatrixBlocks(void) {
  int row;
  int i;
  //
  // extract Mbb, Mbc from mech->M
  //

  for (row = 0; row < baseSize; row++) {
    // copy first baseSize elements into Mbb
    bcopy(&(mech->M)(row, 0), &Mbb(row, 0), baseSize * sizeof(double));

    // copy remaining chainSize elements into Mbc
    bcopy(&(mech->M)(row, baseSize), &Mbc(row, 0), chainSize * sizeof(double));
  }

  //
  // extract Mcb, Mcc from mech->M
  //
  for (; row < mech->numDOFs; row++) {
    // copy first baseSize elements into Mcb
    bcopy(&(mech->M)(row, 0), &Mcb(row - baseSize, 0),
          baseSize * sizeof(double));

    // copy remaining chainSize elements into Mcc
    bcopy(&(mech->M)(row, baseSize), &Mcc(row - baseSize, 0),
          chainSize * sizeof(double));
  }

  //
  // extract kb, kc from V
  //
  bcopy(mech->V.addr(0), kb.elem(), baseSize * sizeof(double));
  bcopy(mech->V.addr(baseSize), kc.elem(), chainSize * sizeof(double));

  const int *locked = mech->getLock();

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(mech->M);
    PRINT_MATRIX(Mbb);
    PRINT_MATRIX(Mbc);
    PRINT_MATRIX(Mcb);
    PRINT_MATRIX(Mcc);
    PRINT_VECTOR(mech->V);
    PRINT_VECTOR(kb);
    PRINT_VECTOR(kc);

    if (locked) {
      logPrintf("locked: \n");
      for (i = 0; i < mech->numDOFs; i++) {
        logPrintf("%d", locked[i]);
      }
      logPrintf("\n");
    }

    logPrintf("joint locked: \n");
    for (i = 0; i < mech->numDOFs; i++) {
      joint *jt = cfg->getJointByDOF(i);
      if (jt) {
        logPrintf("%d", jt->isLocked(0));
      } else {
        logPrintf("b");
      }
    }
    logPrintf("\n");

    logPrintf("joint accS->v: \n");
    for (i = 0; i < mech->numDOFs; i++) {
      joint *jt = cfg->getJointByDOF(i);
      if (jt) {
        logPrintf("%d", jt->accS[0]->v[jt->offset + 1]);
      } else {
        logPrintf("b");
      }
    }
    logPrintf("\n");
  }
}
