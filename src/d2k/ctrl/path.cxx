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
//   $Id: path.cxx,v 1.11 2005/08/16 17:50:55 xrayjones Exp $
//
// Change history:
//   $Log: path.cxx,v $
//   Revision 1.11  2005/08/16 17:50:55  xrayjones
//   Fixing payload stuff
//
//   Revision 1.10  2002/01/29 06:16:32  xrayjones
//   Reorganizing
//
//   Revision 1.9  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.8  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop

#include <path.h>
#include <payload.h>

extern double simTime;

static triple basis[3] = {triple(1, 0, 0), triple(0, 1, 0), triple(0, 0, 1)};
static int lastTarget;

DEFINE_CLASS_ID(genericPath);
DEFINE_CLASS_ID(path);
DEFINE_CLASS_ID(relativePath);

genericPath::genericPath(void) {
  reachedStart = 0;
  reachedEnd = 0;
  usePayload = 0;
  pl = NULL;
  useAppliedForce = 0;
  toolForce = toolTorque = 0;
  endPt = NULL;
  lastOmega = lastVel = 0;
  alignPayload = 1;
  payloadLabel = NULL;
}

genericPath::~genericPath(void) {
  if (payloadLabel) delete[] payloadLabel;
}

int genericPath::readParams(paramParser *p) {
  int retval = p->GET_INT(endPtNum);
  retval &= p->GET_INT(pathNum);
  p->QGET_INT(verboseLevel);

  p->QGET_INT(usePayload);
  p->QGET_INT(useAppliedForce);

  if (usePayload) {
    retval &= p->GET_INT(payloadConnectorID);
    retval &= p->GET_INT(alignPayload);
    retval &= p->GET_STRING(payloadLabel);
    payloadLabel = copyString(payloadLabel);
  }

  if (useAppliedForce) {
    int quietFlag = verboseLevel < SO_INFO ? 1 : 0;
    p->getDouble("toolForceX", toolForce(0), quietFlag);
    p->getDouble("toolForceY", toolForce(1), quietFlag);
    p->getDouble("toolForceZ", toolForce(2), quietFlag);

    p->getDouble("toolTorqueX", toolTorque(0), quietFlag);
    p->getDouble("toolTorqueY", toolTorque(1), quietFlag);
    p->getDouble("toolTorqueZ", toolTorque(2), quietFlag);
  }

  if (!retval && verboseLevel >= SO_ERRORS) {
    logError("genericPath::readParams");
    logPrintf("  failed to read one or more parameters (see above.)\n");
  }
  return retval;
}

void genericPath::reset(void) {
  reachedStart = reachedEnd = 0;
  lastOmega = lastVel = 0;
}

int genericPath::simInit(d2kSimulator *ev) {
  int retval = d2kComponent::simInit(ev);

  if (usePayload) {
    pl = (payload *)sim->getComponentByLabel(payloadLabel);
    if (!pl) {
      if (verboseLevel >= SO_ERRORS) {
        logError("genericPath::simInit");
        logPrintf("  Couldn't find payload %s\n", payloadLabel);
      }
      return 0;
    }
  }

  return retval;
}

path::path(void) {
  np = 0;

  currentPt = targetPt = -1;
  // tol = 0.002;
  // angleTol = M_PI/20.0;
  // vTol = 0.001;
  vel = 1.0;
  maxAcc = 20.0;
  omega = M_PI / 2;
  maxOmegaDot = M_PI;

  numTranslationsIgnored = 0;
  numRotationsIgnored = 0;
  P = NULL;
  Pt = NULL;
  Pr = NULL;

  waypt = NULL;
  orientation = NULL;
  stopAtPoint = NULL;
  tol = NULL;
  angleTol = NULL;
  vTol = NULL;
  useSameTol = 1;

  KImultiplier = -1;
}

path::~path(void) {
  if (P) delete P;
  if (Pt) delete Pt;
  if (Pr) delete Pr;

  if (waypt) delete[] waypt;
  if (orientation) delete[] orientation;
  if (stopAtPoint) delete[] stopAtPoint;

  if (tol) delete[] tol;
  if (vTol) delete[] vTol;
  if (angleTol) delete[] angleTol;
}

void path::setNumPoints(int n, int UseSameTol) {
  if (waypt) delete[] waypt;
  if (orientation) delete[] orientation;
  if (stopAtPoint) delete[] stopAtPoint;

  if (tol) delete[] tol;
  if (vTol) delete[] vTol;
  if (angleTol) delete[] angleTol;

  np = n;
  useSameTol = UseSameTol;

  if (useSameTol) {
    tol = new double[1];
    vTol = new double[1];
    angleTol = new double[1];
  } else {
    tol = new double[np];
    vTol = new double[np];
    angleTol = new double[np];
  }
  waypt = new triple[np];
  orientation = new quaternion[np];
  stopAtPoint = new int[np];
  bzero(stopAtPoint, np * sizeof(int));
}

int path::readParams(paramParser *p) {
  int j;
  int retval = genericPath::readParams(p);

  const char *pathFilename = NULL;
  retval &= p->GET_INT(np);

  waypt = new triple[np];
  orientation = new quaternion[np];
  stopAtPoint = new int[np];

  bzero(stopAtPoint, np * sizeof(int));

  p->GET_DOUBLE(vel);
  p->GET_DOUBLE(omega);
  p->GET_DOUBLE(maxOmegaDot);
  p->GET_DOUBLE(maxAcc);
  p->QGET_DOUBLE(KImultiplier);

  p->QGET_INT(useSameTol);
  if (useSameTol) {
    tol = new double[1];
    vTol = new double[1];
    angleTol = new double[1];

    tol[0] = 0.002;
    angleTol[0] = M_PI / 20.0;
    vTol[0] = 0.001;

    p->getDouble("tol", tol[0]);
    p->getDouble("vTol", vTol[0]);
    p->getDouble("angleTol", angleTol[0]);
  } else {
    tol = new double[np];
    vTol = new double[np];
    angleTol = new double[np];
  }
  int readPath = 1;
  p->QGET_INT(readPath);

  if (readPath) {
    retval &= p->GET_STRING(pathFilename);

    if (pathFilename) {
      FILE *fp = fopen(pathFilename, "r");
      if (!fp) {
        if (verboseLevel >= SO_ERRORS) {
          logError("path::readParams");
          logPrintf("  Can't open path file %d-%d: %s\n", endPtNum, pathNum,
                    pathFilename);
        }
        return 0;
      }

      for (j = 0; j < np; j++) {
        if (fscanf(fp, "%d", &stopAtPoint[j]) != 1) {
          if (verboseLevel >= SO_ERRORS) {
            logError("path::readParams");
            logPrintf("unable to read stopAtPoint[%d] for %s %s\n", j,
                      className(), label);
          }
          retval = 0;
        }

        if (fscanf(fp, "%lf %lf %lf", &waypt[j](0), &waypt[j](1),
                   &waypt[j](2)) != 3) {
          if (verboseLevel >= SO_ERRORS) {
            logError("path::readParams");
            logPrintf("unable to read waypoint[%d] for %s %s\n", j, className(),
                      label);
          }
          retval = 0;
        }
        if (fscanf(fp, "%lf %lf %lf %lf", &orientation[j].w(),
                   &orientation[j].x(), &orientation[j].y(),
                   &orientation[j].z()) != 4) {
          if (verboseLevel >= SO_ERRORS) {
            logError("path::readParams");
            logPrintf("unable to read orientation[%d] for %s %s\n", j,
                      className(), label);
          }
          retval = 0;
        }
        if (!useSameTol) {
          if (fscanf(fp, "%lf %lf %lf", &tol[j], &angleTol[j], &vTol[j]) != 3) {
            if (verboseLevel >= SO_ERRORS) {
              logError("path::readParams");
              logPrintf("unable to read tolerances for point %d of %s %s\n", j,
                        className(), label);
            }
            retval = 0;
          }
        }
      }
      fclose(fp);
    } else {
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("path::readParams");
        logPrintf("  No pathFilename defined for path %d-%d\n", endPtNum,
                  pathNum);
      }
    }
  }

  pdThresh = 1.2 * vel * vel / (2 * maxAcc);
  kv = (-2 * vel + 2 * sqrt(vel * vel + 4 * maxAcc * pdThresh)) / pdThresh;
  kp = kv * kv / 4;
  if (KImultiplier > 0) {
    ki = kp * KImultiplier;
  } else
    ki = -1;

  if (verboseLevel >= SO_INFO) {
    logPrintf("pdThresh: %.3f  kv: %.3f  kp: %.3f", pdThresh, kv, kp);
    if (ki > 0) {
      logPrintf("  ki: %.3f\n", ki);
    } else {
      logPrintf("\n");
    }
  }

  qpdThresh = 1.2 * omega * omega / (2 * maxOmegaDot);
  qkv = (-2 * omega + 2 * sqrt(omega * omega + 4 * maxOmegaDot * qpdThresh)) /
        qpdThresh;
  qkp = qkv * qkv / 4;
  qki = qkp * 0.1;

  if (verboseLevel >= SO_INFO) {
    logPrintf("qpdThresh: %.3f  qkv: %.3f  qkp: %.3f\n", qpdThresh, qkv, qkp);
  }
  if (!retval && verboseLevel >= SO_ERRORS) {
    logPrintf("path::readParams() failed (see above).\n");
  }

  return retval;
}

int path::setVariables(const std::vector<taskParamRecord *> *taskParams) {
  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varName = taskParam->varName;

    if (!strcmp(varName, "vel")) {
      vel = p->val;
    } else if (!strcmp(varName, "omega")) {
      omega = p->val;
    } else if (!strcmp(varName, "maxOmegaDot")) {
      maxOmegaDot = p->val;
    } else if (!strcmp(varName, "maxAcc")) {
      maxAcc = p->val;
    } else {
      if (verboseLevel >= SO_ERRORS) {
        logError("path::setVariables");
        logPrintf("  Bad varName %s\n", varName);
      }
      return 0;
    }
  }

  return 1;
}

int path::init(std::vector<configuration *> *Cfgs) {
  computeProjectionMatrix();
  return genericPath::init(Cfgs);
}

void path::reset(void) {
  genericPath::reset();

  currentPt = targetPt = -1;
  ep = 0;
}

void path::computeProjectionMatrix(void) {
  int i, j;
  matrix temp(3, 3);

  if (!P) P = new matrix(6, 6);
  P->makeIdentity();

  if (numTranslationsIgnored > 0) {
    if (!Pt) Pt = new matrix(3, 3);
    Pt->makeIdentity();

    // make projection matrices for each direction to be ignored,
    // and accumulate the projections in temp
    for (i = 0; i < numTranslationsIgnored; i++) {
      vector v = normalize(ignoreTranslation[i]);

      temp.makeIdentity();
      temp -= outerProduct(v, v);
      *Pt = temp * (*Pt);
    }

    // copy the matrix into the top left block of P
    P->setBlock(*Pt, 0, 0);

    // cout << "Pt: \n" << *Pt << endl;
  }

  if (numRotationsIgnored > 0) {
    if (!Pr) Pr = new matrix(3, 3);
    Pr->makeIdentity();

    // make projection matrices for each direction to be ignored,
    // and accumulate the projections in temp
    for (i = 0; i < numRotationsIgnored; i++) {
      vector v = normalize(ignoreRotation[i]);

      temp.makeIdentity();
      temp -= outerProduct(v, v);
      *Pr = temp * (*Pr);
    }

    P->setBlock(*Pr, 3, 3);
  }

  // cout << "P: \n" << *P << endl;
}

triple path::makeProjection(const triple &disp) {
  //
  // this function will remove components from disp that should be
  // ignored
  if (Pt) return (*Pt) * disp;
  return disp;
}

triple path::makeRotationProjection(const triple &disp) {
  //
  // this function will remove components from disp that should be
  // ignored
  if (Pr) return (*Pr) * disp;
  return disp;
}

#if 0
int path::getClosestPoint(triple &pos) {
  double dist, nextDist;
  triple disp;

  
  if (currentPt == -1) {
    int closest = 0;

    if (stopAtPoint[0]) return 0;
    disp = makeProjection(pos-waypt[0]);
    dist = abs(disp);

    for (currentPt = 1; currentPt < np; currentPt++) {
      if (stopAtPoint[currentPt]) {
	closest = currentPt;
	return closest;
      }
      disp = makeProjection(pos-waypt[currentPt]);
      nextDist = abs(disp);
      if (nextDist < dist) {
	dist = nextDist;
	closest = currentPt;
      }
    }
    
    currentPt = closest;
    return closest;
  }

  // compute current distance
  dist = abs(makeProjection(pos-waypt[currentPt]));

  // step through points from current point, looking for increase in distance;
  // when found, it means that the previous point was the closest one.

  for (; currentPt < np-1; currentPt++) {
    nextDist = abs(makeProjection(pos-waypt[currentPt+1]));
    if (nextDist > dist) break;
    dist = nextDist;
  }

  return currentPt;
}
#endif

int path::getTargetPoint(const triple &pos, const quaternion &q,
                         triple &targetPos, quaternion &targetQ) {
  double v = abs(lastVel);
  triple rot(0, 0, 0);
  int idx;

  if (!reachedStart) {
    getPoint(0, targetPos, targetQ);
    currentPt = 0;
    targetPt = 0;
    // see if pos is close enough to the first point to be considered as
    // reaching it.
    targetDist = abs(makeProjection(pos - targetPos));
    rot = computeOmega(q, targetQ, 1);

    if (targetDist >= tol[0] ||
        abs(makeRotationProjection(rot)) > angleTol[0]) {
      targetPt = 0;
      return targetPt;
    }
    reachedStart = 1;
  }
  currentPt = targetPt;
  for (; targetPt < np - 1; targetPt++) {
    if (useSameTol)
      idx = 0;
    else
      idx = targetPt;

    getPoint(targetPt, targetPos, targetQ);
    rot = computeOmega(q, targetQ, 1);
    if (abs(makeProjection(targetPos - pos)) > tol[idx] ||
        abs(makeRotationProjection(rot)) > angleTol[idx] ||
        (stopAtPoint[targetPt] && v > vTol[idx]))
      break;
  }
  if (verboseLevel >= SO_INFO && currentPt != targetPt) {
    logPrintf("%s: targetPt = %d  tol = %.3f\n", label, targetPt, tol[0]);
  }

  if (targetPt == np - 1) {
    if (useSameTol)
      idx = 0;
    else
      idx = targetPt;

    getPoint(targetPt, targetPos, targetQ);
    rot = computeOmega(q, targetQ, 1);
    if (abs(makeProjection(targetPos - pos)) <= tol[idx] &&
        abs(makeRotationProjection(rot)) <= angleTol[idx] &&
        (!stopAtPoint[targetPt] || v <= vTol[idx])) {
      reachedEnd = 1;
      currentPt = targetPt;
    }
  }
  return targetPt;
}

//////////////////////////////////////////////////////////////////////
//
//  vector path::computeVel(double dt)
//
//////////////////////////////////////////////////////////////////////
vector path::computeVel(double dt, quaternion *outputFrame) {
  triple qdisp(0, 0, 0), disp;
  quaternion q;
  triple pos;
  int i;
  int checkAcceleration;
  triple velDiff;
  double acc, absVelDiff;
  triple targetPos;
  quaternion targetQ;

  vector dx(6);

  pos = endPt->xworld;
  q = endPt->qworld;

  // getClosestPoint(pos);
  getTargetPoint(pos, q, targetPos, targetQ);

  lastTarget = targetPt;

  modifyEndpointPoseAndPath(pos, q, targetPos, targetQ);

  /////////////////////////////////////
  //  compute linear velocity command
  /////////////////////////////////////
  disp = targetPos - pos;
  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(disp);
  }

  if (vel > 0) {
    if (targetPt < np - 1 && !stopAtPoint[targetPt]) {
      // still have more targets to go to, so use max velocity.
      disp = vel * normalize(disp);
      checkAcceleration = 1;

    } else {
      // go at full speed until near waypoint
      double dist = abs(makeProjection(disp));

      if (dist > pdThresh + vel * dt) {
        disp = vel * normalize(disp);
        checkAcceleration = 1;
        if (ki > 0) {
          // far away from point, so reset position integral
          ep = 0;
        }
      } else {
        double absv = abs(lastVel);
        triple accV = -kv * lastVel;
        if (dist <= pdThresh || absv <= vel * 0.75) {
          accV += kp * disp;
        }
        if (ki > 0 && absv < vel * 0.1 && dist <= pdThresh * 0.1) {
          ep += disp * dt;
          accV += ki * ep;
        }
        acc = abs(accV);
        if (acc > maxAcc) {
          accV = accV * maxAcc / acc;
        }
        disp = lastVel + accV * dt;
        checkAcceleration = 0;
      }
    }
  }

  if (checkAcceleration) {
    velDiff = disp - lastVel;
    absVelDiff = abs(velDiff);
    acc = absVelDiff / dt;

    if (acc > maxAcc) {
      disp = lastVel + (maxAcc * dt / absVelDiff) * velDiff;
    }
  }

  //////////////////////////////////////
  //  compute angular velocity command
  //////////////////////////////////////
  qdisp = computeOmega(q, targetQ, dt);

  double angle = abs(qdisp);

  // logPrintf("lastOmega %g %g\n", simTime, abs(lastOmega));

  if (angle * dt > qpdThresh + omega * dt) {
    // logPrintf("angle1 %g %g\n", simTime, angle*dt);
    qdisp = omega * qdisp / angle;
    checkAcceleration = 1;
  } else {
    angle *= dt;
    // logPrintf("lastOmegaV: %g (%.3f %.3f %.3f)\n", simTime,
    // lastOmega(0), lastOmega(1), lastOmega(2));
    triple accV = -qkv * lastOmega;
    if (angle <= qpdThresh || abs(lastOmega) <= omega * 0.75) {
      // logPrintf("angle2 %g %g\n", simTime, angle);
      accV += (dt * qkp) * qdisp;
    }
    acc = abs(accV);
    if (acc > maxOmegaDot) {
      accV = accV * maxOmegaDot / acc;
    }
    qdisp = lastOmega + accV * dt;
    checkAcceleration = 0;
  }

  if (checkAcceleration) {
    // limit omegaDot
    velDiff = qdisp - lastOmega;
    absVelDiff = abs(velDiff);
    acc = absVelDiff / dt;

    if (acc > maxOmegaDot) {
      qdisp = lastOmega + (maxOmegaDot * dt / absVelDiff) * velDiff;
    }
  }

  modifyVelocityCommand(disp, qdisp);

  if (outputFrame) {
    // need to convert from world coords to orientation specified by q - so
    // multiply disp, qdisp by q^-1

    quaternion &q = *outputFrame;
    quaternion qinv = ~q;
    disp = qinv * disp * q;
    qdisp = qinv * qdisp * q;
  }

  for (i = 0; i < 3; i++) {
    dx(i) = disp(i);
    dx(i + 3) = qdisp(i);
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("%s->computeVel(): ", label);
    PRINT_VECTOR(dx);
  }

  return dx;
}

double path::completion(void) {
  if (!reachedStart) return 0;
  if (targetPt < np - 1)
    return targetPt / (double)(np - 1);
  else if (!reachedEnd) {
    if (np == 1) return 0;
    return (np - 2) / (double)(np - 1);
  } else
    return 1.0;
}

triple path::computeOrientationError(quaternion &q) {
  quaternion qpath;
  triple tdummy;

  getPoint(targetPt, tdummy, qpath);
  triple rot = computeOmega(q, qpath, 1);
  if (Pr) rot = (*Pr) * rot;
  return rot;
}

triple path::computeCrossTrackError(triple &pos) {
  triple pt1, pt2;
  triple targetPos;
  quaternion targetQ;

  if (targetPt == 0 || lastTarget == -1) {
    return 0;
    /*
    getPoint(0, targetPos, targetQ);
    if (np == 1) {
      return (pos - targetPos);
    }
    getPoint(0, pt1, targetQ);
    getPoint(1, pt2, targetQ);
    */
  } else if (currentPt == np - 1) {
    getPoint(np - 2, pt1, targetQ);
    getPoint(np - 1, pt2, targetQ);
  } else {
    if (lastTarget > 0) {
      getPoint(lastTarget - 1, pt1, targetQ);
    } else {
      getPoint(0, pt1, targetQ);
    }
    getPoint(lastTarget, pt2, targetQ);
  }

  if (abs(pt1 - pt2) < 1e-10) {
    return (pos - pt1);
  }

  triple pathV, v, projection;

  v = pos - pt1;
  pathV = pt2 - pt1;
  pathV = normalize(pathV);
  projection = (v * pathV) * pathV;

  return v - projection;
}

relativePath::relativePath(void) {
  relativePayloadLabel = NULL;
  computeLinkPath = 0;
}

relativePath::~relativePath(void) {
  if (relativePayloadLabel) delete[] relativePayloadLabel;
}

int relativePath::readParams(paramParser *p) {
  int retval = path::readParams(p);

  relativePayloadLabel = NULL;

  p->QGET_STRING(relativePayloadLabel);
  if (relativePayloadLabel) {
    relativePayloadLabel = copyString(relativePayloadLabel);
  } else if (verboseLevel >= SO_WARNINGS) {
    logWarning("relativePath::readParams");
    logPrintf(
        "  no payload label specified; assuming d2kSimulator will set l\n");
    relPayload = NULL;
  }
  p->QGET_INT(computeLinkPath);

  if (!retval && verboseLevel >= SO_ERRORS) {
    logPrintf("relativePath::readParams() failed.\n");
  }
  return retval;
}

void relativePath::getPoint(int i, triple &pos, quaternion &q) {
  if (relPayload) l = relPayload->l;

  pos = l->T(waypt[i]);
  q = l->Q * orientation[i];
}

void relativePath::modifyEndpointPoseAndPath(triple &pos, quaternion &q,
                                             triple &tpos, quaternion &tq) {
  if (computeLinkPath) {
    //
    // need to compute new endpoint and target positions so that l's
    // com follows a straight-line path.
    //
    // goal location becomes world-space location of link com
    tpos = l->x;
    tq = l->Q;

    //
    // now modify pos, q by multiplying by Tinv(waypt, orientation)
    // note that waypt and orientation are definided w.r.t. l's
    //
    tmatrix tool, goal;
    composeTmatrix(tool, q, pos);
    composeTmatrix(goal, orientation[targetPt], waypt[targetPt] - l->com);
    tool = tool * tmatrix::inverse(goal);

    // we need to remember the moment arm--that is, the world-space
    // vector from the new "virtual" TCP to the real one

    momentArm = pos;                 // save real pos
    decomposeTmatrix(q, pos, tool);  // compute new (virtual) pos, q
    momentArm -= pos;                // subtract virtual pos

    // evil fudge here - lastVel was computed for real TCP (since it
    // is computed from the robot's jacobian), but we need it for the
    // virtual TCP.  just add the extra component due to the moment arm.
    lastVel -= lastOmega ^ momentArm;
  }
}

void relativePath::modifyVelocityCommand(triple &v, triple &omega) {
  if (computeLinkPath) {
    // no change to omega, but we need to account for the moment arm w/ v
    v += omega ^ momentArm;
  }
}

int relativePath::simInit(d2kSimulator *ev) {
  int retval = path::simInit(ev);

  if (relativePayloadLabel) {
    relPayload = (payload *)sim->getComponentByLabel(relativePayloadLabel);

    if (!relPayload) {
      if (verboseLevel >= SO_ERRORS) {
        logError("relativePath::simInit");
        logPrintf("  Couldn't find relative payload %s\n",
                  relativePayloadLabel);
      }
      return 0;
    }
    l = relPayload->l;
  } else {
    relPayload = NULL;
    l = NULL;
  }
  btoolForce = toolForce;
  btoolTorque = toolTorque;
  return retval;
}

int relativePath::update(int &violated) {
  violated = 0;

  if (active && useAppliedForce) {
    toolForce = l->Q * btoolForce * (~l->Q);
    toolTorque = l->Q * btoolTorque * (~l->Q);
    if (endPt && endPt->userData == this) endPt->tipForce = toolForce;
    if (endPt && endPt->userData == this) endPt->tipTorque = toolTorque;
  }
  return 1;
}

int setToolPath(configuration *cfg, endPointRec *pt, genericPath *p) {
  pt->userData = p;
  if (!p) return 1;

  p->cfg = cfg;
  p->endPt = pt;

  if (p->useAppliedForce) {
    pt->useAppliedForce = 1;
    pt->tipForce = p->toolForce;
    pt->tipTorque = p->toolTorque;
  }

  if (p->usePayload) {
    if (p->pl == NULL) {
      logError("configuration::setToolPath");
      logPrintf("  payload required for genericPath %s\n", p->label);
      return 0;
    }
    if (p->alignPayload) {
      triple t;
      quaternion q;
      if (p->pl->addToDS) {
        // align payload to tool
        t = pt->xworld;
        q = pt->qworld;
        PRINT_TRIPLE(t);
        PRINT_QUATERNION(q);
      } else {
        // align payload to starting point of path
        p->getStartPoint(t, q);
      }
      PRINT_TRIPLE(t);
      PRINT_QUATERNION(q);
      if (!p->pl->alignConnectorToPose(t, q, p->payloadConnectorID)) {
        logError("configuration::setToolPath");
        logPrintf("  payload::alignConnectorToPose() failed in ");
        logPrintf("  configuration::setToolPath(%p, %s)\n", p, p->label);
        logPrintf("    payload = %s (%p)\n", p->pl->label, p->pl);
        return 0;
      }
    } else {
      p->pl->computeToolCoords(pt->xworld, pt->qworld);
    }
  }
  cfg->setPayload(pt, p->usePayload ? p->pl : NULL);

  return 1;
}

int setToolPath(configuration *cfg, int toolIndex, genericPath *p) {
  if (toolIndex < 0 || toolIndex >= cfg->numEndPoints()) {
    logError("configuration::setToolPath");
    logPrintf("  Bad toolIndex %d\n", toolIndex);
    return 0;
  }
  return setToolPath(cfg, cfg->getEndPoint(toolIndex), p);
}
