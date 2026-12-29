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
//   $Id: roverController.cxx,v 1.23 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: roverController.cxx,v $
//   Revision 1.23  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.22  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <locomotion.h>
#include <roverController.h>
#include <dynoCollision.h>

DEFINE_CLASS_ID(roverController);

static const char *controllerModeNames[] = {"STOP", "DRIVE", "TURN", "ROTATE",
                                            "SEEK_GOAL"};

//////////////////////////////////////////////////////////////////////
//
// int roverController::init(std::vector<configuration *> *Cfgs)
//
//////////////////////////////////////////////////////////////////////
int roverController::init(std::vector<configuration *> *Cfgs) {
  int i;

  if (!jointController::init(Cfgs)) {
    logError("roverController::init");
    logPrintf("  jointController::init failed\n");
    return 0;
  }

  mass = cfg->computeMass();
  wheels.clear();

  // first, find all wheel modules and add to list of wheels
  for (i = 0; i < cfg->numEndPoints(); i++) {
    toolModule *tm = cfg->getEndPoint(i)->tool;
    if (IS_OF_TYPE(tm, wheelModule, 1)) {
      wheels.push_back(tm);
    }
  }

  lastCmd.resize(isize(wheels));
  lastVel.resize(isize(wheels));
  error.resize(isize(wheels));
  wheelCmdVel.resize(isize(wheels));

  _maxDt = 0.1;

  reset();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController::reset(void)
//
//////////////////////////////////////////////////////////////////////
int roverController::reset(void) {
  int i;
  int retval = 1;

  retval &= jointController::reset();
  retval &= computeVelocityCommand();

  for (i = 0; i < isize(wheels); i++) {
    joint *jt = getWheel(i)->getJoint();
    if (!jt) continue;
    double r = getWheel(i)->radius;
    jt->checkSignChanges = 1;

    singleJointController *sjc = ctrl(jt);

    double mass = cfg->computeMass();

    if (useMassProportionalGains) {
      sjc->kat = ka * r * mass;
      sjc->kp = 0.5 * kv * kv * r * r * mass;
      sjc->kv = kv * r * mass;
      sjc->kvi = kvi * r * mass;
      sjc->kvt = kvt * r * mass;
      sjc->maxAcc = accMax / r;
    } else {
      sjc->kat = ka * r * mass;
      sjc->kp = 0.5 * kv * kv * r * r * mass;
      sjc->kv = kv * r * mass;
      sjc->kvi = kvi * r * mass;
      sjc->kvt = kvt * r * mass;
      sjc->maxAcc = accMax / r;
    }
  }

  for (i = 0; i < isize(wheels); i++) {
    wheelModule *wm = getWheel(i);
    joint *jt = wm->getJoint();
    if (!jt) continue;
    if (commandMode == STOP) {
      retval &= ctrl(jt)->holdPosition();
    } else {
      retval &=
          ctrl(jt)->accelerateToVelocity(wheelCmdVel(i), accMax / wm->radius);
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController::readParams(paramParser *p)
//
//////////////////////////////////////////////////////////////////////
int roverController::readParams(paramParser *p) {
  int retval = 1;
  // set some defaults
  ka = 1.0;
  kv = 0.05;
  tc = 0.2;
  mass = -1;
  useMassProportionalGains = 0;

  retval &= p->GET_DOUBLE(accMax);
  retval &= p->GET_DOUBLE(ka);
  retval &= p->GET_DOUBLE(kv);

  kvi = kv * 0.1;
  p->QGET_DOUBLE(kvi);

  retval &= p->GET_DOUBLE(kvt);

  commandMode = STOP;
  speed = radius = 0;
  kHeading = 20.0;

  if (p->QGET_ENUM(commandMode)) {
    if (commandMode < STOP || commandMode > SEEK_GOAL) {
      logError("roverController::readParams");
      logPrintf("  bad commandMode %d\n", commandMode);
      return 0;
    }
  }
  p->QGET_DOUBLE(speed);
  p->QGET_DOUBLE(radius);
  p->QGET_DOUBLE(kHeading);
  double goalX = 0, goalY = 5.0;
  p->QGET_DOUBLE(goalX);
  p->QGET_DOUBLE(goalY);
  goal = triple(goalX, goalY, 0);
  p->QGET_INT(useMassProportionalGains);

  return (retval & controller::readParams(p));
}

//////////////////////////////////////////////////////////////////////
//
// int roverController::setVariables(const std::vector<param *> *taskParams)
//
//////////////////////////////////////////////////////////////////////
int roverController::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = controller::setVariables(taskParams);

  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "ka")) {
      ka = p->val;
    } else if (!strcmp(varname, "kv")) {
      kv = p->val;
    } else if (!strcmp(varname, "kvi")) {
      kvi = p->val;
    } else if (!strcmp(varname, "kvt")) {
      kvt = p->val;
    } else if (!strcmp(varname, "tc")) {
      tc = p->val;
    } else if (!strcmp(varname, "accMax")) {
      accMax = p->val;
    } else if (!strcmp(varname, "kHeading")) {
      kHeading = p->val;
      logPrintf("kHeading = %.3f\n", kHeading);
    } else if (!strcmp(varname, "speed")) {
      speed = p->val;
    } else if (!strcmp(varname, "useMassProportionalGains")) {
      useMassProportionalGains = p->ival ? 1 : 0;
    }
  }

  reset();

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
//  int roverController::computeTorqueCommand(double currentTime)
//
//////////////////////////////////////////////////////////////////////
int roverController::computeTorqueCommand(double currentTime,
                                          int &computedAcc) {
  int i, retval;
  computeVelocityCommand();

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\n---roverController::computeTorqueCommand---\n");
    PRINT_VECTOR(wheelCmdVel);
  }

  for (i = 0; i < isize(wheels); i++) {
    wheelModule *wm = getWheel(i);
    joint *jt = wm->getJoint();
    if (!jt) continue;
    if (commandMode == STOP) {
      ctrl(jt)->holdPosition();
    } else {
      ctrl(jt)->v = wheelCmdVel(i);
    }
  }

  retval = jointController::computeTorqueCommand(currentTime, computedAcc);

  for (i = 0; i < isize(wheels); i++) {
    wheelModule *wm = getWheel(i);
    joint *jt = wm->getJoint();
    if (!jt) continue;

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  wheel %d: v = %f t = %f\n", i, wheelCmdVel(i),
                Tcmd(ctrl(jt)->idx));
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
//  int roverController::computeAccelerationCommand(double currentTime
//                                                double &dt)
//
//////////////////////////////////////////////////////////////////////
int roverController::computeAccelerationCommand(double currentTime) {
  computeVelocityCommand();

  for (int i = 0; i < isize(wheels); i++) {
    double v = wheelCmdVel(i);
    wheelModule *wm = getWheel(i);
    joint *jt = wm->getJoint();
    if (!jt) continue;
    double a = (v - jt->vel(0)) / tc;
    if (a > accMax)
      a = accMax;
    else if (a < -accMax)
      a = -accMax;
    accCmd(jt->offset - jt->mech->offset) = a / wm->radius;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController::computeVelocityCommand(void)
//
//////////////////////////////////////////////////////////////////////
int roverController::computeVelocityCommand(void) {
  double phiDot;

  switch (commandMode) {
    case STOP:
      speed = 0;
      phiDot = 0;
      break;
    case DRIVE:
    case SEEK_GOAL:
      phiDot = 0;
      break;
    case TURN:
      phiDot = speed / radius;
      break;
    case ROTATE:
      phiDot = speed;
      radius = 0;
      break;
  }

  // create some handy vectors
  triple o = cfg->mech->root->T(triple(0));
  triple xb(cfg->mech->root->r(0, 0), cfg->mech->root->r(1, 0),
            cfg->mech->root->r(2, 0));
  triple yb(cfg->mech->root->r(0, 1), cfg->mech->root->r(1, 1),
            cfg->mech->root->r(2, 1));
  triple zb(cfg->mech->root->r(0, 2), cfg->mech->root->r(1, 2),
            cfg->mech->root->r(2, 2));
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("---roverController::computeVelocityCommand()---\n");
    logPrintf("roverController: mode = %s\n", controllerModeNames[commandMode]);
    logPrintf("  speed: %.3f  radius: %.3f  phiDot: %.3f\n", speed, radius,
              phiDot);
    PRINT_TRIPLE(o);
    PRINT_TRIPLE(xb);
    PRINT_TRIPLE(yb);
    PRINT_TRIPLE(zb);
  }

  if (commandMode == TURN || commandMode == ROTATE) {
    triple o(mech->root->T(0));
    triple c = o - radius * xb;

    if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(c);

    for (int i = 0; i < isize(wheels); i++) {
      wheelModule *wm = getWheel(i);
      if (!wm->getJoint() || !wm->winfo) continue;
      wm->winfo->update();
      triple xwheel = wm->winfo->center;
      triple w(xwheel - c);
      triple vw((w ^ zb) * phiDot);
      triple d = vw - (vw * wm->axis()) * wm->axis();
      double v = abs(d);
      d = d / v;

      if (wm->axis() * d > 0)
        wheelCmdVel(i) = -v / wm->radius;
      else
        wheelCmdVel(i) = v / wm->radius;

      if (verboseLevel >= SO_DEBUG) {
        PRINT_TRIPLE(w);
        PRINT_TRIPLE(vw);
        PRINT_TRIPLE(d);
        logPrintf("v: %.3f\n", v);
      }
    }
  } else {
    double headingError = 0;
    if (commandMode == SEEK_GOAL) {
      triple goalVector = goal - o;
      if (abs(goalVector) < 0.5) {
        commandMode = STOP;
        speed = 0;
        if (verboseLevel >= SO_INFO) {
          logPrintf("roverController: At goal.\n");
        }
      }
      goalVector(2) = 0;
      goalVector.normalize();
      xb(2) = 0;
      xb.normalize();
      headingError = goalVector * xb;
      if (headingError > 0.999)
        headingError = M_PI / 2;
      else if (headingError < -0.999)
        headingError = -M_PI / 2;
      else
        headingError = asin(headingError);
      if (fabs(headingError) < 0.005) headingError = 0;

      if (verboseLevel >= SO_INFO) {
        logPrintf("headingError: %g\n", headingError);
      }
    }
    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(yb);
    }
    for (int i = 0; i < isize(wheels); i++) {
      wheelModule *wm = getWheel(i);
      if (!wm->getJoint() || !wm->winfo) continue;
      wm->winfo->update();
      triple xwheel = wm->winfo->center;
      double dp = (wm->axis() ^ yb) * zb;
      double wheelDist = (xwheel - o) * xb;
      double wheelSpeed;

      if (fabs(wheelDist) > wm->radius / 2 && headingError > 0.005 &&
          wheelDist * headingError < 0) {
        // slow this wheel down
        double ratio = 1 - headingError * kHeading;
        if (ratio < -0.5) ratio = -0.5;
        wheelSpeed = (speed / wm->radius) * ratio * wheelDist / fabs(wheelDist);
        if (wheelSpeed < 0) wheelSpeed = 0;
      } else {
        wheelSpeed = speed / wm->radius;
      }

      if (verboseLevel >= SO_DEBUG) {
        PRINT_TRIPLE(xwheel);
        logPrintf("wheelDist: %g\n", wheelDist);
        logPrintf("wheelSpeed: %g\n", wheelSpeed);
      }

      if (dp > 0) {
        wheelCmdVel(i) = -wheelSpeed;
        if (verboseLevel >= SO_DEBUG)
          logPrintf("-speed/radius: %.3f\n", wheelCmdVel(i));
      } else {
        wheelCmdVel(i) = wheelSpeed;
        if (verboseLevel >= SO_DEBUG)
          logPrintf("+speed/radius: %.3f\n", wheelCmdVel(i));
      }
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int roverController::madeProgress(double currentTime)
//
//////////////////////////////////////////////////////////////////////
int roverController::madeProgress(double currentTime) { return 1; }
