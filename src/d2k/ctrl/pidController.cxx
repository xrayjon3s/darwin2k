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
//   $Id: pidController.cxx,v 1.12 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: pidController.cxx,v $
//   Revision 1.12  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.11  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <pidController.h>

DEFINE_CLASS_ID(pidController);

int pidController::init(std::vector<configuration *> *Cfgs) {
  int i;

  if (!controller::init(Cfgs)) {
    return 0;
  }

  size = cfg->vel.size();
  akp.resize(size);
  akd.resize(size);
  aki.resize(size);

  kp.resize(size);
  kd.resize(size);
  ki.resize(size);

  pos.resize(size);
  vel.resize(size);
  e.resize(size);
  edot.resize(size);
  esum.resize(size);

  e = 0;
  edot = 0;
  esum = 0;

  pos = 0;
  vel = 0;

  setAccelerationGains(1.0);
  setTorqueGains(20.0);
  lastError = -1;
  lastTime = -1;
  alwaysUpdate = 1;

  for (i = 0; i < cfg->numJoints(); i++) {
    cfg->getJoint(i)->checkSignChanges = 1;
  }

  return 1;
}

void pidController::integrateError(double currentTime) {
  // The solver may go back in time if it tries a smaller time step.
  if (lastTime >= 0 && currentTime > lastTime) {
    esum += e * (currentTime - lastTime);
  }
  if (currentTime > lastTime) lastTime = currentTime;
}

// NOTE: this is currently broken since readParams() is called before
// init().  setTorqueGains counts on init() having been called already.
// fix: add params for kd, kp, ki or use temp vectors
int pidController::readParams(paramParser *p) {
  double tempKp = 0, tempKd = -1, tempKi = -1;

  if (p->getDouble("kp", tempKp, 1)) {
    p->getDouble("kd", tempKd, 1);
    p->getDouble("ki", tempKi, 1);
    // setTorqueGains(tempKp, tempKd, tempKi);
  }

  return controller::readParams(p);
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::computeTorqueCommand(double currentTime);
//
//////////////////////////////////////////////////////////////////////
int pidController::computeTorqueCommand(double currentTime, int &computedAcc) {
  int i = 0;

  computedAcc = 0;
  cfg->updateStateFromMech();

  e = pos - cfg->pos;
  edot = vel - cfg->vel;
  integrateError(currentTime);

  for (i = 0; i < size; i++) {
    if (cfg->getJointByDOF(i)) {
      Tcmd(i) = ki(i) * esum(i) + kp(i) * e(i) + kd(i) * edot(i);
    } else {
      // this is a base DOF; ignore it
      Tcmd(i) = 0;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::computeAccelerationCommand(double currentTime)
//
//////////////////////////////////////////////////////////////////////
int pidController::computeAccelerationCommand(double currentTime) {
  int i = 0;

  cfg->updateStateFromMech();

  e = pos - cfg->pos;
  edot = vel - cfg->vel;
  integrateError(currentTime);

  if (cfg->baseIsMobile()) {
    for (; i < cfg->getBase()->numDOF(); i++) {
      accCmd(i) = 0;
    }
  }

  for (; i < size; i++) {
    accCmd(i) = aki(i) * esum(i) + akp(i) * e(i) + akd(i) * edot(i);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::madeProgress(double currentTime)
//
//////////////////////////////////////////////////////////////////////
int pidController::madeProgress(double currentTime) {
  double error = abs(e);
  if (lastError < 0) lastError = error;
  int _madeProgress = error <= lastError ? 1 : 0;
  lastError = error;
  return _madeProgress;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setAccelerationGains(double kp, double kd, double ki)
//
//////////////////////////////////////////////////////////////////////
int pidController::setAccelerationGains(double Kp, double Kd, double Ki) {
  for (int i = 0; i < size; i++) {
    akp(i) = Kp;
    aki(i) = Ki;
    akd(i) = Kd;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setTorqueGains(double Kp, double Kd, double Ki)
//
//////////////////////////////////////////////////////////////////////
int pidController::setTorqueGains(double Kp, double Kd, double Ki) {
  if (Ki < 0) Ki = Kp / 100;
  if (Kd < 0) Kd = 2 * sqrt(Kp);
  for (int i = 0; i < size; i++) {
    kp(i) = Kp;
    ki(i) = Ki;
    kd(i) = Kd;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setAccelerationGains(double kp)
//
//////////////////////////////////////////////////////////////////////
int pidController::setAccelerationGains(double Kp) {
  double Kd = 2 * sqrt(Kp);
  return setAccelerationGains(Kp, Kd, Kp / 100);
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setTorqueGains(double Kp)
//
//////////////////////////////////////////////////////////////////////
int pidController::setTorqueGains(double Kp) {
  double Kd = 2 * sqrt(Kp);
  return setTorqueGains(Kp, Kd, Kp / 100);
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setAccelerationGains(double kp)
//
//////////////////////////////////////////////////////////////////////
int pidController::setAccelerationGains(int i, double Kp) {
  if (i < 0 || i >= size) {
    if (verboseLevel >= SO_ERRORS) {
      logError("pidController::setAccelerationGains");
      logPrintf("  bad joint %d\n", i);
    }
    return 0;
  }
  double Kd = 2 * sqrt(Kp);
  akp(i) = Kp;
  akd(i) = Kd;
  aki(i) = Kp / 100;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int pidController::setTorqueGains(double Kp)
//
//////////////////////////////////////////////////////////////////////
int pidController::setTorqueGains(int i, double Kp) {
  if (i < 0 || i >= size) {
    if (verboseLevel >= SO_ERRORS) {
      logError("pidController::setTorqueGains");
      logPrintf("  bad joint %d\n", i);
    }
    return 0;
  }
  double Kd = 2 * sqrt(Kp);
  kp(i) = Kp;
  kd(i) = Kd;
  ki(i) = Kp / 100;
  return 1;
}
