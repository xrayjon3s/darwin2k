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
//   $Id: jointController.cxx,v 1.26 2003/07/12 01:14:06 xrayjones Exp $
//
// Change history:
//   $Log: jointController.cxx,v $
//   Revision 1.26  2003/07/12 01:14:06  xrayjones
//   Misc fixes
//
//   Revision 1.25  2002/03/15 01:27:59  xrayjones
//   Updated rover stuff
//
//   Revision 1.24  2002/03/14 23:08:51  xrayjones
//   Working on controller
//
//   Revision 1.23  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.22  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.21  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <jointController.h>

DEFINE_CLASS_ID(singleJointController);
DEFINE_CLASS_ID(jointController);

#define sq(x) ((x) * (x))

//////////////////////////////////////////////////////////////////////
//
// singleJointController methods
//
//////////////////////////////////////////////////////////////////////

singleJointController::singleJointController(void) {
  jt = NULL;
  master = NULL;
  mode = DISABLED;
  jdim = 0;

  kp = kv = ki = 0;
  kat = kvt = 0;
  maxAcc = 1e-5;
  acc = 0;
  completed = 0;
  status = CTRL_DONE;
  errorI = 0;
  lastTime = 0;
  lastPos = 0;
  vfilt = 0;
  v = 0;
  startT = -1;
}

int singleJointController::init(joint *Jt) {
  if (!Jt) {
    if (verboseLevel >= SO_ERRORS) {
      logError("singleJointController::init");
      logPrintf("  joint is null!\n");
    }
    return 0;
  }
  jt = Jt;
  jt->checkSignChanges = 1;
  idx = jt->offset - jt->mech->offset + jdim;
  startP = jt->pos(jdim);
  startV = jt->vel(jdim);
  vfilt = startV;

  return 1;
}

int singleJointController::reset(void) {
  errorI = 0;
  startP = jt->pos(jdim);
  startV = jt->vel(jdim);
  startT = -1;
  vfilt = startV;
  lastPos = startP;

  return 1;
}

int singleJointController::setMode(motionMode newMode,
                                   singleJointController *newMaster) {
  if (!jt) {
    if (verboseLevel >= SO_ERRORS) {
      logError("singleJointController::setMode");
      logPrintf("  joint has not been set!\n");
    }
    return 0;
  }
  mode = newMode;
  startT = -1;
  status = CTRL_ACTIVE;
  errorI = 0;
  startP = jt->pos(jdim);
  startV = jt->vel(jdim);

  if (mode == COORDINATED) {
    status = CTRL_ERROR;
    if (verboseLevel >= SO_ERRORS) {
      logError("singleJointController::setMode");
      logPrintf("  coordinated motion not yet implemented\n");
    }
    mode = DISABLED;
    return 0;
  }

  if (mode == COORDINATED || mode == VELOCITY_SYNC) {
    master = newMaster;
    if (!newMaster) {
      if (verboseLevel >= SO_ERRORS) {
        logError("singleJointController::setMode");
        logPrintf("  mode is %s, but no master controller supplied\n");
      }
      return 0;
    }
    mode = DISABLED;
  }

  return 1;
}

double singleJointController::computeAccelerationCommand(double t, double dt) {
  return computeTorqueCommand(t, dt);
}

double singleJointController::computeTorqueCommand(double t, double dt) {
  double torque = 0;
  double relT;
  double goalV;

  if (startT < 0) startT = t;

  relT = t - startT;

  if (t > lastTime) {
    vfilt *= 0.75;
    vfilt += 0.25 * (jt->pos(jdim) - lastPos) / (t - lastTime);
    if (vfilt > 100)
      vfilt = 100;
    else if (vfilt < -100)
      vfilt = -100;
  } else
    vfilt = jt->vel(jdim);

  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("vfilt = %.3f\n", vfilt);
    logPrintf("  t = %.3f  lastTime = %.3f\n", t, lastTime);
    logPrintf("  pos = %.3f  lastPos = %.3f\n", jt->pos(jdim), lastPos);
  }

  if (!jt) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("singleJointController::computeTorqueCommand");
      logPrintf("  joint has not been set!\n");
    }
    return 0;
  }

  switch (mode) {
    case DISABLED:
      torque = 0;
      break;

    case POSITION:
      if (t > lastTime) errorI = (p - jt->pos(jdim)) * dt;
      torque = (p - jt->pos(jdim)) * kp - vfilt * kv + errorI * ki;
      if (fabs(p - jt->pos(jdim)) < thresh) status = CTRL_DONE;

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("sjc-%d:  p = jt->pos(%d) = %f   dt = %f\n", idx, jdim,
                  jt->pos(jdim), dt);
        logPrintf("  vfilt = %f  vel = %f  errorI = %f\n", vfilt, jt->vel(jdim),
                  errorI);
      }

      else if (relT > timeout) {
        if (verboseLevel >= SO_INFO) {
          logPrintf("sjc-%d: timed out (relT = %.1f, timeout = %.1f)\n", idx,
                    relT, timeout);
          logPrintf("  startT = %.1f  t = %.1f\n", startT, t);
        }
        status = CTRL_ERROR;
      }

      break;

    case ACCEL:
      // compute target velocity
      goalV = startV + relT * acc;
      if (goalV > v && acc > 0 || goalV < v && acc < 0) goalV = v;
      if (t > lastTime) errorI += (v - vfilt) * dt;
      torque = (goalV - vfilt) * kv + errorI * kvi + goalV * kvt;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("sjc-%d: torque = %.1f  goalV = %.1f  vfilt = %.1f\n", idx,
                  torque, goalV, vfilt);
        logPrintf("  errorI: %.2f  kv: %.1f  kvi: %.1f  kvt: %.1f\n", errorI,
                  kv, kvi, kvt);
      }
      break;

    case VELOCITY:
      if (t > lastTime) errorI += (v - vfilt) * dt;
      torque = (v - vfilt) * kv + errorI * kvi + v * kvt;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("sjc-%d: torque = %.1f  v = %.1f  vfilt = %.1f\n", idx,
                  torque, v, vfilt);
        logPrintf("  errorI: %.2f  kv: %.1f  kvi: %.1f  kvt: %.1f\n", errorI,
                  kv, kvi, kvt);
        if (jt->isLocked(0)) logPrintf("  ***locked\n");
      }
      break;

    case FORCE:
      torque = p;
      break;

    case TRAJECTORY:
      // first, check ending conditions
      if (relT > timeout) {
        // timed out; set status to CTRL_ERROR and hold current position, but
        // don't switch modes
        status = CTRL_ERROR;

        if (t > lastTime) errorI += (p - jt->pos(jdim)) * dt;

        torque = (p - jt->pos(jdim)) * kp - (vfilt)*kv + errorI * ki;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("  sjc-%d: timed out: relT = %.3f  timeout = %.3f\n", idx,
                    relT, timeout);
        }

      } else if (fabs(goalP - jt->pos(jdim)) < thresh) {
        // finished; start PID control to hold position
        status = CTRL_DONE;
        p = goalP;
        torque = (goalP - jt->pos(jdim)) * kp - (vfilt)*kv + errorI * ki;

        // save the old error integral, as it will be cleared by
        // setPositionCommand()

        double temp = errorI;
        setPositionCommand(goalP, timeout);
        errorI = temp;
        status = CTRL_DONE;

        if (verboseLevel >= SO_DEBUG) {
          logPrintf("sjc-%d: done  goalP=%.3f  jt->pos = %.3f thresh = %.3f\n",
                    idx, goalP, jt->pos(jdim), thresh);
        }

      } else if (relT < accEndT) {
        v = relT * acc;
        p = startP + 0.5 * acc * sq(relT);
        if (t > lastTime) errorI += (p - jt->pos(jdim)) * dt;

        torque = kat * acc + kvt * v + kv * (v - vfilt) +
                 kp * (p - jt->pos(jdim)) + ki * errorI;

      } else if (relT < decBeginT) {
        v = accEndT * acc;
        p = startP + 0.5 * acc * sq(accEndT) + (relT - accEndT) * v;
        if (t > lastTime) errorI += (p - jt->pos(jdim)) * dt;

        torque =
            kvt * v + kv * (v - vfilt) + kp * (p - jt->pos(jdim)) + ki * errorI;

      } else {
        if (relT > tt) {
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("giving up; switching to position mode\n");
            logPrintf("error: %.3f deg\n", (p - jt->pos(jdim)) * RAD2DEG);
            logPrintf("errorI: %.3f  vfilt: %.3f\n", errorI, vfilt);
          }
          relT = errorI;
          setPositionCommand(goalP, timeout);
          torque = (p - jt->pos(jdim)) * kp - vfilt * kv + errorI * ki;
          errorI = relT;
        } else {
          relT = tt - relT;
          v = relT * acc;
          p = goalP - 0.5 * acc * sq(relT);

          if (t > lastTime) errorI += (p - jt->pos(jdim)) * dt;

          torque = -kat * acc + kvt * v + kv * (v - vfilt) +
                   kp * (p - jt->pos(jdim)) + ki * errorI;
        }
      }
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("sjc-%d trajectory torque: %.3f  jt = %.3f  goalP = %.3f\n",
                  idx, torque, jt->pos(jdim), goalP);
      }
      if (torque != torque) {
        logPrintf("relT: %.3f  accEndT: %.3f  decBeginT: %.3f\n", relT, accEndT,
                  decBeginT);
        logPrintf("  kat: %.3f  acc: %.3f  kvt: %.3f  v: %.3f  kp: %.3f\n", kat,
                  acc, kvt, v, kp);
        logPrintf("  ki: %.3f  errorI: %.3f  goalP: %.3f  p: %.3f\n", ki,
                  errorI, goalP, p);
      }
      break;

    case VELOCITY_SYNC:
      if (!master) {
        torque = 0;
        status = CTRL_ERROR;
        if (verboseLevel >= SO_WARNINGS) {
          logWarning("singleJointController::computeTorqueCommand");
          logPrintf("  doing velocity syncing, but master is not set\n");
        }
        break;
      }
      v = master->v;
      if (t > lastTime) errorI += (v - vfilt) * dt;
      torque = (v - vfilt) * kv + errorI * kvi;
      break;

    case COORDINATED:
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("singleJointController::computeTorqueCommand");
        logPrintf("  coordinated motion not yet implemented\n");
      }
      torque = 0;
      break;

    default:
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("singleJointController::computeTorqueCommand");
        logPrintf("  unknown mode %d\n", mode);
      }
      torque = 0;
  }

  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("sjc %d: mode = %d torque = %.3f\n", idx, mode, torque);
  }

  lastTime = t;
  lastPos = jt->pos(jdim);

  return torque;
}

int singleJointController::holdPosition(void) {
  if (!setMode(POSITION)) return 0;
  timeout = 1e6;
  p = jt->pos(jdim);
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("sjc-%d: holding position at %.3f\n", idx, p);
  }
  return 1;
}

int singleJointController::accelerateToVelocity(double newVel, double newAcc) {
  if (!setMode(ACCEL)) return 0;
  startV = vfilt;
  v = newVel;
  if (newAcc <= 0) newAcc = maxAcc;
  if (v > vfilt)
    acc = fabs(newAcc);
  else
    acc = -fabs(newAcc);
  return 1;
}

int singleJointController::setPositionCommand(double P, double Timeout) {
  if (!setMode(POSITION)) return 0;
  timeout = Timeout;
  p = P;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("sjc-%d: setting position to %.3f\n", idx, p);
  }
  return 1;
}

int singleJointController::setVelocityCommand(double V) {
  if (!setMode(VELOCITY)) return 0;
  v = V;
  return 1;
}

int singleJointController::setForceCommand(double f) {
  if (!setMode(FORCE)) return 0;
  p = f;
  return 1;
}

int singleJointController::followTrajectory(double goalPosition,
                                            double maxVelocity,
                                            double Timeout) {
  if (!setMode(TRAJECTORY)) return 0;

  goalP = goalPosition;

  if (goalP - jt->pos(jdim) > 0) {
    acc = maxAcc;
  } else {
    acc = -maxAcc;
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("sjc(%d)::followTrajectory(%.3f, %.3f, %.3f)\n", idx,
              goalPosition, maxVelocity, Timeout);
    logPrintf("  goalP: %.3f  jt->pos(jdim): %.3f  acc: %.3f\n", goalP,
              jt->pos(jdim), acc);
  }

  if (fabs(goalP - jt->pos(jdim)) > maxVelocity * maxVelocity / maxAcc) {
    // should hit maximum velocity
    accEndT = maxVelocity / maxAcc;

    // compute distance traveled during acceleration phase
    double accDist = 0.5 * maxAcc * accEndT * accEndT;

    // compute distance traveled during constant-velocity
    // phase, and divide by velocity to compute time for
    // constant-velocity phase
    double ctime = (fabs(goalP - jt->pos(jdim)) - 2 * accDist) / maxVelocity;

    decBeginT = accEndT + ctime;
    tt = decBeginT + accEndT;

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  accDist: %.3f  ctime: %.3f\n", accDist, ctime);
    }

  } else {
    // won't hit maximum velocity
    accEndT = decBeginT = sqrt(fabs(goalP - jt->pos(jdim)) / maxAcc);
    tt = 2 * accEndT;
  }
  timeout = tt + Timeout;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  accEndT: %.3f  decBeginT: %.3f\n", accEndT, decBeginT);
    logPrintf("  tt: %.3f  timeout: %.3f\n", tt, Timeout);
  }

  return 1;
}

int singleJointController::followTimedTrajectory(double goalPosition,
                                                 double time, double Timeout) {
  if (!setMode(TRAJECTORY)) return 0;
  goalP = goalPosition;
  tt = time;
  timeout = Timeout;

  double disc =
      sq(maxAcc) * sq(time) - 4 * maxAcc * fabs(goalP - jt->pos(jdim));

  if (disc > 0) {
    // maxAcc is big enough that we'll have a constant-velocity
    // section in the middle.

    accEndT = (maxAcc * time - sqrt(disc)) / (2 * maxAcc);
    acc = maxAcc;
  } else {
    // maxAcc is too small; can't accelerate fast enough, so pick
    // maxAcc that will give constant accel followed by constant decel

    accEndT = time / 2;
    acc = fabs(goalP - jt->pos(jdim)) / sq(accEndT);
  }
  decBeginT = time - accEndT;
  if (goalP < jt->pos(jdim)) acc = -acc;

  return 1;
}

int singleJointController::coordinatedMove(double goalPosition,
                                           singleJointController *master,
                                           double Timeout) {
  if (!setMode(COORDINATED)) return 0;
  timeout = Timeout;
  if (verboseLevel >= SO_ERRORS) {
    logError("singleJointController::coordinatedMove");
    logPrintf("  coordinated motions not yet supported\n");
  }
  return 0;
}

int singleJointController::writeGains(FILE *fp) {
  fprintf(fp, "%g %g %g\n", kp, kv, ki);
  fprintf(fp, "%g %g\n", kvi, thresh);
  fprintf(fp, "%g %g %g\n", kat, kvt, maxAcc);

  return 1;
}

int singleJointController::readGains(FILE *fp) {
  char str[200];

  if (fscanf(fp, "%lf %lf %lf", &kp, &kv, &ki) != 3) {
    logError("singleJointController::readGains");
    logPrintf("  couldn't read kp, kv, ki\n");
    return 0;
  }

  if (fscanf(fp, "%lf %lf", &kvi, &thresh) != 2) {
    logError("singleJointController::readGains");
    logPrintf("  couldn't read kvi, thresh\n");
    return 0;
  }

  if (fscanf(fp, "%lf %lf %lf", &kat, &kvt, &maxAcc) != 3) {
    logError("singleJointController::readGains");
    logPrintf("  couldn't read kat, kvt, maxAcc\n");
    return 0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// jointController methods
//
//////////////////////////////////////////////////////////////////////
jointController::jointController(void) {
  jointToCtrl = NULL;
  gainFile[0] = 0;
  alwaysUpdate = 1;
  currentTime = 0;
}

int jointController::readParams(paramParser *p) {
  const char *gainFilename;

  if (p->QGET_STRING(gainFilename)) {
    if (strlen(gainFilename) < 200) {
      strncpy(gainFile, gainFilename, 200);
    } else {
      logError("jointController::readParams");
      logPrintf("  gainFile %s is longer than 200 chars\n");
      return 0;
    }
  }

  return controller::readParams(p);
}

int jointController::init(std::vector<configuration *> *Cfgs) {
  int retval = 1;

  if (!controller::init(Cfgs)) {
    return 0;
  }

  jointToCtrl = new singleJointController *[mech->numDOFs];
  bzero(jointToCtrl, mech->numDOFs * sizeof(void *));

  for (int i = 0; i < cfg->mech->numJoints(); i++) {
    joint *jt = cfg->mech->getJoint(i);

    singleJointController *sjc = new singleJointController;
    sjc->verboseLevel = verboseLevel;

    if (!sjc->init(jt)) {
      retval = 0;
    }
    controllers.push_back(sjc);
    jointToCtrl[sjc->idx] = sjc;
  }

  Tcmd = 0;

  if (gainFile[0]) {
    FILE *fp = fopen(gainFile, "r");
    if (fp) {
      if (!readGains(fp)) {
        if (verboseLevel >= SO_ERRORS) {
          logError("jointController::init");
          logPrintf("  error(s) reading gainFile %s\n", gainFile);
        }
        retval = 0;
      }
      fclose(fp);
    } else {
      if (verboseLevel >= SO_ERRORS) {
        logError("jointController::init");
        logPrintf("  couldn't open gainFile %s\n", gainFile);
      }
      retval = 0;
    }
  }

  return retval;
}

int jointController::cleanup(void) {
  int retval = 1;

  if (jointToCtrl) delete[] jointToCtrl;
  jointToCtrl = NULL;

  for (int i = 0; i < isize(controllers); i++) {
    if (ctrl(i)) delete ctrl(i);
  }
  controllers.clear();
  return controller::cleanup() & retval;
}

int jointController::reset(void) {
  int i;
  int retval = 1;

  retval &= controller::reset();

  for (i = 0; i < isize(controllers); i++) {
    retval &= ctrl(i)->reset();
  }

  return retval;
}

int jointController::computeTorqueCommand(double CurrentTime,
                                          int &computedAcc) {
  int i;
  double actualDt = CurrentTime - currentTime;

  currentTime = CurrentTime;
  Tcmd = 0;
  status = CTRL_DONE;
  computedAcc = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("jointController: computing torque command (t = %.4f)\n",
              currentTime);
  }

  for (i = 0; i < isize(controllers); i++) {
    singleJointController *sjc = ctrl(i);
    if (cfg->isPassive(sjc->jt, sjc->jdim)) {
      Tcmd(sjc->idx) = 0;
    } else {
      Tcmd(sjc->idx) = sjc->computeTorqueCommand(currentTime, actualDt);
      if (sjc->status < status) status = sjc->status;
    }
  }

  return 1;
}

int jointController::computeAccelerationCommand(double CurrentTime) {
  int i;

  currentTime = CurrentTime;
  accCmd = 0;
  status = CTRL_DONE;

  for (i = 0; i < isize(controllers); i++) {
    singleJointController *sjc = ctrl(i);
    accCmd(sjc->idx) = sjc->computeAccelerationCommand(currentTime, maxDt());
    if (sjc->status < status) status = sjc->status;
  }

  return 1;
}

int jointController::madeProgress(double CurrentTime) { return 1; }

int jointController::readGains(FILE *fp) {
  int i;

  for (i = 0; i < isize(controllers); i++) {
    if (!ctrl(i)->readGains(fp)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("jointController::readGains");
        logPrintf("  controller %d failed to read gains\n", i);
      }
      return 0;
    }
  }
  return 1;
}

int jointController::writeGains(FILE *fp) {
  int i;

  for (i = 0; i < isize(controllers); i++) {
    if (!ctrl(i)->writeGains(fp)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("jointController::writeGains");
        logPrintf("  controller %d failed to write gains\n", i);
      }
      return 0;
    }
  }
  return 1;
}
