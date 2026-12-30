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
//   $Id: roverController2.cxx,v 1.8 2002/06/18 16:02:04 xrayjones Exp $
//
// Change history:
//   $Log: roverController2.cxx,v $
//   Revision 1.8  2002/06/18 16:02:04  xrayjones
//   Fixed bug in ackermann
//
//   Revision 1.7  2002/04/22 18:06:55  xrayjones
//   Fixed bug in distToAngle and angleToDist
//
//   Revision 1.6  2002/03/15 01:27:59  xrayjones
//   Updated rover stuff
//
//   Revision 1.5  2002/03/15 00:32:23  xrayjones
//   Rover controller is now working
//
//   Revision 1.4  2002/03/14 23:08:51  xrayjones
//   Working on controller
//
//   Revision 1.3  2002/03/14 17:13:59  xrayjones
//   Misc stuff
//
//   Revision 1.2  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.1  2001/12/13 18:18:58  xrayjones
//   Adding roverController2 class
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <ctrlLocal.h>
#include <locomotion.h>
#include <roverController2.h>

DEFINE_CLASS_ID(roverController2);
DEFINE_CLASS_ID(roverSequencer);

roverController2::roverController2(void) {
  angleToDist = 0.2015 / 2;  // wheel radius
  distToAngle = 1.0 / angleToDist;

  steeringJts = NULL;
  driveJts = NULL;
  steeringCtrl = NULL;
  driveCtrl = NULL;
  driveSign = NULL;
  steeringSign = NULL;
  inPlaceAngle = NULL;
  inPlaceSign = NULL;
  jdisp = NULL;
  steerAngle = NULL;
  steerVel = NULL;
  driveVel = NULL;
  driveDist = NULL;

  cmd = HOLD;
  origin = 0;

  steeringKp = 2;
  steeringKv = 2.828;
  steeringKi = 0.1;

  steeringKat = 1;
  steeringKvt = 2.828;
  steeringKvi = 2;

  steeringThresh = 2.0 * M_PI / 180.0;
  steeringMaxAcc = M_PI;

  steeringVel = M_PI / 3;

  driveKp = 4;
  driveKv = 4;
  driveKi = 0.4;

  driveKat = 1;
  driveKvt = 2.828;
  driveKvi = 0.2;

  driveThresh = 5.0 * M_PI / 180.0;
  driveMaxAcc = 2 * M_PI;
  _maxDt = 0.003;
}

int roverController2::findJoints(void) {
  int i, whichWheel;

  triple basex = cfg->mech->root->r * triple(1, 0, 0);
  triple basey = cfg->mech->root->r * triple(0, 1, 0);

  wheels.clear();

  for (i = 0; i < cfg->numModules(); i++) {
    module *m = cfg->getModule(i);
    if (IS_OF_TYPE(m, wheelModule, 1)) {
      wheels.push_back(m);
    }
  }

  steeringJts = new joint *[isize(wheels)];
  driveJts = new joint *[isize(wheels)];
  steeringCtrl = new singleJointController *[isize(wheels)];
  driveCtrl = new singleJointController *[isize(wheels)];
  steerAngle = new double[isize(wheels)];
  steerVel = new double[isize(wheels)];
  driveVel = new double[isize(wheels)];
  driveDist = new double[isize(wheels)];
  driveSign = new double[isize(wheels)];
  steeringSign = new double[isize(wheels)];
  inPlaceAngle = new double[isize(wheels)];
  inPlaceSign = new double[isize(wheels)];
  jdisp = new triple[isize(wheels)];

  bzero(steeringJts, isize(wheels) * sizeof(joint *));
  bzero(driveJts, isize(wheels) * sizeof(joint *));
  bzero(steeringCtrl, isize(wheels) * sizeof(singleJointController *));
  bzero(driveCtrl, isize(wheels) * sizeof(singleJointController *));
  bzero(steerAngle, isize(wheels) * sizeof(double));
  bzero(steerVel, isize(wheels) * sizeof(double));
  bzero(driveVel, isize(wheels) * sizeof(double));
  bzero(driveDist, isize(wheels) * sizeof(double));
  bzero(driveSign, isize(wheels) * sizeof(double));
  bzero(steeringSign, isize(wheels) * sizeof(double));
  bzero(inPlaceAngle, isize(wheels) * sizeof(double));
  bzero(inPlaceSign, isize(wheels) * sizeof(double));
  bzero(jdisp, isize(wheels) * sizeof(triple));

  for (i = 0; i < isize(wheels); i++) {
    wheelModule *wheel = getWheel(i);
    driveJts[i] = wheel->getJoint();
    if (driveJts[i]) {
      steeringJts[i] = driveJts[i]->l0->parentJoint;
      if (fabs(steeringJts[i]->axis[0](2)) < 0.7071) {
        steeringJts[i] = NULL;
      }
    }
  }

  return 1;
}

int roverController2::init(std::vector<configuration *> *Cfgs) {
  int i;
  int retval = 1;

  if (!jointController::init(Cfgs)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("roverController2::init");
      logPrintf("  jointController::init failed\n");
    }
    return 0;
  }

  if (!findJoints()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("roverController2::init");
      logPrintf("  findJoints() failed\n");
    }
    return 0;
  }

  //
  // initialize controller arrays
  //

  for (i = 0; i < isize(wheels); i++) {
    if (i == 0) {
      angleToDist = getWheel(i)->radius;
      distToAngle = 1.0 / angleToDist;
    }
    if (steeringJts[i]) steeringCtrl[i] = ctrl(steeringJts[i]);
    if (driveJts[i]) driveCtrl[i] = ctrl(driveJts[i]);

    if (steeringCtrl[i]) {
      steeringCtrl[i]->kp = steeringKp;
      steeringCtrl[i]->kv = steeringKv;
      steeringCtrl[i]->ki = steeringKi;

      steeringCtrl[i]->kat = steeringKat;
      steeringCtrl[i]->kvt = steeringKvt;
      steeringCtrl[i]->kvi = steeringKi;

      steeringCtrl[i]->thresh = steeringThresh;
      steeringCtrl[i]->maxAcc = steeringMaxAcc;
    }

    if (driveCtrl[i]) {
      driveCtrl[i]->kp = driveKp;
      driveCtrl[i]->kv = driveKv;
      driveCtrl[i]->ki = driveKi;

      driveCtrl[i]->kat = driveKat;
      driveCtrl[i]->kvt = driveKvt;
      driveCtrl[i]->kvi = driveKvi;

      driveCtrl[i]->thresh = driveThresh;
      driveCtrl[i]->maxAcc = driveMaxAcc;
    }
  }

  // figure out some kinematic stuff
  triple basex = cfg->mech->root->r * triple(1, 0, 0);
  triple basey = cfg->mech->root->r * triple(0, 1, 0);
  triple z(0, 0, 1);

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(basex);
    PRINT_TRIPLE(basey);
  }

  for (i = 0; i < isize(wheels); i++) {
    triple disp;
    double angle;

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("\n\n--------------------------------\nwheel %d\n", i);
    }

    if (steeringJts[i]) {
      disp = steeringJts[i]->origin - cfg->mech->root->T(origin);
      jdisp[i](0) = disp * basex;
      jdisp[i](1) = disp * basey;
      jdisp[i](2) = 0;

      steeringSign[i] = steeringJts[i]->axis[0] * z > 0 ? 1 : -1;

      angle = atan2(jdisp[i](1), jdisp[i](0));
      if (angle > M_PI / 2)
        angle -= M_PI;
      else if (angle < -M_PI / 2)
        angle += M_PI;

      inPlaceAngle[i] = angle * steeringSign[i];
    } else {
      inPlaceAngle[i] = 0;
    }

    // recompute jdisp[i] for drive joint
    disp = getWheel(i)->center() - cfg->mech->root->T(origin);
    jdisp[i](0) = disp * basex;
    jdisp[i](1) = disp * basey;
    jdisp[i](2) = 0;

    // compute driveSign
    triple wheelDriveDir = getWheel(i)->axis();
    if (wheelDriveDir * basex < 0)
      driveSign[i] = 1;
    else
      driveSign[i] = -1;

    // compute signs for in-place drive commands
    triple inPlaceAxis;
    inPlaceAxis(0) = getWheel(i)->axis() * basex;
    inPlaceAxis(1) = getWheel(i)->axis() * basey;
    inPlaceAxis(2) = 0;

    quaternion Q(cos(angle / 2), triple(0, 0, sin(angle / 2)));
    PRINT_TRIPLE(inPlaceAxis);

    inPlaceAxis = Q * inPlaceAxis * ~Q;

    if (jdisp[i] * inPlaceAxis > 0) {
      inPlaceSign[i] = 1;
    } else {
      inPlaceSign[i] = -1;
    }

    if (steeringJts[i]) {
      triple v = getWheel(i)->center() - steeringJts[i]->origin;
      v(2) = 0;
      turningAngleToDist = abs(v);
      v = steeringJts[i]->origin - cfg->mech->root->T(origin);
      v(2) = 0;
      turningAngleToDist += abs(v);
    } else {
      turningAngleToDist =
          abs(getWheel(i)->center() - cfg->mech->root->T(origin));
    }

    if (verboseLevel >= SO_INFO) {
      PRINT_TRIPLE(steeringJts[i]->axis[0]);
      PRINT_TRIPLE(wheelDriveDir);
      PRINT_TRIPLE(jdisp[i]);
      printf("  angle: %.1f\n", inPlaceAngle[i] * 180 / M_PI);
      printf("  turningAngleToDist: %.3f\n", turningAngleToDist);
      PRINT_TRIPLE(inPlaceAxis);
      logPrintf("driveSign[%d] = %.0f\n", i, driveSign[i]);
    }
  }

  return retval;
}

int roverController2::cleanup(void) {
  if (steeringJts) delete[] steeringJts;
  if (driveJts) delete[] driveJts;

  if (steeringCtrl) delete[] steeringCtrl;
  if (driveCtrl) delete[] driveCtrl;

  // kinematic info
  if (steerAngle) delete[] steerAngle;
  if (steerVel) delete[] steerVel;
  if (driveVel) delete[] driveVel;
  if (driveDist) delete[] driveDist;

  if (driveSign) delete[] driveSign;
  if (inPlaceAngle) delete[] inPlaceAngle;
  if (inPlaceSign) delete[] inPlaceSign;
  if (jdisp) delete[] jdisp;

  steeringJts = NULL;
  driveJts = NULL;
  steeringCtrl = NULL;
  driveCtrl = NULL;
  driveSign = NULL;
  inPlaceAngle = NULL;
  inPlaceSign = NULL;
  jdisp = NULL;
  steerAngle = NULL;
  steerVel = NULL;
  driveVel = NULL;
  driveDist = NULL;

  wheels.clear();

  return jointController::cleanup();
}

int roverController2::readParams(paramParser *p) {
  if (!jointController::readParams(p)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("roverController2::readParams");
      logPrintf("  jointController::readParams failed\n");
    }
    return 0;
  }

  p->QGET_TRIPLE(origin);

  p->GET_DOUBLE(steeringKp);
  p->GET_DOUBLE(steeringKv);
  p->GET_DOUBLE(steeringKi);

  p->QGET_DOUBLE(steeringKat);
  p->QGET_DOUBLE(steeringKvt);
  p->QGET_DOUBLE(steeringKvi);

  if (p->QGET_DOUBLE(steeringThresh)) steeringThresh *= M_PI / 180;
  if (p->QGET_DOUBLE(steeringMaxAcc)) steeringMaxAcc *= M_PI / 180;

  p->QGET_DOUBLE(driveKp);
  p->QGET_DOUBLE(driveKv);
  p->QGET_DOUBLE(driveKi);

  p->QGET_DOUBLE(driveKat);
  p->QGET_DOUBLE(driveKvt);
  p->QGET_DOUBLE(driveKvi);

  p->QGET_DOUBLE(driveThresh);
  p->QGET_DOUBLE(driveMaxAcc);

  return 1;
}

int roverController2::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = jointController::setVariables(taskParams);

  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    if (!strcmp(varname, "steeringKp")) {
      steeringKp = p->val;

    } else if (!strcmp(varname, "steeringKv")) {
      steeringKv = p->val;

    } else if (!strcmp(varname, "steeringKi")) {
      steeringKi = p->val;

    } else if (!strcmp(varname, "steeringKat")) {
      steeringKat = p->val;

    } else if (!strcmp(varname, "steeringKvt")) {
      steeringKvt = p->val;

    } else if (!strcmp(varname, "steeringKvi")) {
      steeringKvi = p->val;

    } else if (!strcmp(varname, "steeringThresh")) {
      steeringThresh = p->val;

    } else if (!strcmp(varname, "steeringMaxAcc")) {
      steeringMaxAcc = p->val;

    } else if (!strcmp(varname, "driveKp")) {
      driveKp = p->val;

    } else if (!strcmp(varname, "driveKv")) {
      driveKv = p->val;

    } else if (!strcmp(varname, "driveKi")) {
      driveKi = p->val;

    } else if (!strcmp(varname, "driveKat")) {
      driveKat = p->val;

    } else if (!strcmp(varname, "driveKvt")) {
      driveKvt = p->val;

    } else if (!strcmp(varname, "driveKvi")) {
      driveKvi = p->val;

    } else if (!strcmp(varname, "driveThresh")) {
      driveThresh = p->val;

    } else if (!strcmp(varname, "driveMaxAcc")) {
      driveMaxAcc = p->val;
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::abort(void)
//
//////////////////////////////////////////////////////////////////////
int roverController2::abort(void) {
  int i;

  cmd = HOLD;
  cmdStatus = CTRL_DONE;
  cmdState = 0;

  for (i = 0; i < isize(wheels); i++) {
    if (steeringCtrl[i]) steeringCtrl[i]->holdPosition();
    if (driveCtrl[i]) driveCtrl[i]->holdPosition();
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::drive(double distance, double vel)
//
//////////////////////////////////////////////////////////////////////
int roverController2::drive(double distance, double vel) {
  int i;

  cmdDriveDist = distance;
  cmdDriveVel = copysign(fabs(vel), distance);
  cmd = DRIVE;
  cmdStatus = CTRL_ACTIVE;
  cmdState = 0;

  if (verboseLevel >= SO_INFO) {
    logPrintf("drive(%.3f, %.3f)\n", distance, vel);
    logPrintf("*** turning wheels to 0 degrees ***\n");
  }

  for (i = 0; i < isize(wheels); i++) {
    driveVel[i] = copysign(fabs(vel) * distToAngle, distance) * driveSign[i];
    driveDist[i] = distance * distToAngle * driveSign[i];
    if (steeringCtrl[i]) {
      steeringCtrl[i]->followTrajectory(0, steeringVel, 2.0);
    }
    if (driveCtrl[i]) driveCtrl[i]->holdPosition();

    if (verboseLevel >= SO_INFO) {
      logPrintf("   driveVel[i] = %.3f\n", driveVel[i]);
      logPrintf("   driveDist[i] = %.3f\n", driveDist[i]);
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::crab(double angle, double distance, double vel)
//
//////////////////////////////////////////////////////////////////////
int roverController2::crab(double angle, double distance, double vel) {
  int i;

  cmdDriveDist = distance;
  cmdDriveVel = vel;
  cmdDriveAngle = angle * M_PI / 180.0;
  cmd = CRAB;
  cmdStatus = CTRL_ACTIVE;
  cmdState = 0;

  if (verboseLevel >= SO_INFO) {
    logPrintf("crab(%.3f, %.3f, %.3f)\n", angle, distance, vel);
  }

  for (i = 0; i < isize(wheels); i++) {
    driveVel[i] = vel * distToAngle * driveSign[i];
    driveDist[i] = distance * distToAngle * driveSign[i];
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  wheel %d:  driveDist = %.3f  driveVel = %.3f\n",
                driveDist[i], driveVel[i]);
    }
    if (steeringCtrl[i]) {
      steeringCtrl[i]->followTrajectory(cmdDriveAngle * steeringSign[i],
                                        steeringVel, 2.0);
    }
    if (driveCtrl[i]) {
      driveCtrl[i]->holdPosition();
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::ackermann(double angle, double distance, double vel)
//
//////////////////////////////////////////////////////////////////////
int roverController2::ackermann(double radius, double distance, double vel) {
  int i;

  cmdDriveDist = distance;
  cmdDriveAngle = radius;
  cmdDriveVel = vel;
  cmd = ACKERMANN;
  cmdStatus = CTRL_ACTIVE;
  cmdState = 0;

  if (verboseLevel >= SO_INFO) {
    logPrintf("ackermann(%.3f, %.3f, %.3f)\n", radius, distance, vel);
  }

  for (i = 0; i < isize(wheels); i++) {
    triple disp = jdisp[i];
    int swapped = 1;

    disp(0) += radius;
    double angle = atan2(disp(1), disp(0));

    if (angle > M_PI / 2) {
      angle -= M_PI;
      swapped = -1;
    } else if (angle < -M_PI / 2) {
      angle += M_PI;
      swapped = -1;
    }

    if (steeringCtrl[i]) {
      steeringCtrl[i]->followTrajectory(angle * steeringSign[i], steeringVel,
                                        2.0);
    }

    double groundVel = vel * abs(disp) / fabs(radius);

    driveVel[i] = copysign(groundVel * distToAngle, driveSign[i]);
    driveDist[i] = copysign(distance * distToAngle * abs(disp) / fabs(radius),
                            driveSign[i] * swapped);
    if (driveCtrl[i]) {
      driveCtrl[i]->holdPosition();
    }

    if (verboseLevel >= SO_INFO) {
      logPrintf("  steeringAngle[%d] = %.3f\n  ", i, angle);
      PRINT_TRIPLE(disp);
      logPrintf("    driveVel[i] = %.3f\n", driveVel[i]);
      logPrintf("    driveDist[i] = %.3f\n", driveDist[i]);
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::turnInPlace(double heading, double vel)
//
//////////////////////////////////////////////////////////////////////
int roverController2::turnInPlace(double heading, double vel) {
  int i;

  if (verboseLevel >= SO_INFO) {
    logPrintf("turnInPlace(%.3f, %.3f)\n", heading, vel);
  }

  heading *= M_PI / 180.0;

  cmdDriveVel = vel;
  cmdDriveAngle = heading;
  cmd = TURN_IN_PLACE;
  cmdStatus = CTRL_ACTIVE;
  cmdState = 0;

  for (i = 0; i < 4; i++) {
    if (steeringCtrl[i]) {
      steeringCtrl[i]->followTrajectory(inPlaceAngle[i], steeringVel, 2.0);
    }
    driveVel[i] = copysign(vel * distToAngle, heading) * inPlaceSign[i];
    driveDist[i] = heading * turningAngleToDist * distToAngle * inPlaceSign[i];
    if (driveCtrl[i]) {
      driveCtrl[i]->holdPosition();
    }

    if (verboseLevel >= SO_INFO) {
      logPrintf("  steeringAngle[%d] = %.3f\n", i, inPlaceAngle[i]);
      logPrintf("   driveVel[i] = %.3f\n", driveVel[i]);
      logPrintf("   driveDist[i] = %.3f\n", driveDist[i]);
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::rotateAboutPoint(double cx, double cy, double vel)
//
//////////////////////////////////////////////////////////////////////
int roverController2::rotateAboutPoint(double cx, double cy, double vel) {
  rotationX = cx;
  rotationY = cy;
  cmdDriveVel = vel;
  cmd = ROTATE_ABOUT_POINT;
  cmdStatus = CTRL_ACTIVE;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int roverController2::computeTorqueCommand()
//
//////////////////////////////////////////////////////////////////////
int roverController2::computeTorqueCommand(double CurrentTime,
                                           int &computedAcc) {
  int retval = 1;
  double temp = currentTime;
  currentTime = CurrentTime;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("roverController2: cmd = %d  cmdStatus = %d\n", cmd, cmdStatus);
  }

  switch (cmd) {
    case HOLD:
      cmdStatus = CTRL_DONE;
      break;

    case TURN_IN_PLACE:
      cmdStatus = doDrive();
      break;

    case DRIVE:
      cmdStatus = doDrive();
      break;

    case CRAB:
      cmdStatus = doDrive();
      break;

    case ACKERMANN:
      cmdStatus = doDrive();
      break;

    case ROTATE_ABOUT_POINT:
      cmdStatus = doRotateAboutPoint();
      break;
  }

  if (cmdStatus == CTRL_DONE && cmd != HOLD) {
    // finished command
    if (verboseLevel >= SO_INFO) {
      logPrintf("roverController2: finished command\n");
    }
    abort();
  } else if (cmdStatus == -1) {
    if (verboseLevel >= SO_WARNINGS) {
      logPrintf("roverController2: command %d failed\n", cmd);
    }
    abort();
  }

  // note: pass CurrentTime here, since jointController needs to figure
  // out the actual elapsed time.  also need to restore currentTime to
  // previous value, since the jointController needs it
  currentTime = temp;
  return jointController::computeTorqueCommand(CurrentTime, computedAcc);
}

void roverController2::getBodyVelocity(triple &vel, triple &omega) {
  triple baseX = cfg->mech->root->Tdir(triple(1, 0, 0));
  triple baseY = cfg->mech->root->Tdir(triple(0, 1, 0));
  triple baseZ = cfg->mech->root->Tdir(triple(0, 0, 1));

  vel = omega = 0;  // zero by default

  switch (cmd) {
    case HOLD:
      return;

    case DRIVE:
      if (cmdState < 2) return;
      vel = baseX * cmdDriveVel;
      omega = 0;
      return;

    case TURN_IN_PLACE:
      if (cmdState < 2) return;
      vel = 0;
      omega =
          baseZ * copysign(cmdDriveVel * turningAngleToDist, -cmdDriveAngle);
      return;

    case CRAB:
      if (cmdState < 2) return;
      vel = cmdDriveVel *
            (baseX * cos(-cmdDriveAngle) + baseY * sin(-cmdDriveAngle));
      omega = 0;
      return;

    case ACKERMANN:
      // FINISH
      return;
  }
}

//////////////////////////////////////////////////////////////////////
// private methods
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// d2kCtrlStatus roverController2::waitForSteering(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::waitForSteering(void) {
  int i;
  d2kCtrlStatus myStatus = CTRL_DONE;

  for (i = 0; i < isize(wheels); i++) {
    if (steeringCtrl[i]) {
      if (steeringCtrl[i]->status < myStatus) {
        myStatus = steeringCtrl[i]->status;
      }
    }
  }

  /*
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("waiting for steering: %d %d %d %d\n",
              steeringCtrl[0]->status,
              steeringCtrl[1]->status,
              steeringCtrl[2]->status,
              steeringCtrl[3]->status);
    logPrintf("  %.3f %.3f %.3f %.3f\n",
              steeringJts[0]->pos(0),
              steeringJts[1]->pos(0),
              steeringJts[2]->pos(0),
              steeringJts[3]->pos(0));
  }
  */

  return myStatus;
}

//////////////////////////////////////////////////////////////////////
//
// d2kCtrlStatus roverController2::waitForAccel(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::waitForAccel(void) {
  int i;
  d2kCtrlStatus myStatus = CTRL_DONE;

  for (i = 0; i < isize(wheels); i++) {
    if (!driveCtrl[i]) continue;
    if (fabs(driveCtrl[i]->v - driveCtrl[i]->vfilt) > driveThresh) {
      myStatus = CTRL_ACTIVE;
    }
  }

  if (myStatus != CTRL_DONE && currentTime > timeout) return CTRL_ERROR;

  return myStatus;
}

//////////////////////////////////////////////////////////////////////
//
// d2kCtrlStatus roverController2::waitForBraking(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::waitForBraking(void) {
  int i;
  d2kCtrlStatus myStatus = CTRL_DONE;

  for (i = 0; i < isize(wheels); i++) {
    if (!driveCtrl[i]) continue;
    if (driveCtrl[i]->getMode() == singleJointController::ACCEL) {
      if (fabs(driveCtrl[i]->vfilt) <= driveThresh) {
        // hold current position
        driveCtrl[i]->holdPosition();
      } else
        myStatus = CTRL_ACTIVE;
    }
  }

  if (myStatus != CTRL_DONE && currentTime > timeout) return CTRL_ERROR;

  return myStatus;
}

//////////////////////////////////////////////////////////////////////
//
// d2kCtrlStatus roverController2::waitForDrive(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::waitForDrive(void) {
  int i;
  double thresh;

  d2kCtrlStatus myStatus = CTRL_DONE;

  for (i = 0; i < isize(wheels); i++) {
    if (!driveCtrl[i]) continue;

    double distTravelled = driveJts[i]->pos(0) - driveCtrl[i]->startP;

    if (driveDist[i] > 0) {
      thresh = sq(driveCtrl[i]->vfilt) / (2 * driveCtrl[i]->acc);
      if (driveCtrl[i]->vfilt < 0) thresh = 0;

      if (distTravelled < driveDist[i] - thresh) myStatus = CTRL_ACTIVE;

    } else {
      thresh = fabs(sq(driveCtrl[i]->vfilt) / fabs(2 * driveCtrl[i]->acc));
      if (driveCtrl[i]->vfilt > 0) thresh = 0;

      if (distTravelled > driveDist[i] + thresh) myStatus = CTRL_ACTIVE;
    }
    if (verboseLevel >= SO_ULTRASPEW) {
      printf("distTravelled[%d] = %.3f\n", i, distTravelled);
      printf("  driveVel[%d] = %.3f\n", i, driveVel[i]);
      printf("  jt[%d]->vel(0) = %.3f\n", i, driveCtrl[i]->vfilt);
      printf("  driveDist[%d] = %.3f\n", i, driveDist[i]);
      printf("  thresh: %.3f\n", thresh);
    }
  }

  if (myStatus != CTRL_DONE && currentTime > timeout) return CTRL_ERROR;

  return myStatus;
}

//////////////////////////////////////////////////////////////////////
//
// commandStatus roverController2::doDrive(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::doDrive(void) {
  int i;

  switch (cmdState) {
    case 0:

      //////////////////////////////////////
      // wait for steering command to finish
      //////////////////////////////////////

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: waiting for steering\n");
      }

      switch (waitForSteering()) {
        case CTRL_ERROR:
          cmdState = 3;
          if (verboseLevel > SO_INFO) {
            logPrintf(
                "*** roverController2::doDrive(): timeout while steering\n");
          }
          return CTRL_ERROR;

        case CTRL_ACTIVE:
          return CTRL_ACTIVE;

        case CTRL_DONE:
          if (verboseLevel >= SO_INFO) {
            logPrintf("*** roverController2::doDrive() - finished steering\n");
          }
          cmdState = 1;
          // fall through to case 1
      }
      // fall through to case 1

    case 1:

      //////////////////////////////////////
      // issue drive command
      //////////////////////////////////////

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: sending drive command\n");
      }

      timeout = 0;
      for (i = 0; i < isize(wheels); i++) {
        if (steeringCtrl[i]) {
          steeringCtrl[i]->holdPosition();
        }
        if (driveCtrl[i]) {
          driveCtrl[i]->accelerateToVelocity(driveVel[i]);
        }
        double tempTimeout = fabs(driveDist[i] / driveVel[i]);
        if (tempTimeout > timeout) timeout = tempTimeout;
      }
      timeout = currentTime + 2 * timeout;
      cmdState = 2;
      // fall through to case 2

    case 2:

      //////////////////////////////////////
      // wait for drive command to finish
      //////////////////////////////////////

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: waiting for drive command\n");
      }

      switch (waitForDrive()) {
        case CTRL_ERROR:
          // timed out; just hold position
          for (i = 0; i < isize(wheels); i++) {
            if (driveCtrl[i]) driveCtrl[i]->holdPosition();
            if (steeringCtrl[i]) steeringCtrl[i]->holdPosition();
          }
          if (verboseLevel > SO_INFO) {
            logPrintf(
                "*** roverController2::doDrive(): timeout while driving\n");
          }
          cmdState = -1;
          return CTRL_ERROR;
          break;

        case CTRL_DONE:
          if (verboseLevel >= SO_INFO) {
            logPrintf("*** roverController2::doDrive() - decelerating\n");
          }
          cmdState = 3;

          for (i = 0; i < isize(wheels); i++) {
            if (!driveCtrl[i]) continue;
            driveCtrl[i]->accelerateToVelocity(0);
            double tempTimeout =
                fabs(driveCtrl[i]->vfilt) / driveCtrl[i]->maxAcc;
            if (tempTimeout > timeout) timeout = tempTimeout;
          }

          timeout = currentTime + 2 * timeout;
          return CTRL_ACTIVE;
      }
      break;

    case 3:
      ////////////////////////////////////////
      // wait for deceleration to finish
      ////////////////////////////////////////

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: waiting for braking\n");
      }

      switch (waitForBraking()) {
        case CTRL_ERROR:
          cmdState = -1;
          for (i = 0; i < isize(wheels); i++) {
            if (driveCtrl[i]) driveCtrl[i]->holdPosition();
          }
          if (verboseLevel > SO_INFO) {
            logPrintf(
                "*** roverController2::doDrive(): timeout while braking\n");
          }
          return CTRL_ERROR;
          break;

        case CTRL_DONE:
          cmdState = 4;
          for (i = 0; i < isize(wheels); i++) {
            if (driveCtrl[i]) driveCtrl[i]->holdPosition();
          }
          if (verboseLevel > SO_INFO) {
            logPrintf("*** roverController2::doDrive(): finished driving\n");
          }
          return CTRL_DONE;
      }
      break;

    case 4:
      ////////////////////////////////////////
      // done
      ////////////////////////////////////////
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: doDrive() done with command\n");
      }

      return CTRL_DONE;

    case -1:
      ////////////////////////////////////////
      // timeout;
      ////////////////////////////////////////
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("*** roverController2: doDrive() timed out\n");
      }

      return CTRL_ERROR;

    default:
      ////////////////////////////////////////
      // shouldn't be here
      ////////////////////////////////////////
      logError("roverController2::doDrive");
      logPrintf("  bad cmdState %d\n", cmdState);

      return CTRL_ERROR;
  }

  return CTRL_ACTIVE;
}

//////////////////////////////////////////////////////////////////////
//
// commandStatus roverController2::doAckermann(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::doAckermann(void) { return CTRL_ERROR; }

//////////////////////////////////////////////////////////////////////
//
// commandStatus roverController2::doTurnInPlace(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::doTurnInPlace(void) { return CTRL_ERROR; }

//////////////////////////////////////////////////////////////////////
//
// commandStatus roverController2::doRotateAboutPoint(void)
//
//////////////////////////////////////////////////////////////////////
d2kCtrlStatus roverController2::doRotateAboutPoint(void) { return CTRL_ERROR; }

//////////////////////////////////////////////////////////////////////
//
// roverSequencer
//
//////////////////////////////////////////////////////////////////////

roverSequencer::roverSequencer(void) {
  ctrl = NULL;
  controllerLabel = NULL;
}

roverSequencer::~roverSequencer(void) {
  int i;

  for (i = 0; i < numCmds(); i++) {
    delete[] getCmd(i);
  }
}

int roverSequencer::readParams(paramParser *p) {
  const char *sequenceFilename;
  char sequence[200];

  if (!d2kComponent::readParams(p)) {
    logError("roverSequencer::readParams");
    logPrintf("  d2kComponent::readParams() failed\n");
    return 0;
  }

  if (theSimParser.QGET_STRING(controllerLabel)) {
    controllerLabel = copyString(controllerLabel);
  } else {
    controllerLabel = NULL;
  }

  if (theSimParser.GET_STRING(sequenceFilename)) {
    FILE *fp = fopen(sequenceFilename, "r");

    if (fp) {
      while (fgets(sequence, 200, fp)) {
        char *str = copyString(sequence);
        cmds.push_back(str);
      }
      fclose(fp);
    } else {
      logError("roverSequencer::readParams");
      logPrintf("couldn't open sequence file %s\n", sequenceFilename);
      return 0;
    }
  } else
    return 0;

  return 1;
}

#define MAX_ARGS 6

static int getArgs(const char *seqOrig, double *args, int maxArgs = MAX_ARGS) {
  int argNum = 0;
  char *s;
  char seq[200];
  const char *seps = " \t\n";

  strncpy(seq, seqOrig, sizeof(seq) - 1);
  seq[sizeof(seq) - 1] = 0;

  // initialize strtok; skip first argument, which is sequence name
  s = strtok(seq, seps);

  while (argNum < maxArgs && (s = strtok(NULL, seps))) {
    args[argNum] = atof(s);
    argNum++;
  }

  return argNum;
}

d2kCtrlStatus roverSequencer::doCommand(int which) {
  int n;
  int error = 0;
  double args[MAX_ARGS];
  if (which < 0)
    return CTRL_ERROR;
  else if (which >= isize(cmds))
    return CTRL_DONE;

  const char *seq = getCmd(which);

  if (verboseLevel >= SO_INFO) {
    logPrintf("roverSequencer: cmd %d = %s\n", which, seq);
  }

  if (!strncmp(seq, "crab", 4)) {
    n = getArgs(seq, args);
    if (n == 3)
      ctrl->crab(args[0], args[1], args[2]);
    else if (n == 2)
      ctrl->crab(args[0], args[1]);

  } else if (!strncmp(seq, "ackermann", 9)) {
    n = getArgs(seq, args);
    if (n == 3)
      ctrl->ackermann(args[0], args[1], args[2]);
    else if (n == 2)
      ctrl->ackermann(args[0], args[1]);
    else
      error = 1;

  } else if (!strncmp(seq, "turnInPlace", 11)) {
    n = getArgs(seq, args);
    if (n == 2)
      ctrl->turnInPlace(args[0], args[1]);
    else if (n == 1)
      ctrl->turnInPlace(args[0]);

  } else if (!strncmp(seq, "drive", 5)) {
    n = getArgs(seq, args);
    if (n == 2)
      ctrl->drive(args[0], args[1]);
    else if (n == 1)
      ctrl->drive(args[0]);

  } else if (!strncmp(seq, "hold", 4)) {
    ctrl->abort();

  } else {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("roverSequencer::doCommand");
      logPrintf("unknown sequence %s\n", seq);
    }
    return CTRL_ERROR;
  }

  if (error) {
    logPrintf("Unknown sequence or wrong # args: %s\n", seq);
    return CTRL_ERROR;
  }

  if (verboseLevel >= SO_INFO) {
    logPrintf("Sequence: %s\n", seq);
    fflush(logFP);
  }

  return CTRL_ACTIVE;
}

int roverSequencer::update(int &violated) {
  if (status == CTRL_DONE) return 1;

  violated = 0;
  if (currentCmd == -1 || ctrl->cmdStatus == CTRL_DONE) {
    currentCmd++;
    status = doCommand(currentCmd);
  }

  if (status == CTRL_ERROR) return 0;
  return 1;
}

int roverSequencer::init(std::vector<configuration *> *cfgs) {
  if (!d2kComponent::init(cfgs)) {
    return 0;
  }
  status = CTRL_ACTIVE;
  currentCmd = -1;

  return 1;
}

int roverSequencer::cleanup(void) { return d2kComponent::cleanup(); }

int roverSequencer::simInit(d2kSimulator *sim) {
  if (controllerLabel) {
    ctrl = (roverController2 *)sim->getComponentByLabel(controllerLabel);
    if (!ctrl) {
      logError("roverSequencer::simInit");
      logPrintf("  no component named %s\n", controllerLabel);
      return 0;
    } else if (!IS_OF_TYPE(ctrl, roverController2, 1)) {
      logError("roverSequencer::simInit");
      logPrintf("  component %s is type %s, but should be roverController2\n",
                controllerLabel, ctrl->className());
      ctrl = NULL;
      return 0;
    }
  } else {
    ctrl = getD2kComponentByType(sim, roverController2, 1);
    if (!ctrl) {
      logError("roverSequencer::simInit");
      logPrintf("  no roverController2 found\n");
      return 0;
    }
  }

  return 1;
}
