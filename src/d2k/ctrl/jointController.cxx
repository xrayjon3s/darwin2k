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
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <jointController.h>

DEFINE_CLASS_ID(singleJointController);
DEFINE_CLASS_ID(jointController);


//////////////////////////////////////////////////////////////////////
//
// singleJointController methods
//
//////////////////////////////////////////////////////////////////////

singleJointController::singleJointController {
  jt = NULL;
  mode = POSITION;
  jdim = 0;

  kp = kv = ki = 0;
  kat = kvt = 0;
  error = 0;
}

int singleJointController::setMode(motionMode newMode) {
  if (!jt) {
    if (verboseLevel >= SO_ERRORS) {
      logError("singleJointController::setMode");
      logPrintf("  joint has not been set!\n");
    }
    return 0;
  }
  mod = newMode;
  errorI = 0;
}

double singleJointController::computeTorqueCommand(double dt) {
  if (!jt) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("singleJointController::computeTorqueCommand");
      logPrintf("  joint has not been set!\n");
    }
    return 0;
  }

  switch(mode) {
  case DISABLED:
    return 0;

  case POSITION:
    errorI = (p-jt->pos)*dt;
    return (p - jt->pos)*kp - (jt->dval)*kv + errorI*ki;

  case VELOCITY:
    errorI += (v - jt->dval)*dt;
    return (v - jt->dval) * kv + errorI * kvi;

  case FORCE:
    return p;
    
  case TRAJECTORY:
    

  case COORDINATED:
    
  }

  if (verboseLevel >= SO_WARNINGS) {
    logWarning("singleJointController::computeTorqueCommand");
    logPrintf("  unknown mode %d\n", mode);
  }
  return 0;
}

int singleJointController::holdPosition(void) {
  if (!setMode(POSITION)) return 0;
  p = jt->val;
  return 1;
}

int singleJointController::followTrajectory(double goalPosition, 
					    double maxVelocity) {
  if (!setMode(TRAJECTORY)) return 0;
  p = goalPosition;
  tt = (maxVelocity - jt->dval)
}

int singleJointController::followTimedTrajectory(double goalPosition, 
						  double time) {
  if (!setMode(TRAJECTORY)) return 0;
  p = goalPosition;
  
}

void singleJointController::coordinatedMove(double goalPosition, double time, 
					    singleJointController *master) {
  if (!setMode(COORDINATED)) return 0;
}

void singleJointController::computeTrajectory(void) {
}
