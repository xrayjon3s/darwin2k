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

#ifndef INCjointController_h
#define INCjointController_h

#ifdef D2K_INTERNAL
#include <controller.h>
#else
#include <darwin2k/controller.h>
#endif

class joint;

enum d2kCtrlStatus { CTRL_ERROR = -1, CTRL_ACTIVE = 0, CTRL_DONE = 1 };

class singleJointController : public synObject {
 public:
  enum motionMode { DISABLED, POSITION, VELOCITY, FORCE, ACCEL,
		    TRAJECTORY, COORDINATED, VELOCITY_SYNC };
 protected:
  motionMode mode;  // use getMode, setMode for access

 public:
  joint *jt;
  int jdim;
  int idx;
  double lastTime;
  
  // position & velocity mode gains & variables
  double kp, kv, ki;   // position, velocity, integral gains
  double p, v;         // desired position, velocity
  double kvi;          // integral gain for velocity commands
  double errorI;       // integral of error
  double thresh;       // error threshold
  double lastPos;      // last position; used for smoothing velocity
  double vfilt;        // filtered velocity

  // trajectory mode gains & variables
  double kat, kvt;     // accel, velocity gains for trajectory following
  double maxAcc;       // desired accel for trajectory    (magnitude)
  double acc;          // commanded acc (signed)
  double completed;    // fraction completed
  double tt;           // predicted time to complete trajectory
  double goalP;        // goal position
  double startP;       // starting position
  double startV;       // starting velocity
  double startT;       // starting time
  double timeout;      // max time for motion
  double accEndT;      // switch from accel to decel
  double decBeginT;    // switch from accel to decel

  d2kCtrlStatus status;   // 1 = done, 0 = still going, -1 = timed out

  singleJointController *master;

  MAKE_COVER_FUNCTIONS(singleJointController);
  DECLARE_PARENT_CLASS(synObject);

  singleJointController(void);

  int init(joint *jt);
  int setMode(motionMode newMode, singleJointController *newMaster = NULL);
  motionMode getMode(void) const { return mode; }

  double computeTorqueCommand(double t, double dt);
  double computeAccelerationCommand(double t, double dt);

  ////////////////////////////////////////
  // functions for commanding joints
  ////////////////////////////////////////

  // tries to hold current joint value
  int holdPosition(void);

  // tries to accelerate to new velocity, with the indicated acceleration.
  // accMagnitude < 0 indicates that maxAcc should be used.
  int accelerateToVelocity(double newV, double accMagnitude = -1);

  // exerts constant force/torque
  int setForceCommand(double f);

  // PID control for position
  int setPositionCommand(double p, double Timeout);

  // PID control for velocity
  int setVelocityCommand(double v);

  // follows a linear trajectory w/ parabolic blends, moving at
  // the indicated maximum speed
  int followTrajectory(double goalPosition, double maxVelocity,
		       double timeout);


  // follows a linear trajectory w/ parabolic blends, aiming to
  // complete the motion at the indicated time
  int followTimedTrajectory(double goalPosition, double time,
			    double timeout);

  // moves to the indicated position, trying to keep percent of path
  // complete the same as that of the master controller.
  int coordinatedMove(double goalPosition, 
		      singleJointController *master,
		      double timeout);

  int readGains(FILE *fp);
  int writeGains(FILE *fp);
};

class jointController : public controller {
 public:
  d2kCtrlStatus status;
  int alwaysUpdate;
  ptrList controllers;
  char gainFile[200];
  singleJointController **jointToCtrl;
  double currentTime;

  MAKE_COVER_FUNCTIONS(jointController);
  DECLARE_PARENT_CLASS(controller);

  jointController::jointController(void);

  //////////////////////////////
  // inherited from evComponent
  //////////////////////////////
  virtual int readParams(paramParser *p);
  virtual int init(configuration *cfg);
  virtual int cleanup(void);

  //////////////////////////////
  // inherited from controller
  //////////////////////////////
  virtual int computeTorqueCommand(double currentTime,
				   int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);

  //////////////////////////////
  // new methods
  //////////////////////////////
  int readGains(FILE *fp);
  int writeGains(FILE *fp);

  singleJointController *ctrl(int i) { 
    return (singleJointController *)(controllers.list[i]);
  }

  singleJointController *ctrl(joint *jt) {
    return jointToCtrl[jt->offset - mech->offset];
  }
};

#endif /* INCjointController_h */
