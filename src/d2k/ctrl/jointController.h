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
  enum motionMode { DISABLED, POSITION, VELOCITY, FORCE, 
		    TRAJECTORY, COORDINATED, VELOCITY_SYNC };
 protected:
  motionMode mode;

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

  // trajectory mode gains & variables
  double kat, kvt;     // accel, velocity gains for trajectory following
  double maxAcc;       // desired accel for trajectory    (magnitude)
  double acc;          // commanded acc (signed)
  double completed;    // fraction completed
  double tt;           // predicted time to complete trajectory
  double goalP;        // goal position
  double startP;       // starting position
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
  motionMode getMode(void) const;

  double computeTorqueCommand(double t, double dt);
  double computeAccelerationCommand(double t, double dt);

  // functions for commanding joints
  int holdPosition(void);
  int setForceCommand(double f);
  int setPositionCommand(double p, double Timeout);
  int setVelocityCommand(double v);
  int followTrajectory(double goalPosition, double maxVelocity,
		       double timeout);
  int followTimedTrajectory(double goalPosition, double time,
			    double timeout);
  int coordinatedMove(double goalPosition, double time, 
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
  virtual int updateEveryStep(void) { return alwaysUpdate; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt);
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt);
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
    return jointToCtrl[jt->ch->ix(jt->jointIndex)];
  }
};

#endif /* INCjointController_h */
