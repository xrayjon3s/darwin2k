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

#include <controller.h>

class singleJointController : public synObject {
  enum motionMode { DISABLED, POSITION, VELOCITY, FORCE, 
		    TRAJECTORY, COORDINATED };

  motionMode mode;
  joint *jt;
  int jdim;
  
  // position & velocity mode gains & variables
  double kp, kv, ki;   // position, velocity, integral gains
  double p, v;         // desired position, velocity
  double kvi;          // integral gain for velocity commands
  double errorI;       // integral of error

  // trajectory mode gains & variables
  double kat, kvt;     // accel, velocity gains for trajectory following
  double tvel, tacc;   // desired velocity & accel for trajectory
  double completed;    // fraction completed
  double tt;           // predicted time to complete trajectory
  int done;            // 1 = done, 0 = still going, -1 = timed out
  double startP;       // starting position
  double startT;       // starting time
  double timeout;      // max time for motion

  singleJointController *master;

  MAKE_COVER_FUNCTIONS(singleJointController);
  DECLARE_PARENT_CLASS(synObject);

  singleJointController(void);

  double computeTorqueCommand(double dt);
  void setMode(motionMode newMode);
  void followTrajectory(double goalPosition, double maxVelocity);
  void followTimedTrajectory(double goalPosition, double time);
  void coordinatedMove(double goalPosition, double time, 
		       singleJointController *master);
 private:
  void computeTrajectory(void);
};

class jointController : public controller {
};

#endif /* INCjointController_h */
