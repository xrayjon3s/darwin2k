//######################################################################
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
//   $Id: jointController.h,v 1.16 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: jointController.h,v $
//   Revision 1.16  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ */

#ifndef INCjointController_h
#define INCjointController_h

#ifdef D2K_INTERNAL
#include <controller.h>
#else
#include <darwin2k/controller.h>
#endif

class joint;

/** status values for controllers.
 * <ul>
 * <li> CTRL_ERROR - an error (such as timeout) occurred
 * <li> CTRL_ACTIVE - the controller is still executing the last command
 * <li> CTRL_DONE - the controller has finished the last command.
 * </ul>
 */
enum d2kCtrlStatus { CTRL_ERROR = -1, CTRL_ACTIVE = 0, CTRL_DONE = 1 };

/** a controller for a single joint.  This class is used by the
 * jointControllerClass. */
class singleJointController : public synObject {
 public:
  /** the current control mode.
   * <ul>
   * <li> DISABLED - not supplying torque commands
   * <li> POSITION - PID control
   * <li> VELOCITY - PID on velocity
   * <li> FORCE - exerting constant force
   * <li> ACCEL - constant acceleration to a desired velocity
   * <li> TRAJECTORY - linear with parabolic blends
   * <li> COORDINATED - coordinating motion with another joint [not tested]
   * <li> VELOCITY_SYNC - synchronizing velocity to another joint [not tested]
   * </ul>
   */
  enum motionMode { DISABLED, POSITION, VELOCITY, FORCE, ACCEL,
		    TRAJECTORY, COORDINATED, VELOCITY_SYNC };
 protected:
  motionMode mode;  

 public:
  /// the joint being controlled
  joint *jt;
  
  /// which dimension of the joint is being controlled
  int jdim;

  /// the index of this controller in the jointController's list
  int idx;

  /// the last time computeTorqueCommand was called
  double lastTime;
  
  //##############################
  // position & velocity control
  //##############################
  /// @name position & velocity mode gains & variables
  //@{

  /// proportional gain
  double kp;

  /// velocity gain
  double kv;

  /// integral gain
  double ki;   

  /// desired position
  double p;

  /// desired velocity
  double v;         

  /// integral gain for velocity commands
  double kvi;          

  /// integral of error
  double errorI;       

  /// position or velocity error threshold
  double thresh;       

  /// last position; used for smoothing velocity
  double lastPos;      

  /// filtered velocity
  double vfilt;        

  //@}

  //##############################
  // trajectory control
  //##############################

  /// @name trajectory mode gains & variables
  //@{

  /// acceleration gain for trajectory following
  double kat;

  /// velocity gain for trajectory following
  double kvt;     

  /// desired accel for trajectory    (magnitude)
  double maxAcc;       

  /// commanded acc (signed)
  double acc;          

  /// fraction completed
  double completed;    

  /// predicted time to complete trajectory
  double tt;           

  /// goal position
  double goalP;        

  /// starting position
  double startP;       

  /// starting velocity
  double startV;       

  /// starting time
  double startT;       

  /// max time for motion
  double timeout;      

  /// switch from accel to decel
  double accEndT;      

  /// switch from accel to decel
  double decBeginT;    

  //@}

  /// 1 = done, 0 = still going, -1 = timed out
  d2kCtrlStatus status;   

  /// the master joint for coordinated motion
  singleJointController *master;

  MAKE_COVER_FUNCTIONS(singleJointController);
  DECLARE_PARENT_CLASS(synObject);

  /// constructor
  singleJointController(void);

  /// sets the joint to be controlled
  int init(joint *jt);

  /** sets the motion mode.  newMaster is the master to use for
   * coordinated motion */
  int setMode(motionMode newMode, singleJointController *newMaster = NULL);

  /** resets internal state (e.g. error integral) */
  int reset(void);

  /// returns the current mode
  motionMode getMode(void) const { return mode; }

  /** computes a torque command. t is the current time, and dt is 
   * the time since last update */
  double computeTorqueCommand(double t, double dt);

  /// calls computeTorqueCommand; uses the same gains.
  double computeAccelerationCommand(double t, double dt);

  ////////////////////////////////////////
  // functions for commanding joints
  ////////////////////////////////////////

  /// tries to hold current joint value using PID control
  int holdPosition(void);

  /** tries to accelerate to new velocity, with the indicated acceleration.
   * accMagnitude < 0 indicates that maxAcc should be used. */
  int accelerateToVelocity(double newV, double accMagnitude = -1);

  /// exerts constant force/torque
  int setForceCommand(double f);

  /// PID control for position
  int setPositionCommand(double p, double Timeout);

  /// PID control for velocity
  int setVelocityCommand(double v);

  /** follows a linear trajectory w/ parabolic blends, moving at
   * the indicated maximum speed */
  int followTrajectory(double goalPosition, double maxVelocity,
		       double timeout);


  /** follows a linear trajectory w/ parabolic blends, aiming to
   * complete the motion at the indicated time */
  int followTimedTrajectory(double goalPosition, double time,
			    double timeout);

  /** [not tested] moves to the indicated position, trying to keep 
   * percent of path complete the same as that of the master controller. */
  int coordinatedMove(double goalPosition, 
		      singleJointController *master,
		      double timeout);

  /// reads gains from a file descriptor
  int readGains(FILE *fp);

  /// writes gains to a file descriptor
  int writeGains(FILE *fp);
};

/** A controller allowing different control modes for each joint.  
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li>char gainFilename[] - optionally specifies file containing gains for
 * each of the robot's joints.
 * </ul>
 * <p>
 * The file format for the gain file consists of a number of identical entries,
 * one for each of the robot's joints.  The order of the entries is the
 * same as the order of the corresponding joints in the configuration's
 * mechanism.  Each entry must contain the following floating-point values 
 * specified in the order below:<br>
 * kp, kv, ki, kvi, thresh, kat, kvt, maxAcc
 * <br>
 * See the <a href="singleJointController.html">singleJointController</a>
 * class for descriptions of these variables.  
 * <p>
 * Also see <a href="controller.html">controller</a> class for other 
 * file variables.
 */
class jointController : public controller {
 public:
  /** current status.  Computed from singleJointControllers. */
  d2kCtrlStatus status;

  /** list of singleJointControllers, one for each of the robot's joint
   * DOFs */
  ptrList controllers;

  /// name of file containing gain information, if any
  char gainFile[200];

  /// mapping from joint to controller
  singleJointController **jointToCtrl;

  /// current simulation time
  double currentTime;

  MAKE_COVER_FUNCTIONS(jointController);
  DECLARE_PARENT_CLASS(controller);

  /// constructor
  jointController(void);

  virtual int readParams(paramParser *p);
  virtual int init(ptrList *cfgs);
  virtual int cleanup(void);

  virtual int computeTorqueCommand(double currentTime,
				   int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);
  virtual int reset(void);

  /// reads gains for all singleJointControllers from a file
  int readGains(FILE *fp);

  /// writes gains for all singleJointControllers to a file
  int writeGains(FILE *fp);

  /// returns the i'th singleJointController
  singleJointController *ctrl(int i) { 
    return (singleJointController *)(controllers.list[i]);
  }

  /// returns the singleJointController for the corresponding joint
  singleJointController *ctrl(joint *jt) {
    return jointToCtrl[jt->offset - mech->offset];
  }
};

#endif /* INCjointController_h */
