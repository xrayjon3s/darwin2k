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
//   $Id: pidController.h,v 1.13 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: pidController.h,v $
//   Revision 1.13  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++*/

#ifndef INCpidController_h
#define INCpidController_h

#ifdef D2K_INTERNAL
#include <controller.h>
#else
#include <darwin2k/controller.h>
#endif

/** a controller for doing joint-space PID control.  Users may also want
 * to check out the jointController, which is much more flexible than
 * the pidController.  The pidController doesn't usefully read gains
 * from files, so an d2kSimulator or d2kComponent (or other user-supplied
 * code) must set the gains to get any useful behavior out of the
 * controller.  The controller has different sets of gains for
 * computing torque and acceleration commands.
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li>double kp = 20;
 * <li>double kd = 8.94;
 * <li>double ki = 0.2;
 * </ul>
 * Also see <a href="controller.html">controller</a> class for other
 * parameters.
 */
class pidController : public controller {
 public:
  /// position gain for acceleration commands
  vector akp;

  /// derivative gain for acceleration commands
  vector akd;

  /// integral gain for acceleration commands
  vector aki;

  /// position gain for joint torque/force commands
  vector kp;

  /// derivative gain for joint torque/force commands
  vector kd;

  /// integral gain for joint torque/force commands
  vector ki;

  /// vector of position setpoints
  vector pos;

  /// vector of velocity setpoints. Defaults to 0.
  vector vel;

  /// position and velocity errors, and the time integral of the position error
  vector e, edot, esum;
  int size;
  int alwaysUpdate;
  double lastError;
  double lastTime;  ///< time of the last command, or -1 before the first

  MAKE_COVER_FUNCTIONS(pidController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from d2kComponent
  virtual int readParams(paramParser *p);

  // inherited from controller
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int computeTorqueCommand(double currentTime, int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);

  /// sets the gains for acceleration commands for all DOFs
  virtual int setAccelerationGains(double kp, double kd, double ki);

  /** sets the gains for torque commands for all DOFs
   * the derivative and integral gains are set to 2*sqrt(kp)
   * and kp/100, respectively
   */
  virtual int setTorqueGains(double kp, double kd, double ki);

  /** sets the gains for acceleration commands for all DOFs
   * the derivative and integral gains are set to 2*sqrt(kp)
   * and kp/100, respectively
   */
  virtual int setAccelerationGains(double kp);

  /// sets the gains for acceleration commands for all DOFs
  virtual int setTorqueGains(double kp);

  /** sets the gains for acceleration commands for a specific DOF.
   * the derivative and integral gains are set to 2*sqrt(kp)
   * and kp/100, respectively
   */
  virtual int setAccelerationGains(int i, double kp);

  /** sets the gains for torque commands for a specific DOF
   * the derivative and integral gains are set to 2*sqrt(kp)
   * and kp/100, respectively
   */
  virtual int setTorqueGains(int i, double kp);

 protected:
  /// adds the current error, times the time since the last command, to esum
  void integrateError(double currentTime);
};

#endif /* INCpidController_h */
