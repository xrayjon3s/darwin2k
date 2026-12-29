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
//   $Id: roverController.h,v 1.15 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: roverController.h,v $
//   Revision 1.15  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.14  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCroverController_h
#define INCroverController_h

#ifdef D2K_INTERNAL
#include <jointController.h>
#else
#include <darwin2k/jointController.h>
#endif

/*MAKEDOC++ */

class wheelModule;

/** A controller for wheeled rovers.  The roverController class implements a
 * simple algorithm for skid-steered control of the drive actuators for
 * wheeled rovers.  Several different control modes are available:
 * straight-line, open loop driving; drive-to-location, turn-in-place, and
 * driving along arcs.  The roverController uses the capabilities of the
 * jointController, from which it is derived, to compute joint torque
 * commands for joints connected to wheelModules; all other joint torque
 * commands are zero.  The gains for the singleJointControllers are set
 * to ka, kv, ks, kvt, and kvi, respectively, multiplied by the radius
 * of the wheel being controlled.  This allows control gains for the
 * roverController to be specified in terms of linear velocity and
 * acceleration, regardless of wheel radius.
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li>double accMax <em>required</em>
 * <li>double ka <em>required</em>
 * <li>double kv <em>required</em>
 * <li>double kvt <em>required</em>
 * <li>double kvi = kv*0.1;
 * <li>enum commandMode { STOP, DRIVE, TURN, ROTATE, SEEK_GOAL } = STOP;
 * <li>double speed = 0;
 * <li>double radius = 0;
 * <li>double kHeading = 20;
 * <li>double goalX = 0;
 * <li>double goalY = 5;
 * <li>int useMassProportionalGains = 0;
 * </ul>
 * Also see <a href="jointController.html">jointController</a> class for other
 * parameters.
 */
class roverController : public jointController {
 public:
  /** enumerated type for roverController drive modes.
   * <ul>
   * <li> STOP - decelerate and then hold all wheels at current position.
   * <li> DRIVE - straight-line, open-loop driving at constant speed
   * <li> TURN - arc turn of specified radius
   * <li> ROTATE - turn in place
   * <li> SEEK_GOAL - drive to a specified location
   */

  enum driveMode { STOP = 0, DRIVE, TURN, ROTATE, SEEK_GOAL };

  std::vector<toolModule *> wheels;
  vector lastCmd;
  vector lastVel;
  vector error;
  vector wheelCmdVel;
  double mass;

  /// linear acceleration to use while driving
  double accMax;

  /// controller gain for computing corrections to reduce heading error
  double kHeading;

  /// linear acceleration gain.
  double ka;

  /// gain for velocity error term
  double kv;

  /// gain for velocity (i.e. additional torque proportional to goal velocity)
  double kvt;

  /// integral gain for accumulated velocity error
  double kvi;

  /// indicates whether gains should be multiplied by rover mass
  int useMassProportionalGains;

  /** a time constant used for computing acceleration during kinematic
   * simulation */
  double tc;

  /// the current mode of the controller
  int commandMode;

  /// the commanded driving speed;  positive = forward, negative = back
  double speed;

  /// turning radius, when in TURN mode;  positive = left, negative = right
  double radius;

  /// goal location for SEEK_GOAL mode
  triple goal;

  MAKE_COVER_FUNCTIONS(roverController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from d2kComponent
  virtual int readParams(paramParser *p);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  virtual int init(std::vector<configuration *> *cfgs);
  virtual int computeTorqueCommand(double currentTime, int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);
  virtual int reset(void);

  /// computes velocity commands for all wheels based on the current mode
  virtual int computeVelocityCommand(void);

  /// returns the i'th wheel
  wheelModule *getWheel(int i) { return (wheelModule *)(wheels[i]); }
};

#endif /* INCroverController_h */
