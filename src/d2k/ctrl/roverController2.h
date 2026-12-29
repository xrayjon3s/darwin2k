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
//   $Id: roverController2.h,v 1.4 2002/03/14 23:08:51 xrayjones Exp $
//
// Change history:
//   $Log: roverController2.h,v $
//   Revision 1.4  2002/03/14 23:08:51  xrayjones
//   Working on controller
//
//   Revision 1.3  2002/03/14 17:14:02  xrayjones
//   Misc stuff
//
//   Revision 1.2  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.1  2001/12/13 18:18:58  xrayjones
//   Adding roverController2 class
//
//
//######################################################################

#ifndef INCroverController2_h
#define INCroverController2_h

#ifdef D2K_INTERNAL
#include <jointController.h>
#include <locomotion.h>
#else
#include <darwin2k/jointController.h>
#include <darwin2k/locomotion.h>
#endif

/** generic controller for rovers with steering joints or skid steering.
 *  Note: assumes the base's X is to the right, Y is forward, and Z is up.
 *  Use the 'origin' p-file variable to set the desired origin of the base
 *  link.  (Turns are performed relative to the origin.)
 */
class roverController2 : public jointController {
 public:
  enum commandMode {
    HOLD,
    TURN_IN_PLACE,
    CRAB,
    ACKERMANN,
    ROTATE_ABOUT_POINT,
    DRIVE
  };

  std::vector<module *> wheels;

  std::vector<joint *> steeringJts;
  std::vector<joint *> driveJts;

  std::vector<singleJointController *> steeringCtrl;
  std::vector<singleJointController *> driveCtrl;

  // kinematic info
  std::vector<double> steerAngle;
  std::vector<double> steerVel;
  std::vector<double> driveVel;
  std::vector<double> driveDist;

  std::vector<double> driveSign;
  double *turningSign;
  std::vector<double> inPlaceAngle;
  std::vector<double> inPlaceSign;
  std::vector<double> steeringSign;
  std::vector<triple> jdisp;
  double turningAngleToDist;

  double distToAngle;
  double angleToDist;
  triple origin;

  // current command data
  commandMode cmd;
  int cmdState;
  d2kCtrlStatus cmdStatus;

  double timeout;
  double cmdDriveDist;
  double cmdDriveVel;
  double cmdDriveAngle;
  double rotationX, rotationY;
  double steeringVel;

  // gains
  double steeringKp, steeringKv, steeringKi;
  double steeringKat, steeringKvt, steeringKvi;
  double steeringThresh, steeringMaxAcc;  // note: steeringThresh is position

  double driveKp, driveKv, driveKi;
  double driveKat, driveKvt, driveKvi;
  double driveThresh, driveMaxAcc;  // note: driveThresh is vel, not pos

  //##############################
  // methods
  //##############################
  MAKE_COVER_FUNCTIONS(roverController2);
  DECLARE_PARENT_CLASS(jointController);

  roverController2(void);

  //##############################
  // inherited from d2kComponent
  //##############################
  virtual int readParams(paramParser *p);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int cleanup(void);

  virtual int computeTorqueCommand(double currentTime, int &computedAcc);

  //##############################
  // new methods
  //##############################
  virtual int abort(void);
  virtual int drive(double distance, double vel = 0.3);
  virtual int crab(double angle, double distance, double vel = 0.3);
  virtual int ackermann(double radius, double distance, double vel = 0.3);
  virtual int turnInPlace(double heading, double vel = 0.3);
  virtual int rotateAboutPoint(double cx, double cy, double vel = 0.3);
  virtual void getBodyVelocity(triple &vel, triple &omega);

  wheelModule *getWheel(int i) { return (wheelModule *)wheels[i]; }
  const wheelModule *getWheel(int i) const { return (wheelModule *)wheels[i]; }

 protected:
  virtual d2kCtrlStatus waitForSteering(void);
  virtual d2kCtrlStatus waitForDrive(void);
  virtual d2kCtrlStatus waitForAccel(void);
  virtual d2kCtrlStatus waitForBraking(void);

  virtual d2kCtrlStatus doDrive(void);
  virtual d2kCtrlStatus doAckermann(void);
  virtual d2kCtrlStatus doTurnInPlace(void);
  virtual d2kCtrlStatus doRotateAboutPoint(void);

  int findJoints(void);
};

class roverSequencer : public d2kComponent {
 public:
  MAKE_COVER_FUNCTIONS(roverSequencer);
  DECLARE_PARENT_CLASS(d2kComponent);

  std::vector<char *> cmds;
  roverController2 *ctrl;
  const char *controllerLabel;
  int currentCmd;
  d2kCtrlStatus status;

  roverSequencer(void);
  ~roverSequencer(void);

  //##############################
  // inherited from d2kComponent
  //##############################
  virtual int readParams(paramParser *p);
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int cleanup(void);
  virtual int simInit(d2kSimulator *sim);
  virtual int update(int &violated);

  const char *getCmd(int i) { return cmds[i]; }
  int numCmds(void) { return isize(cmds); }
  d2kCtrlStatus doCommand(int which);
  void clearCommands(void) { cmds.clear(); }
};

#endif /* INCroverController2_h */
