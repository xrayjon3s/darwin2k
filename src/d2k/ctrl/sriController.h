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
//   $Id: sriController.h,v 1.14 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: sriController.h,v $
//   Revision 1.14  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.13  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++*/

class jointController;

#ifndef INCsriController_h
#define INCsriController_h

#ifdef D2K_INTERNAL
#include <controller.h>
#else
#include <darwin2k/controller.h>
#endif

/** a robot controller that uses the singularity robust inverse (SRI) of
 * the jacobian to follow cartesian-space trajectories.  This controller
 * is based on the original SRI formulation (see work by Nakamura or
 * by Kelmar & Khosla), with joint limit avoidance (see Leigois), and
 * with several additions as described in the Darwin2K book (or thesis).
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li>double mu = 0.1;
 * <li>double minSingularValue = 0.05;
 * <li>double lambda0 = 0.0003;
 * <li>double ignoreLimitThresh = 0.1;
 * <li>double gradientStepSize = 0.001;
 * <li>double doGradientDescent = 1;
 * </ul>
 * Also see <a href="controller.html">controller</a> class for other
 * parameters.
 */
class sriController : public controller {
 protected:
 public:
  /** control modes for sriControllers.
   * <ul>
   * <li> FIND_BASE_POSE - only base DOFs are used, and the
   * base is allowed to move holonomically
   * <li> FIND_MECH_POSE - all DOFs are used, and the base
   * is allowed to move holonomically
   * <li> NORMAL - all DOFs are used, and the base's
   * non-holonomic constraints (if any) are observed
   * </ul>
   */
  enum sriControllerMode { FIND_BASE_POSE, FIND_MECH_POSE, NORMAL };

  /// @name Internal controller state
  //@{

  /// the computed joint velocity command
  vector velCmd;

  /** gradient of the configuration's joint limit function, used for
   * joint limit avoidance if a robot has kinematic redundancy */
  vector limitGradient;

  /// desired cartesian motion vector for all end effectors
  vector dx;

  /// cost vector for all DOFs
  vector cost;

  /// maximum velocity vector for all DOFs
  vector maxVel;

  /// nullspace of cfg's jacobian, used for joint limit avoidance
  matrix nullSpace;

  /// pseudoinverse of nullspace
  matrix nullSpaceInv;

  /// projection matrix; projects onto nullspace
  matrix P;

  /// projection matrix--removes unwanted components from jacobian & commands
  std::unique_ptr<matrix> dirP;

  /// manipulability measure at previous timestep
  double lastOmega;
  //@}

  /** ratio for detecting singularity
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to
   * include this as a task parameter.
   */
  double mu;

  /** commands are damped if the smallest singular value of the Jacobian is
   * below this, whatever it was before.  Its inverse is the largest ratio of
   * joint speed to end point speed.  0 turns this off.
   */
  double minSingularValue;

  /** weight for identity matrix in SRI
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to
   * include this as a task parameter.
   */
  double lambda0;

  /// records the number of times the jacobian was singular
  int singularCount;

  /** threshold for joint limit avoidance.  Joint limit gradients
   * with magnitudes less than ignoreLimitThresh are ignored.
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to
   * include this as a task parameter.
   */
  double ignoreLimitThresh;

  /** size of step to take in gradient direction.
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to
   * include this as a task parameter.
   */
  double gradientStepSize;

  /** determines whether joint limits are avoided using a gradient descent
   * method */
  int doGradientDescent;

  /** the label of the jointController (if any) to be used to compute
   * torque commands from velocity commands */
  const char *jointControllerName;

  /// the minimum rate considered to be progress towards a goal
  double minRate;
  std::vector<double> lastCompletion;
  std::vector<triple> lastPos;
  std::vector<quaternion> lastQ;
  std::vector<vector> lastVelCmd;
  double lastTime;

  /// indicates whether the first points of all paths have been reached
  int reachedFirst;

  /// indicates whether the last points of all paths have been reached
  int lastNumEndPts;

  /// the current controller mode
  sriControllerMode mode;

  /// the joint controller used to compute torque commands (if any)
  jointController *jtCtrl;

  MAKE_COVER_FUNCTIONS(sriController);
  DECLARE_PARENT_CLASS(controller);

  /// constructor
  sriController(void);

  /// destructor

  virtual int init(std::vector<configuration *> *Cfgs);
  /** reads sriController-specific parameters from a p-file parser.
   * The variables read from the p-file are: <ul>
   * <li> double mu;
   * <li> double minSingularValue;
   * <li> double lambda0;
   * <li> double ignoreLimitThresh;
   * <li> double gradientStepSize;
   * <li> double minRate;
   * <li> int doGradientDescent
   * </ul>
   * See the documentation for each of these members for their meanings.
   */
  virtual int readParams(paramParser *parser);

  /** reads sriController-specific variables from task parameters.
   * The variables used are: <ul>
   * <li> double mu;
   * <li> double minSingularValue;
   * <li> double lambda0;
   * <li> double ignoreLimitThresh;
   * <li> double gradientStepSize;
   * <li> double minRate;
   * <li> int doGradientDescent
   * </ul>
   * See the documentation for each of these members for their meanings.
   */
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  /** locates the jointController named by the variable jointControllerName,
   * if any, and stores it in jtCtrl */
  virtual int simInit(d2kSimulator *sim);

  // inherited from controller
  virtual int updateEveryStep(void) { return 0; }
  virtual int computeTorqueCommand(double currentTime, int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);

  // new methods for sriController

  /// sets the current mode
  void setMode(sriControllerMode m);
  void composeProjectionMatrix(void);
};

#endif /* INCsriController_h */
