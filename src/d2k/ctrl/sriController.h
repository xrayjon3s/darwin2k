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

/*MAKEDOC++*/

#ifndef INCsriController_h
#define INCsriController_h

#ifdef D2K_INTERNAL
# include <controller.h>
#else
# include <darwin2k/controller.h>
#endif

/** a robot controller that uses the singularity robust inverse (SRI) of
 * the jacobian to follow cartesian-space trajectories.  This controller
 * is based on the original SRI formulation (see work by Nakamura or
 * by Kelmar & Khosla), with joint limit avoidance (see Leigois), and 
 * with several additions as described in the Darwin2K book (or thesis).
 */
class sriController : public controller {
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
  enum sriControllerMode { 
    FIND_BASE_POSE, FIND_MECH_POSE, NORMAL 
  };

  // matrices and vectors used repeatedly
  vector velCmd;
  vector limitGradient;        // gradient of joint limit function
  vector *cfgState;            // state of mechanism
  vector dx;                   // cartesian motion vector
  vector cost;        
  vector maxVel;

  matrix nullSpace;            // nullspace of cfg's jacobian
  matrix nullSpaceInv;         // pseudoinverse of nullspace
  matrix P;                    // projection matrix--projects onto nullspace
  matrix *dirP;                // projection matrix--removes unwanted
                               // components from jacobian & commands

  
  double lastOmega;            // previous manipulability measure

  /** ratio for detecting singularity
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to 
   * include this as a task parameter. 
   */
  double mu;                   
  
  /** weight for identity matrix in SRI
   * This variable's value must often be tuned for a specific configuration
   * and task.  When synthesizing configurations, it is a good idea to 
   * include this as a task parameter. 
   */
  double lambda0;              

  /// records the number of times the jacobian was singular
  int singularCount;

  /** threshold for joint limit avoidance.  Joint limit gradients
   * with magnitudes less than ignoreLimitThresh are ignored. */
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

  /// the minimum rate considered to be progress towards a goal
  double minRate;
  double *lastCompletion;
  triple *lastPos;
  quaternion *lastQ;
  vector *lastVelCmd;
  double lastTime;

  /// indicates whether the first points of all paths have been reached
  int reachedFirst;
  int lastNumEndPts;

  /// the current controller mode
  sriControllerMode mode;

  MAKE_COVER_FUNCTIONS(sriController);
  DECLARE_PARENT_CLASS(controller);


  /// constructor
  sriController(void);

  /// destructor
  ~sriController(void);

  virtual int init(configuration *cfg);
  /** reads sriController-specific parameters from a p-file parser.
   * The variables read from the p-file are: <ul>
   * <li> double mu;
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
   * <li> double lambda0;
   * <li> double ignoreLimitThresh;
   * <li> double gradientStepSize;
   * <li> double minRate;
   * <li> int doGradientDescent
   * </ul>
   * See the documentation for each of these members for their meanings.
   */
  virtual int setVariables(const ptrList *taskParams);

  // inherited from controller
  virtual int updateEveryStep(void) { return 0; }
  virtual int computeTorqueCommand(double currentTime,
				   int &computedAcc);
  virtual int computeAccelerationCommand(double currentTime);
  virtual int madeProgress(double currentTime);

  // new methods for sriController

  /// sets the current mode
  void setMode(sriControllerMode m);
  void composeProjectionMatrix(void);
};


#endif /* INCsriController_h */
