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

#ifndef INCsimControl_h
#define INCsimControl_h

class DEsolver;

class simController {
public:
  typedef enum { FIND_BASE_POSE, FIND_MECH_POSE, NORMAL, 
  } controllerMode;
  
  // stuff to simulate
  configuration *cfg;          // configuration to simulate
  DEsolver *solver;

  // matrices and vectors used repeatedly
  vector limitGradient;        // gradient of joint limit function
  vector *cfgState;            // state of mechanism
  vector dx;                   // cartesian motion vector
  vector cost;        
  vector maxVel;
  vector acc;

  matrix nullSpace;            // nullspace of cfg's jacobian
  matrix nullSpaceInv;         // pseudoinverse of nullspace
  matrix P;                    // projection matrix--projects onto nullspace
  matrix *dirP;                // projection matrix--removes unwanted
                               // components from jacobian & commands

  // SRI parameters
  double lastOmega;            // previous manipulability measure
  double mu;                   // ratio for detecting singularity
  double lambda0;              // weight for identity matrix in SRI
  int singularCount;

  // joint limit avoidance/redundancy optimization vars
  double ignoreLimitThresh;    // max abs(limitG) to ignore
  double gradientStepSize;     // size of step to take in gradient direction

  // adaptive stepsize variables
  double maxError;                // max error to tolerate
  double maxDt;                   // max step size to take
  double stepsize;                // current step size
  double lastStepsize;            // size of last step taken
  double currentTime;

  // variables for determining progress
  double minRate;
  int madeProgress;
  int *lastTargetPt;
  triple *lastPos;
  quaternion *lastQ;
  vector *lastVelCmd;
  double lastTime;

  // misc stuff
  controllerMode mode;
  double travelVel;

  // state for paths
  triple *lastTipOmega;
  triple *lastTipVel;


  // constructor
  simController(configuration *cfg = NULL);           
  ~simController(void);

  void init(void);
  void setMode(controllerMode m);

  // simulating
  void simStep(double dt, vector &endPointVector, int updatePose = 1);
  double stepForward(double totalDt, int useDynamicSimulation = 0);
  double stepForwardWithDynamics(double totalDt);
  int checkProgress(void);
  void composeProjectionMatrix(void);
  void computeConstantCommand(vector &startJoints, vector &endJoints, 
			      vector &jointCmd, vector &baseCmd,
			      double *goalState, int &nsteps, double dt);
  int moveToState(vector &baseCmd, vector &jointCmds, int &nsteps,
		  double dt);
  int moveToState(ptrList *cmds, vector &jointCmds, double &actualDt);

private:
  void savePathSpeeds(void);
  void restorePathSpeeds(void);
};

#endif /* INCsimControl_h */
