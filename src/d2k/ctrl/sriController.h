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

#ifndef INCsriController_h
#define INCsriController_h

#ifdef D2K_INTERNAL
# include <controller.h>
#else
# include <darwin2k/controller.h>
#endif

class sriController : public controller {
public:
  typedef enum { FIND_BASE_POSE, FIND_MECH_POSE, NORMAL, 
  } sriControllerMode;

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

  // SRI parameters
  double lastOmega;            // previous manipulability measure
  double mu;                   // ratio for detecting singularity
  double lambda0;              // weight for identity matrix in SRI
  int singularCount;

  // joint limit avoidance/redundancy optimization vars
  double ignoreLimitThresh;    // max abs(limitG) to ignore
  double gradientStepSize;     // size of step to take in gradient direction
  int doGradientDescent;

  // variables for determining progress
  double minRate;
  double *lastCompletion;
  triple *lastPos;
  quaternion *lastQ;
  vector *lastVelCmd;
  double lastTime;
  int reachedFirst;
  int lastNumEndPts;

  // misc stuff
  sriControllerMode mode;

  // constructor
  MAKE_COVER_FUNCTIONS(sriController);
  DECLARE_PARENT_CLASS(controller);


  sriController(void);
  ~sriController(void);

  // inherited from evComponent
  virtual int init(configuration *cfg);
  virtual int readParams(paramParser *parser);
  virtual int setVariables(const ptrList *taskParams);

  // inherited from controller
  virtual int updateEveryStep(void) { return 0; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double currentTime,
				   double dt);
  virtual int computeAccelerationCommand(configuration *cfg, 
					 double currentTime, double dt);
  virtual int madeProgress(double currentTime);
  virtual int commandUsesDt(void) { return 1; }

  // new methods for sriController
  void setMode(sriControllerMode m);
  void composeProjectionMatrix(void);
};


#endif /* INCsriController_h */
