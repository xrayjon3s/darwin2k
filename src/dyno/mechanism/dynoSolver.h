//////////////////////////////////////////////////////////////////////
//
// Dyno - dynamic simulation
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

#ifndef INCsolver_hxx
#define INCsolver_hxx

class paramParser;

class dynoController : public synObject {
protected:
  double _maxDt;

public:
  mechanism *mech;
  vector Tcmd;
  vector accCmd;

  MAKE_COVER_FUNCTIONS(dynoController);
  DECLARE_PARENT_CLASS(synObject);

  ~controller(void);

  virtual double maxDt(void) { return _maxDt; }
  virtual int requiresState(void) = 0;
  virtual int init(mechanism *Mech);
  virtual int readParams(paramParser *parser);
  
  virtual int computeTorqueCommand(double currentTime, double dt) = 0;
  virtual int computeAccelerationCommand(double currentTime, double dt) = 0;
  virtual int updateEveryStep(void) = 0;
  virtual int commandUsesDt(void) { return 0; }

  virtual vector *allocState(void) { return NULL; }
  virtual void saveState(vector &state) {}
  virtual void setState(vector &state) {}
};

class DEsolver : public synObject {
protected: 
  DEsolver(void) {
    currentTime = 0;
    stateSize = 0;
    tol = 3e-3;
    maxDt = 0.03;
    lastDt = 0.003;
    minDt = 0.001;
    useDynamics = 0;
    ctrl = NULL;
    controllerState = NULL;
    newState = stateDot = origState = tempState = NULL;
    lastControllerUpdate = -1;
    currentTime = 0;
    numDynamicSteps = 0;
    numTotalSteps = 0;
    numControllerCmds = 0;
    controllerLabel = NULL;
    ignoreViolations = 0;
    useOldDeriv = 0;
  }

public:
  vector *newState;
  vector *origState;
  vector *tempState;
  vector *stateDot;
  vector *controllerState;
  vector errorVec1, errorVec2;
  int useOldDeriv;
  int computeCommand;
  int computeAcc;
  int useDynamics;
  int stateSize;
  int madeProgress;
  int numDynamicSteps;
  int numTotalSteps;
  int numControllerCmds;
  int maxSteps;
  int ignoreViolations;
  controller *ctrl;
  const char *controllerLabel;
  double tol;
  double lastDt;
  double maxDt;
  double minDt;
  double lastControllerUpdate;
  double currentTime;

  MAKE_ABSTRACT_COVER_FUNCTIONS(DEsolver);
  DECLARE_PARENT_CLASS(evComponent);

  virtual ~DEsolver(void) {
    if (stateSize) {
      delete newState;
      delete stateDot;
      delete origState;
      delete tempState;
    }
    if (controllerState) delete controllerState;
  }

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int init(configuration *Cfg);
  virtual int evInit(evaluator *Ev);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  ////////////////////////////////////////
  // new functions for DEsolver
  ////////////////////////////////////////
  virtual void setController(controller *ctrl);
  virtual int reset(void) {
    currentTime = 0;
    lastControllerUpdate = -1;
    return 0;
  }
  virtual int setState(vector &NewState, int &violated);

  // note: expects current state in origState, puts new state in newState
  virtual int stepForward(double &dt, int &restart, int &violated) = 0;

  virtual int order(void) = 0;
  virtual double adaptiveStep(double dt);
  virtual double findLegalTimeStep(double tooBigDt, int &violated);

  int getControllerCommand(double dt);
  int computeDerivative(double *state, double *deriv, double dt, 
			int &appliedImpulse);

  void printNumSteps(FILE *fp) {
    fprintf(fp, "%s statistics:\n", className());
    fprintf(fp, "totalSteps:         %d\n", numTotalSteps);
    fprintf(fp, "dynamicSteps:       %d (%3.1f %%)\n", numDynamicSteps,
	    (100.0*numDynamicSteps)/numTotalSteps);
    fprintf(fp, "controllerCommands: %d (%3.1f %%)\n", numControllerCmds,
	    (100.0*numControllerCmds)/numTotalSteps);
  }
};

class midpoint : public DEsolver {
public:
  MAKE_COVER_FUNCTIONS(midpoint);
  DECLARE_PARENT_CLASS(DEsolver);

  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) { return 2; }
};

class euler : public DEsolver {
public:
  MAKE_COVER_FUNCTIONS(euler);
  DECLARE_PARENT_CLASS(DEsolver);

  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) { return 1; }
};

class rungeKutta4 : public DEsolver {
public:
  vector k1, k2, k3, k4, k1save;

  MAKE_COVER_FUNCTIONS(rungeKutta4);
  DECLARE_PARENT_CLASS(DEsolver);

  ////////////////////////////////////////	
  // functions from evComponent
  ////////////////////////////////////////	
  virtual int init(configuration *Cfg);

  ////////////////////////////////////////	
  // functions from DEsolver
  ////////////////////////////////////////	
  virtual int stepForward(double &dt, int &restart, int &violated);
  virtual int order(void) { return 4; }
};

#endif /* INCsolver_hxx */
