#ifndef INCsolver_hxx
#define INCsolver_hxx

class controller;
class paramParser;

class DEsolver : public evComponent {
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
    endPts1 = endPts2 = NULL;
    lastControllerUpdate = -1;
    currentTime = 0;
    numDynamicSteps = 0;
    numTotalSteps = 0;
    numControllerCmds = 0;
    controllerLabel = NULL;
  }

public:
  vector *newState;
  vector *origState;
  vector *tempState;
  vector *stateDot;
  vector *controllerState;
  triple *endPts1, *endPts2;
  int computeCommand;
  int computeAcc;
  int useDynamics;
  int stateSize;
  int madeProgress;
  int numDynamicSteps;
  int numTotalSteps;
  int numControllerCmds;
  int maxSteps;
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
      delete [] endPts1;
      delete [] endPts2;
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

  // note: expects current state in origState, puts new state in newState
  virtual int stepForward(double &dt, int &restart) = 0;

  virtual int order(void) = 0;
  virtual double adaptiveStep(double dt);
  virtual double findLegalTimeStep(double tooBigDt);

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

  virtual int stepForward(double &dt, int &restart);
  virtual int order(void) { return 2; }
};

class euler : public DEsolver {
public:
  MAKE_COVER_FUNCTIONS(euler);
  DECLARE_PARENT_CLASS(DEsolver);

  virtual int stepForward(double &dt, int &restart);
  virtual int order(void) { return 1; }
};

class rungeKutta4 : public DEsolver {
public:
  vector *k1, *k2, *k3, *k4;

  MAKE_COVER_FUNCTIONS(rungeKutta4);
  DECLARE_PARENT_CLASS(DEsolver);

  rungeKutta4(void) { k1 = k2 = k3 = k4 = NULL; }

  ////////////////////////////////////////	
  // functions from evComponent
  ////////////////////////////////////////	
  virtual int init(configuration *Cfg);
  virtual int cleanup(void);

  ////////////////////////////////////////	
  // functions from DEsolver
  ////////////////////////////////////////	
  virtual int stepForward(double &dt, int &restart);
  virtual int order(void) { return 4; }
};

#endif /* INCsolver_hxx */
