#ifndef INCroverController_h
#define INCroverController_h

#include <controller.h>

class wheelModule;

class roverController : public controller {
public:
  enum { STOP = 0, DRIVE, TURN, ROTATE, SEEK_GOAL };

  ptrList wheels;
  vector lastCmd;
  vector lastVel;
  vector error;
  vector wheelCmdVel;
  double mass;
  double accMax;
  double kHeading;
  double ka, kv, ks, tc;
  double ka0, kv0, ks0;
  double g, mu;   // nominal values
  int commandMode;
  double speed;   // +ve = forward, -ve = back
  double radius;  // +ve = left, -ve = right
  triple goal;

  // constructor
  MAKE_COVER_FUNCTIONS(roverController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from evComponent
  virtual int readParams(paramParser *p);
  virtual int setVariables(const ptrList *taskParams);

  // inherited from controller
  virtual int init(configuration *cfg);
  virtual int updateEveryStep(void) { return 1; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double dt);
  virtual int computeAccelerationCommand(configuration *cfg, double dt);
  virtual int madeProgress(double currentTime);

  // new for roverController
  virtual int computeVelocityCommand(void);

  wheelModule *getWheel(int i) { return (wheelModule *)(wheels.list[i]); }
};


#endif /* INCroverController_h */
