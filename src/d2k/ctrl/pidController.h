#ifndef INCpidController_h
#define INCpidController_h

#include <controller.h>

class pidController : public controller {
public:
  vector akp, akd, aki;        // gains for acceleration
  vector kp, kd, ki;           // gains for torque
  vector pos;
  vector vel;
  vector e, edot, esum;
  int size;
  double lastError;

  // constructor
  MAKE_COVER_FUNCTIONS(pidController);
  DECLARE_PARENT_CLASS(controller);

  // inherited from evComponent
  virtual int readParams(paramParser *p);

  // inherited from controller
  virtual int init(configuration *cfg);
  virtual int updateEveryStep(void) { return 1; }
  virtual int requiresState(void) { return 0; }
  virtual int computeTorqueCommand(configuration *cfg, double dt);
  virtual int computeAccelerationCommand(configuration *cfg, double dt);
  virtual int madeProgress(double currentTime);

  // new for pidController
  virtual int setAccelerationGains(double kp, double kd, double ki);
  virtual int setTorqueGains(double kp, double kd, double ki);
  virtual int setAccelerationGains(double kp);
  virtual int setTorqueGains(double kp);
  virtual int setAccelerationGains(int i, double kp);
  virtual int setTorqueGains(int i, double kp);
};


#endif /* INCpidController_h */
