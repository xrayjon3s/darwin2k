#ifndef INCcontroller_h
#define INCcontroller_h

#include <mathClasses.h>
#include <evComponent.h>

class configuration;
class ptrList;

class controller : public evComponent {
protected:
  controller(void);
  double _maxDt;

public:
  vector accCmd;
  vector Tcmd;

  MAKE_ABSTRACT_COVER_FUNCTIONS(controller);
  DECLARE_PARENT_CLASS(evComponent);

  ~controller(void);

  virtual double maxDt(void) { return _maxDt; }
  virtual int requiresState(void) = 0;
  virtual int init(configuration *Cfg);
  virtual int readParams(paramParser *parser);

  // compute a torque command T for cfg.  return value indicates
  // whether DEsolver should compute acceleration (yes if 1).
  // if acceleration is computed here, return 0 and store torque & acc 
  // commands into Tcmd & accCmd.  o/w, return 1 and DE solver will 
  // compute acc
  virtual int computeTorqueCommand(configuration *cfg, double dt) = 0;
  virtual int computeAccelerationCommand(configuration *cfg, double dt) = 0;
  virtual int updateEveryStep(void) = 0;

  virtual vector *allocState(void) { return NULL; }
  virtual void saveState(vector &state) {}
  virtual void setState(vector &state) {}
  virtual int madeProgress(double currentTime) = 0;
};


#endif /* INCcontroller_h */



