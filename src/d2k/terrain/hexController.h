#ifndef INChexController_h
#define INChexController_h

class ffController;
class relativePath;
class hexapodBase;

class hexController : public evComponent {
public:
  MAKE_COVER_FUNCTIONS(hexController);
  DECLARE_PARENT_CLASS(evComponent);
  
  hexapodBase *base;
  ffController *ffc;
  relativePath *paths[6];
  int cycleComplete;
  int moveToNext;
  int reachedInitialPose;
  
  double stride;
  double bodyHeight, stepHeight, stepWidth;
  double vel, acc;
  double omega, omegaDot;
  double tol, vtol;
  double angleTol;
  double baseLength, baseWidth;
  double KImultiplier;

  hexController(void);
  
  // inherited from evComponent
  virtual int init(configuration *cfg);
  virtual int readParams(paramParser *parser);
  virtual int evInit(evaluator *Ev);
  virtual int setVariables(const ptrList *taskParams);

  virtual int update(void);
};

#endif /* INChexController_h */

