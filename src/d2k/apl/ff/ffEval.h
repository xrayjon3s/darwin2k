#ifndef INCffEval_h
#define INCffEval_h

#include <pathEvaluator.h>

class ffController;

class ffEvaluator : public pathEvaluator {
public:
  ffController *ffc;
  double initTime;
  int numKinematicPaths;
  int useLock;

  ffEvaluator(void);
  ~ffEvaluator(void);

  MAKE_COVER_FUNCTIONS(ffEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  ////////////////////////////////////////
  // methods inheritied from pathEvaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentInit(void);
  virtual int init(configuration *Cfg);
  virtual int evaluateConfiguration(void);
};

#endif /* INCffEval_h */
