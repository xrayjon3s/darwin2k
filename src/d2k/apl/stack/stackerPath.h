#ifndef INCstackPath_h
#define INCstackPath_h

#include <path.h>

class stackerPath : public path {
public:
  int usingGantry;
  double armCost;
  
  MAKE_COVER_FUNCTIONS(stackerPath);

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int init(configuration *Cfg);
  virtual int evInit(evaluator *ev);
  virtual int readParams(paramParser *parser);
  virtual int setVariables(const ptrList *taskParams);

  ////////////////////////////////////////
  // functions from path
  ////////////////////////////////////////
  virtual void getPoint(int i, triple &pos, quaternion &q);

  ////////////////////////////////////////
  // new methods for stackerPath
  ////////////////////////////////////////

  // returns 1 if moving towards next bin/goal approach point
  int movingToNextBin(void);
};

#endif /* INCstackPath_h */
