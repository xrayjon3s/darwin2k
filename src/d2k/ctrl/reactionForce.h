#ifndef INCreactionForce_h
#define INCreactionForce_h

#include <evComponent.h>
#include <configuration.h>
#include <path.h>

//////////////////////////////////////////////////////////////////////
//
// reactionForceCalculator - computes reaction forces cause by one
//   tool, applied to another
//
//////////////////////////////////////////////////////////////////////
class reactionForceCalculator : public evComponent {
public:
  int endPtNum1, endPtNum2;
  endPointRec *apply, *react;
  genericPath *p;
  const char *pathLabel;

  MAKE_COVER_FUNCTIONS(reactionForceCalculator);
  DECLARE_PARENT_CLASS(evComponent);

  reactionForceCalculator(void) { 
    endPtNum1 = endPtNum2 = -1;
    apply = react = NULL; 
    p = NULL;
    pathLabel = NULL;
  }

  ~reactionForceCalculator(void) {
    if (pathLabel) delete [] pathLabel;
  }

  // inherited from evComponent
  virtual int readParams(paramParser *parser);
  virtual int evInit(evaluator *ev);
  virtual int init(configuration *cfg);
  virtual int update(void);
};




#endif /* INCreactionForce_h */
