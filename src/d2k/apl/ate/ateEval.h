//////////////////////////////////////////////////////////////////////
//
// Copyright (C) 2000 P. Chris Leger, JPL
//
//////////////////////////////////////////////////////////////////////

#ifndef INCateEval_h
#define INCateEval_h

#include <evaluator.h>

//////////////////////////////////////////////////////////////////////
//
// ateEvaluator
//
// expects to find the following evComponents in the .p file:
//   - collisionDetector w/ label "terrainIntersector"
//   - collisionDetector w/ label "collisionDetector"
//   - a DEsolver
//   - a terrainModel
//   - a terrainGenerator (optional)
//
//////////////////////////////////////////////////////////////////////
class ateEvaluator : public evaluator {
public:
  ateEvaluator(void);
  ~ateEvaluator(void);

  // parameters
  ptrList tparams;           // list of terrain parameters
  double gravity;
  quaternion initQ;
  triple initPos;
  triple anchorPos[2];
  cdPolyhedronObstacle *o;

  // evComponents
  collisionDetector *tcd;  // for terrain contact
  collisionDetector *cd;   // for normal use
  DEsolver *solver;

  MAKE_COVER_FUNCTIONS(ateEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  //////////////////////////////
  // new methods for this class
  //////////////////////////////

  int simulateDriving(void);

  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentInit(void);
  virtual int init(configuration *cfg);
  virtual int setVariables(const ptrList *taskParams);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
};

#endif /* INCateEval_h */
