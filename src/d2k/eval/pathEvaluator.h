#ifndef INCpathEvaluator_h
#define INCpathEvaluator_h

#include <evaluator.h>

class collisionDetector;
class motionPlanner;
class sriController;
class DEsolver;

class pathEvaluator : public evaluator {
public:
  collisionDetector *cd;
  motionPlanner *mp;
  sriController *ctrl;
  DEsolver *dynSolver, *kinSolver, *mpSolver;

  int numBasePoses;
  int numEndPoints;
  int doBaseMoves;
  int useDynamicSimulation;

  // fields for finding base poses
  int baseFixed;
  double baseCost;                 // during normal motion
  double simChainCost;             // during normal motion
  double chainCost;                // while finding base pose
  double posThresh[3];
  double orientationThresh[3];
  triple origin;
  quaternion originOrientation;

  vector **startState;
  double **basePose;
  ptrList paths;

  pathEvaluator(void);
  ~pathEvaluator(void);

  MAKE_COVER_FUNCTIONS(pathEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  ////////////////////////////////////////
  // methods inheritied from evaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int init(configuration *Cfg);
  virtual int postComponentInit(void);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
  virtual int setVariables(const ptrList *taskParams);

  ////////////////////////////////////////
  // class-specific functions
  ////////////////////////////////////////
  int findBasePoses(void);

  ////////////////////////////////////////
  // convenience functions
  ////////////////////////////////////////
  genericPath *getPath(int whichPose, int i) { 
    return (genericPath *)(((ptrList *)(paths.list[whichPose]))->list[i]); 
  }
  int numPaths(int whichPose) {
    return ((ptrList *)(paths.list[whichPose]))->n;
  }
};

#endif /* INCpathEvaluator_h */



