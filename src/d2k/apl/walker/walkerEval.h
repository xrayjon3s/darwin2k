#ifndef INCwalkerEval_h
#define INCwalkerEval_h

#include <pathEvaluator.h>

class panelSection;
class endPointRec;
class trussPath;
class relativePath;
class ffController;

class walkerEvaluator : public pathEvaluator {
public:
  double pathTimeout;
  double walkingWeight, transitionWeight;
  double transitionDist;
  double inspectionStandoff;
  double stride, hOffset, vOffset, approachAngle, approachDist;
  double viaTol, tol, vTol, angleTol;
  int firstGraspPoint, phase;
  int stopAfterWalking;
  int computeLinkPath;
  panelSection *truss;
  ffController *ffc;
  relativePath *p;
  triple trussInitialX;
  quaternion trussInitialQ;
  endPointRec *fixedPt, *movingPt, *baseEndPt, *toolEndPt;
  
  walkerEvaluator(void);
  ~walkerEvaluator(void);

  MAKE_COVER_FUNCTIONS(walkerEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  ///////////////////////////////////////////////////////
  // virtual functions - these should call base class's
  // corresponding member functions before body of function
  ///////////////////////////////////////////////////////

  // reads evaluator-specific parameters from fname
  virtual int readParams(const char *fname);

  // allocates memory, sets initial configuration state
  virtual int init(configuration *cfg);

  // called after evaluateConfiguration to free memory allocated in init()
  virtual int cleanup(void);

  // setVariables is called after init(cfg)
  virtual int setVariables(const ptrList *taskParams);

  // evaluates the configuration set by init()
  virtual int evaluateConfiguration(void);
  
  // called at the end of initializeComponents()
  virtual int postComponentInit(void);

  // creates display for panelSection
  /*virtual void initDisplay(void);*/

  //////////////////////////////	
  // new methods
  //////////////////////////////
  void updatePhase(int newPhase);
  int walkAlongTruss(trussPath *tp, int doInitialMove);
  int followPath(relativePath *p, int useDynamics = 1, int useMetrics = 1);
  void initializeCfgAndTrussPoses(void);
  void initializePath(relativePath *p, int newPhase);
  int initializeTrussPath(relativePath *p,
			  trussPath *tp,
			  int newPhase);
  int initializeTransitionPath(relativePath *p, int newPhase,	
			       int type, int side, double idx,
			       double l, double twist, double roll);
  int initializeRotationPath(relativePath *p);
  int initializeInspectionPath(relativePath *p);
  int initializeInspectionPath2(relativePath *p);
  void convertToRootCoords(triple &p, quaternion &q); 
};

#endif /* INCwalkerEval_h */
