#ifndef INCskyEval_h
#define INCskyEval_h

#ifdef D2K_INTERNAL
# include <pathEvaluator.h>
#else
# include <darwin2k/pathEvaluator.h>
#endif

class trussSection;
class trussPayload;
class endPointRec;
class trussPath;
class relativePath;
class ffController;

class skyEvaluator : public pathEvaluator {
 public:
  double pathTimeout;
  double walkingWeight, transitionWeight, graspWeight, pullWeight;
  double transitionDist;
  double stride, hOffset, vOffset, approachAngle, approachDist;
  double viaTol, tol, vTol, angleTol;
  int firstGraspPoint, phase;
  /* int stopAfterWalking; */
  int computeLinkPath;
  trussSection *truss;
  trussPayload *payload;
  ffController *ffc;
  relativePath *p;
  relativePath *p_payload;
  triple trussInitialX;
  quaternion trussInitialQ;
  triple payloadInitialX;
  quaternion payloadInitialQ;
  endPointRec *fixedPt, *movingPt, *baseEndPt, *toolEndPt, *payloadPt;
  /* drag and grasp variables */
  double dragDist;
  double dragAngle0, dragAngle1, dragAngle2;
  double grabDist;
  double grabApproach;
  double grabAngle;

  skyEvaluator(void);
  ~skyEvaluator(void);

  MAKE_COVER_FUNCTIONS(skyEvaluator);
  DECLARE_PARENT_CLASS(pathEvaluator);

  ///////////////////////////////////////////////////////
  // virtual functions - these should call base class's (')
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
  virtual int postComponentCreationHook(void);

  // creates display for trussSection
  /*virtual void initDisplay(void);*/

  //////////////////////////////	
  // new methods
  //////////////////////////////

  int grabPayload(void);
  void pullPayloadPath(int segnum);

  void updatePhase(int newPhase);
  int walkAlongTruss(trussPath *tp, int doInitialMove);
  int followPath(relativePath *p, int useDynamics = 1, int useMetrics = 1);
  void initializeCfgAndTrussPoses(void);
  void initializePath(relativePath *p, int newPhase);
  int initializeTrussPath(relativePath *p,
			  trussPath *tp,
			  int newPhase);
  int initializeTransitionPath(relativePath *p, int newPhase,	
			       double idx,
			       double l, double twist, double roll);
  void convertToRootCoords(triple &p, quaternion &q); 
};

#endif /* INCskyEval_h */
