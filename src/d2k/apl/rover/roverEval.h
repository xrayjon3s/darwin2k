//////////////////////////////////////////////////////////////////////
//
// Copyright (C) 2001 Chris Leger (chris.leger@jpl.nasa.gov)
// 
//////////////////////////////////////////////////////////////////////

#ifndef INCroverEval_h
#define INCroverEval_h

#define D2K_INTERNAL

#include <evaluator.h>
#include <simUpdateHook.h>
#include <paramParser.h>

class roverController;
class terrainGenerator;
class terrainModel;

class roverEvaluator : public evaluator {
public:
  roverEvaluator(void);
  ~roverEvaluator(void);

  // initialization data
  triple initPos;
  quaternion initQ;
  paramParser caseParser;
  double terrainSizeX;
  double terrainSizeY;
  triple terrainOrigin;
  double terrainRotation;
  double groundMuS, groundMuD;
  double rockMuS, rockMuD;
  int numTestCases;
  double maxCaseTime;
  char testCaseFile[200];
  int failOnCollision;
  double collisionCheckInterval;
  double stressCheckInterval;
  double totalTraverseKm;
  double goalY;
  double maxRoll;
  double maxPitch;
  double maxXerror;
  double driveSpeed;
  double driveAcc;

  // other stuff
  int currentTest;
  double lastCollisionCheckTime;
  double caseStartTime;
  vector origState;
  double baseYOffset;
  double baseZOffset;
  dynoContactor *dc;
  double lastStressCheckTime;
  double minSafety;
  
  // d2kComponents etc.
  postAccelHook *deflectionHook;
  terrainModel *tmod;
  terrainGenerator *tgen;
  roverController *ctrl;

  MAKE_COVER_FUNCTIONS(roverEvaluator);
  DECLARE_PARENT_CLASS(evaluator);

  ////////////////////////////////////////
  // methods inheritied from evaluator()
  ////////////////////////////////////////
  virtual int readParams(const char *fname);
  virtual int postComponentCreationHook(void);
  virtual int init(configuration *Cfg);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);

  ////////////////////////////////////////
  // new methods for roverEvaluator
  ////////////////////////////////////////
  virtual int readStandardParams(int whichCase);
  virtual int initStandardParams(void);
  virtual int doNextTest(void);

  virtual int checkTermination(void);
  virtual int stepForward(void);
  virtual int doSimulation(void);

  virtual int stepTest(void);
  virtual int steeringTest(void);
  virtual int slopeTest(void);
  virtual int terrainTest(void);
  virtual int distributionTest(void);

  virtual int evaluateInherentMetrics(void);
  virtual double checkStresses(void);
  static int deflectionCB(synObject *ev);
};

#endif /* INCroverEval_h */
