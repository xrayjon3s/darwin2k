//////////////////////////////////////////////////////////////////////
//
// DEMO - An evaluation module for Darwin2K
// Copyright (C) 2002 Chris Leger
//
// PUT LICENSE HERE
//////////////////////////////////////////////////////////////////////

#ifndef INCdemoEval_h
#define INCdemoEval_h

#include <d2kComponent.h>

class pidController;

/** Holds all joints of the hexapod with a PID controller. */
class hexDemoStuff : public d2kComponent {
 public:
  pidController *pid;
  double kp, kv, ki;
  /** if non-zero, the prismatic joints have no friction, so that each leg is
   * an ideal spring (kp) and damper (kv).  The inertia of the motor stays:
   * without it, the light feet need very small time steps. */
  int idealLegs;

  hexDemoStuff(void);

  MAKE_COVER_FUNCTIONS(hexDemoStuff);
  DECLARE_PARENT_CLASS(d2kComponent);

  //########################################
  // methods inheritied from d2kComponent()
  //########################################

  virtual int simInit(d2kSimulator *Sim);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int readParams(paramParser *parser);
};

class jointLocker : public d2kComponent {
 public:
  int lockRevoluteJoints;
  int lockPrismaticJoints;

  jointLocker(void) { lockRevoluteJoints = lockPrismaticJoints = 1; }

  // this creates methods and members needed for runtime typing
  MAKE_COVER_FUNCTIONS(jointLocker);

  // this is also needed for runtime typing.  put in the proper
  // parent class if this class is not directly derived from evaluator.
  DECLARE_PARENT_CLASS(d2kComponent);

  //########################################
  // methods inheritied from d2kComponent()
  //########################################

  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int readParams(paramParser *parser);
};

#endif /* INCdemoEval_h */
