//////////////////////////////////////////////////////////////////////
//
// DEMO - An evaluation module for Darwin2K
// Copyright (C) 2002 xrayjones@users.sourceforge.net
// 
// PUT LICENSE HERE
//////////////////////////////////////////////////////////////////////

#ifndef INCdemoEval_h
#define INCdemoEval_h

#ifdef D2K_INTERNAL
# include <d2kComponent.h>
#else
# include <darwin2k/d2kComponent.h>
#endif

class pidController;

class hexDemoStuff : public d2kComponent {
 public:
  pidController *pid;
  double kp, kv, ki;

  hexDemoStuff(void);

  MAKE_COVER_FUNCTIONS(hexDemoStuff);
  DECLARE_PARENT_CLASS(d2kComponent);

  //########################################
  // methods inheritied from d2kComponent()
  //########################################

  virtual int simInit(d2kSimulator *Sim);
  virtual int init(ptrList *Cfgs);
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

  virtual int init(ptrList *Cfgs);
  virtual int readParams(paramParser *parser);
};

#endif /* INCdemoEval_h */
