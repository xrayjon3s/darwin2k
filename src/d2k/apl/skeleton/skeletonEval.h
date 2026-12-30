//######################################################################
//
// SKELETON - An evaluation module for Darwin2K
// Copyright (C) <year> <name>
// 
// PUT LICENSE HERE
//######################################################################

#ifndef INCskeletonEval_h
#define INCskeletonEval_h

class skeletonController;

class skeletonEvaluator : public evaluator {
public:
  skeletonEvaluator(void);
  ~skeletonEvaluator(void);

  // this creates methods and members needed for runtime typing
  MAKE_COVER_FUNCTIONS(skeletonEvaluator);

  // this is also needed for runtime typing.  put in the proper
  // parent class if this class is not directly derived from evaluator.
  DECLARE_PARENT_CLASS(evaluator);

  //########################################
  // methods inheritied from evaluator()
  //########################################
  virtual int readParams(const char *fname);
  virtual int postComponentCreationHook(void);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int evaluateConfiguration(void);
};

#endif /* INCskeletonEval_h */
