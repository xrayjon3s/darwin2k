//######################################################################
//
// SKELETON - An evaluation module for Darwin2K
// Copyright (C) <year> <name>
//
// PUT LICENSE HERE
//######################################################################

#ifndef INCskeletonComponent_h
#define INCskeletonComponent_h

#include <d2kComponent.h>

// Components, such as controllers and sensors, take part in each step of the
// simulation.  This one becomes part of a simulation if its class and label are
// in the 'components' section of the parameter file.
class skeletonComponent : public d2kComponent {
 public:
  double gain;

  skeletonComponent(void);

  // needed for runtime typing; put in the proper parent class if this class is
  // not directly derived from d2kComponent
  MAKE_COVER_FUNCTIONS(skeletonComponent);
  DECLARE_PARENT_CLASS(d2kComponent);

  // each of these returns 1 on success and 0 on fatal errors
  virtual int readParams(paramParser *p);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);
  virtual int simInit(d2kSimulator *Sim);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int update(int &violated);
};

#endif /* INCskeletonComponent_h */
