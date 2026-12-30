//######################################################################
//
// SKELETON - An evaluation module for Darwin2K
// Copyright (C) <year> <name>
//
// PUT LICENSE HERE
//######################################################################

#include "skeletonLocal.h"
#include "skeletonComponent.h"

DEFINE_CLASS_ID(skeletonComponent);

skeletonComponent::skeletonComponent(void) { gain = 1; }

int skeletonComponent::readParams(paramParser *p) {
  int retval = d2kComponent::readParams(p);

  // Read parameters here.  The QGET_* macros don't complain if the parameter
  // is missing, and leave the variable as it is; with GET_*, it is required:
  // retval &= p->GET_DOUBLE(gain);
  p->QGET_DOUBLE(gain);

  // for values with a unit, which is part of the name in the file (vel_m_per_s)
  // retval &= p->GET_QUANTITY(vel, "m_per_s");

  return retval;
}

// Called before each simulation if the synthesizer varies the parameters of the
// task; only gets those that belong to this component.
int skeletonComponent::setVariables(
    const std::vector<taskParamRecord *> *taskParams) {
  int retval = d2kComponent::setVariables(taskParams);

  for (const taskParamRecord *taskParam : *taskParams) {
    if (taskParam->varName == "gain") gain = taskParam->p->val;
  }

  return retval;
}

// Called once, after all components have been created and have read their
// parameters.
int skeletonComponent::simInit(d2kSimulator *Sim) {
  int retval = d2kComponent::simInit(Sim);

  // If this component needs another one, find it here:
  // d2kComponent *other = sim->getComponentByLabel("label");
  //   or
  // otherClass *other = getD2kComponentByType(sim, otherClass, 1);

  return retval;
}

// Called before simulating each configuration; allocate here whatever depends
// on it.
int skeletonComponent::init(std::vector<configuration *> *Cfgs) {
  return d2kComponent::init(Cfgs);
}

// Called after simulating each configuration; undo here what init() did.
int skeletonComponent::cleanup(void) { return d2kComponent::cleanup(); }

// Called at each step of the simulation.
int skeletonComponent::update(int &violated) {
  violated = 0;
  return 1;
}
