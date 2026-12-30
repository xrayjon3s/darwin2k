//////////////////////////////////////////////////////////////////////
//
// SKELETON - An evaluation plugin for Darwin2K
// Copyright (C) <year> <name>
//
// PUT LICENSE HERE
//////////////////////////////////////////////////////////////////////

#include "skeletonLocal.h"
#include "skeletonComponent.h"
#include "skeletonEval.h"
#include "skeletonModules.h"

DEFINE_CLASS_ID(skeletonEvaluator);

// constructor
skeletonEvaluator::skeletonEvaluator(void) {}

// destructor
skeletonEvaluator::~skeletonEvaluator(void) {}

// this method reads parameters from the specified file.
int skeletonEvaluator::readParams(const char *filename) {
  // if this class is not directly derived from evaluator, replace
  // evaluator:: with <parentClass>::
  int retval = evaluator::readParams(filename);
  int foo;
  double bar;
  int optional;

  // read the required parameters
  retval &= theSimParser.GET_INT(foo);
  retval &= theSimParser.GET_DOUBLE(bar);

  // read the optional parameters.  The QGET_* macros won't complain
  // if their parameter isn't defined in the p-file
  theSimParser.QGET_INT(optional);

  if (!retval) {
    logError("skeletonEvaluator::readParams");
    logPrintf("  failed to parse parameter file %s\n", filename);
  }

  return retval;
}

int skeletonEvaluator::postComponentCreationHook(void) {
  // if this class is not directly derived from d2kSimulator, replace
  // evaluator:: with <parentClass>::
  int retval = d2kSimulator::postComponentCreationHook();

  // do class-specific stuff here.  set retval to 0 if something fails.

  // if we want to find a payload in the list of d2kComponents,
  // we'd do this:
  // payload *p = getD2kComponentByType(this, payload, 1);

  if (!retval) {
    logError("skeletonEvaluator::postComponentInit");
    logPrintf("  something went wrong! (see above for possible messages\n");
  }

  return retval;
}

int skeletonEvaluator::init(std::vector<configuration *> *Cfgs) {
  // if this class is not directly derived from evaluator, replace
  // evaluator:: with <parentClass>::
  int retval = evaluator::init(Cfgs);

  // allocate stuff and perform configuration-dependent initialization.
  // note that evaluator::init() will set cfg to Cfg.

  return retval;
}

int skeletonEvaluator::cleanup(void) {
  // de-allocate anything allocated in init()

  // if this class is not directly derived from evaluator, replace
  // evaluator:: with <parentClass>::
  return evaluator::cleanup();
}

// evaluates the configuration passed to init()
int skeletonEvaluator::evaluateConfiguration(void) {
  int retval = 1;
  int done = 0;

  // reset the metrics, as this may not be the first evaluation
  resetMetrics(&metrics);

  // apply the non-state-dependent metrics
  applyMetrics(&metrics, this, 1, 0);

  // we might want to loop until some condition is met (i.e. done == 1),
  // or until there's a timeout (either in realtime or in simulation)
  while (!done && !checkTimeout() && ds->currentTime() < simTimeout) {
    // take a simulation step
    int error = 0;
    ds->stepForward(dt, &error);
    if (error == dynamicSystem::STEP_STUCK) return 0;

    // update the display and see if the user terminated the simulation
    if (updateDisplay()) break;

    // apply the state-dependent metrics
    applyMetrics(&metrics, this, 0, 1);

    // we may also want to set 'done' if we've detected some termination
    // condition (either success or failure)
  }

  return retval;
}

// this adds our special classes to the database so that they can be
// instantiated by classname (e.g. through the p-file)
int initializeUserskeletonEvalDB(void) {
  printf("Adding skeleton types.\n");
  fflush(stdout);

  // add the evaluator
  ADD_DB_TYPE(d2kSimulator, skeletonEvaluator, NULL);

  // if we have any specialized modules, add them too
  // ADD_DB_TYPE(module, skeletonModule, NULL);

  // add specialized d2kComponents, such as controllers
  ADD_DB_TYPE(d2kComponent, skeletonComponent, NULL);

  return 1;
}

// dlsym reads symbols from a dynamic library, but we have to look up
// the symbols as if they were C (not C++).  So, we use this macro to
// make a cover function for initializeUserEvalDB().
MAKE_C_DB_COVER(skeletonEval);
