#include <dynoLocal.h>
#pragma hdrstop

dynamicSystem::dynamicSystem(void) {
  numDOFs = -1;
  stateSize = -1;

  parentMechs = new ptrList(3);
  mechs = new ptrList(2);
}

dynamicSystem::~dynamicSystem(void) {
  int i;

  for (i = 0; i < mechs->n; i++) {
    delete getMech(i);
  }

  delete mechs;
  delete parentMechs;
}

int dynamicSystem::addMechanism(mechanism *mech) {
  if (mech->ds) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism already belongs to dynamicSystem %p\n", mech->ds);
    logPrintf("  use dynamicSystem::removeMechanism() first\n");
    return 0;
  }

  // FINISH - when creating constraints, dynamicSolver must be supplied
  // so that mechanisms can automatically be reparented

  // FINISH - add to parentMechs, and parent mechanism where appropriate
  mech->ds = this;
  mechs->addPtr(mech);
  return 1;
}

int dynamicSystem::removeMechanism(mechanism *mech) {
  int i;

  if (mech->ds != this) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism already belongs to dynamicSystem %p\n", mech->ds);
    logPrintf("  use dynamicSystem::removeMechanism() first\n");
    return 0;
  }

  if (mech->children) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("dynamicSystem::removeMechanism");
      logPrintf("  mechanism %p has %d children; removing\n");
      logPrintf("  constraints between them\n");
    }
    
    // FINISH - search for constraints to children, and remove & delete them
    // FINISH - separate children that don't share constraints
  }
}

int dynamicSystem::createEquations(void) {
  // FINISH - call createEquations for all mechanisms
}

int dynamicSystem::evaluateEquations(int onlyConst) {
  // FINISH - call evaluateEquations for all mechanisms
}

int dynamicSystem::countDOFs(void) {
  int i;

  numDOFs = 0;
  stateSize = 0;

  for (i = 0; i < parentMechs->n; i++) {
    mechanism *m = getMech(i);
    if (!m->countDOFs()) {
      logError("dynamicSystem::countDOFs");
      logPrintf("  countDOFs failed for parent mechanism %d\n", i);
      return 0;
    }
    if (!m->parent) {
      numDOFs += m->numDOFs;
      stateSize += m->stateSize;
    }
  }
  return 1;

} // FINISH

void dynamicSystem:: getState(double *state, int includeVel) {
  // FINISH 
}

int dynamicSystem::setState(double *state, int includeVel = 1) {
  // FINISH 
}
  
int dynamicSystem::computeAccelerationFromTorque(vector &Tcmd, double *state,
						 double *stateDot,
						 int &appliedImpulse) {
  // FINISH
}

void dynamicSystem::setAccelerationFromCmd(vector &AccCmd, double *stateDot) {
  // FINISH
}

void dynamicSystem::computeTorques(void) {
  // FINISH
}

