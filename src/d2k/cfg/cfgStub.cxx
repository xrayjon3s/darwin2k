#pragma hdrstop
#include <systemIncs.h>
#include <configuration.h>
#include <constraint.h>

//////////////////////////////////////////////////////////////////////
//
// configuration stuff
//
//////////////////////////////////////////////////////////////////////
void copyFromSvContext(serialChain *c, int jointNum);

int configuration::initializeDynamics(void) {
  return 1;
}

void configuration::freeDynamicEqns(void) {
}

void configuration::computeDynamics(void) {
}

void configuration::printDynamics(int printValue) {}

int configuration::computeAccelerationFromTorque(vector &Tcmd, double *state,
						 double *stateDot,
						 int &appliedImpulse) {
  return 1;
}

void configuration::setAccelerationFromCmd(vector &AccCmd, double *stateDot) {
}

int configuration::limitTorques(vector &Tcmd) {
  return 1;
}

void configuration::updateAfterImpulse(vector *v) {
}

int configuration::addConstraint(constraint *dc) {
  // force linking of csolve.o, constraint.o
  // have I mentioned that ld annoys me?
  int i = constraintSolver::staticClassID;
  i += simpleJointConstraint::staticClassID;
  return 1 || i;
}

int configuration::removeConstraint(constraint *dc) {
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// serial chain stuff
//
//////////////////////////////////////////////////////////////////////
void serialChain::buildDynamicEqns(svTriple *baseAcceleration,
				  svTriple *baseOmegaDot,
				  int totalJoints) {
}

void serialChain::freeDynamicEqns(void) {
}

void serialChain::propagateVelocityEqns(svTriple *baseAcceleration,
					svTriple *baseOmegaDot) {
} 

void serialChain::propagateForceEqns(void) {
}

void serialChain::setDynamicValues(const triple &baseOmega) {
}

int baseModule::buildDynamicEqns(int totalJoints) {
  return 1;
}

int baseModule::buildVelocityEqns(void) {
  return 1;
}

int baseModule::buildForceEqns(void) {
  return 1;
}  


int baseModule::setDynamicValues(const triple &baseOmega) {
  return 1;
}

void baseModule::freeDynamicEqns(void) {
}

void copyFromSvContext(serialChain *c, int i) {
}

int configuration::setToolPath(int toolIndex, genericPath *p) {
  return 1;
}

int configuration::updatePose(void) { 
  return 1;
}

void configuration::computeCG(double &m, triple &cg) const {
}

