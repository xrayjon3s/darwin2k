#include <mechLocal.h>

dynamicSystem::dynamicSystem(void);
dynamicSystem::~dynamicSystem(void);

int dynamicSystem::addMechanism(void) {
}

int dynamicSystem::removeMechanism(void) {
}

int dynamicSystem::createEquations(void) {
}

int dynamicSystem::evaluateEquations(void) {
}

void dynamicSystem:: getState(double *state, int includeVel) {
}

int dynamicSystem::setState(double *state, int includeVel = 1) {
}
  
int dynamicSystem::computeAccelerationFromTorque(vector &Tcmd, double *state,
						 double *stateDot,
						 int &appliedImpulse) {
}

void dynamicSystem::setAccelerationFromCmd(vector &AccCmd, double *stateDot) {
}

inline int dynamicSystem::updateMassInverse(void) {
}

void dynamicSystem::computeTorques(void) {
}

