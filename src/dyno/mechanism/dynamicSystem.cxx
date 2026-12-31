#include <dynoLocal.h>
#pragma hdrstop
#include <dynoSolver.h>
#include <dynoConstraint.h>
#include <dynoInfluence.h>
#include <intersect.h>

DEFINE_CLASS_ID(dynoObject);
DEFINE_CLASS_ID(dynoComponent);
DEFINE_CLASS_ID(postAccelHook);

dynamicSystem::dynamicSystem(void) {
  mode = DYNAMIC;
  numDOFs = -1;
  stateSize = -1;
  needAccComputed = 1;
  _currentTime = 0;
  _maxDt = 0.03;
  ticksPerSecond = 500;
  verboseLevel = SO_WARNINGS;
}

dynamicSystem::~dynamicSystem(void) {
  // The components may still refer to the constraints, and the constraints to
  // the mechanisms.
  for (objectType type : {INFLUENCE, LIMITER, COMPONENT, TIMER, CONSTRAINT}) {
    for (int i = isize(objects) - 1; i >= 0; i--) {
      if (objects[i]->objType == type) deleteObjectAt(i);
      // deleting an object may have deleted others
      if (i > isize(objects)) i = isize(objects);
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::readParams(paramParser *p)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::readParams(paramParser *p) {
  const char *solverContext = NULL;
  int useDynamicSimulation = 1;
  double maxDt;

  if (p->QGET_QUANTITY(maxDt, "s")) {
    _maxDt = maxDt;
  }
  p->QGET_INT(ticksPerSecond);
  if (p->QGET_INT(useDynamicSimulation)) {
    if (useDynamicSimulation)
      setMode(DYNAMIC);
    else
      setMode(KINEMATIC);
  }
  p->QGET_INT(verboseLevel);

  if (p->GET_STRING(solverContext)) {
    p->pushContext(solverContext);

    if (!solver) {
      solver = std::make_unique<rungeKutta4>();
      solver->init(this);
      solver->maxDt = _maxDt;
      solver->verboseLevel = solverVerboseLevel;
    }

    if (!solver->readParams(p)) {
      logError("dynamicSystem::readParams");
      logPrintf("  solver failed to parse parameters\n");
      return 0;
    }
  }

  return 1;
}

int dynamicSystem::reset(void) {
  int i;

  _currentTime = 0;
  numFailedSteps = 0;

  for (i = 0; i < numTimers(); i++) {
    dynoTimer *timer = getTimer(i);
    if (timer->active) timer->nextTime = 0.5 / ticksPerSecond;
  }

  for (i = 0; i < numObjects(); i++) {
    getObject(i)->reset();
  }

  if (solver) return solver->reset();

  return 1;
}

int dynamicSystem::addMechanism(std::unique_ptr<mechanism> owned) {
  int retval = 1;
  mechanism *mech = owned.get();

  if (!mech) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism is NULL!\n");
    return 0;
  }
  mechs.push_back(std::move(owned));

  if (isize(mech->myConstraints) || mech->numUConstraints() > 0 ||
      mech->numBConstraints() > 0) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism %p already has constraints.\n");
    return 0;
  }

  if (mech->parent) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism %p already has parent %p\n", mech, mech->parent);
    return 0;
  }

  mech->ds = this;
  mech->parent = NULL;
  parentMechs.push_back(mech);
  retval &= mech->createEquations();
  retval &= countDOFs();
  retval &= mech->allocateMatrices();

  if (!retval) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  one or more functions failed; see above.\n");
  }

  if (verboseLevel >= SO_DEBUG) {
    mech->printDynamics(0);
  }

  return retval;
}

std::unique_ptr<mechanism> dynamicSystem::removeMechanism(mechanism *mech) {
  numDOFs = stateSize = -1;

  if (mech->ds != this) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism %p belongs to dynamicSystem %p,\n", mech, mech->ds);
    logPrintf("  not this one (%p)\n", this);
    return NULL;
  }

  // Deleting a constraint also splits the system if nothing else connects its
  // mechanisms, so that this one is alone afterwards.
  const std::vector<constraint *> constraints(mech->myConstraints);
  for (int i = 0; i < isize(constraints); i++) {
    if (!deleteObject(constraints[i])) return NULL;
  }
  if (mech->parent || mech->numChildren() > 0) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism %p is still connected to others\n", mech);
    return NULL;
  }

  if (removeValue(parentMechs, mech) == -1) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism %p was not found in list of parent mechs\n", mech);
    return NULL;
  }
  const int i = indexOf(mechs, mech);
  std::unique_ptr<mechanism> removed = std::move(mechs[i]);
  removeAt(mechs, i);
  mech->ds = NULL;
  countDOFs();

  return removed;
}

int dynamicSystem::addConstraintInternal(constraint *c) {
  int i;
  int retval = 1;

  if (!c->otherMechs) {
    // no other mechanisms to worry about
    if (c->mech->parent) {
      retval = c->mech->parent->addConstraintToSystem(c, 0);
    } else {
      retval = c->mech->addConstraintToSystem(c, 0);
    }
    if (!retval) {
      logError("dynamicSystem::addConstraint");
      logPrintf("  mechanism::addConstraintToSystem failed\n");
      logPrintf("  constraint = %p (%s)\n", c, c->className());
      return 0;
    }
  } else {
    // constraint affects more than 1 mechanism
    mechanism *m, *newParent = NULL;

    // first, pick a new parent mechanism
    if (c->mech->parent)
      newParent = c->mech->parent;
    else {
      // look for an existing parent
      for (i = 0; i < isize(*c->otherMechs); i++) {
        m = (*c->otherMechs)[i];
        if (m->parent) {
          newParent = m->parent;
          break;
        }
      }
    }
    if (!newParent) {
      newParent = c->mech;
    }

    std::vector<mechanism *> allMechs(*c->otherMechs);
    allMechs.push_back(c->mech);

    for (i = 0; i < isize(allMechs); i++) {
      m = allMechs[i];

      if (m != newParent && m->parent != newParent) {
        // this mechanism's system needs to be reparented.

        // if this mech is a parent, it will no longer be; thus, we need
        // to remove it from the list of parent mechs
        if (!m->parent) removeValue(parentMechs, m);

        if (!m->reparentSystem(newParent)) {
          logError("dynamicSystem::addConstraint");
          logPrintf("  failed to reparent system\n");
          return 0;
        }
      }
    }

    // finally, add the new constraint
    if (!newParent->addConstraintToSystem(c, 1)) {
      logError("dynamicSystem::addConstraint");
      logPrintf("  failed to add constraint %p (%s) to system\n", c,
                c->className());
      return 0;
    }
  }

  return 1;
}

int dynamicSystem::addOwnedObject(std::unique_ptr<dynoObject> owned) {
  dynoObject *o = owned.get();

  switch (o->objType) {
    case CONSTRAINT: {
      constraint *c = (constraint *)o;
      if (!c->addToSystem()) {
        logError("dynamicSystem::addObject");
        logPrintf("  failed to add constraint %p (%s)\n", o, o->className());
        if (c->inSystem) c->removeFromSystem();
        return 0;
      }
      break;
    }
    case TIMER:
      timers.push_back((dynoTimer *)o);
      break;
    case LIMITER:
      limiters.push_back((dynoLimiter *)o);
      break;
    case INFLUENCE:
      influences.push_back((dynoInfluence *)o);
      break;
    case COMPONENT:
      components.push_back((dynoComponent *)o);
      break;
    default:
      logError("dynamicSystem::addObject");
      logPrintf("  don't know what to do with object of type %s\n",
                o->className());
      return 0;
  }

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::addObject: adding %p (%s)\n", o, o->className());
  }
  objects.push_back(std::move(owned));
  o->ds = this;
  if (!countDOFs()) {
    deleteObject(o);
    return 0;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::deleteObject(dynoObject *o)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::deleteObject(dynoObject *o) {
  const int index = indexOf(objects, o);
  if (index < 0) {
    logError("dynamicSystem::deleteObject");
    logPrintf("  object %p is not in this system\n", o);
    return 0;
  }
  return deleteObjectAt(index);
}

int dynamicSystem::deleteObjectAt(int index) {
  int retval = 1;
  std::unique_ptr<dynoObject> owned = std::move(objects[index]);
  dynoObject *o = owned.get();
  removeAt(objects, index);

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::deleteObject: removing %p (%s)\n", o,
              o->className());
  }
  switch (o->objType) {
    case CONSTRAINT: {
      constraint *c = (constraint *)o;
      if (c->inSystem && !c->removeFromSystem()) {
        logError("dynamicSystem::deleteObject");
        logPrintf("  failed to remove constraint %p (%s)\n", o, o->className());
        retval = 0;
      }
      break;
    }
    case TIMER:
      removeValue(timers, (dynoTimer *)o);
      break;
    case LIMITER:
      removeValue(limiters, (dynoLimiter *)o);
      break;
    case INFLUENCE:
      removeValue(influences, (dynoInfluence *)o);
      break;
    case COMPONENT:
      removeValue(components, (dynoComponent *)o);
      break;
    default:
      break;
  }

  o->ds = NULL;
  owned.reset();
  retval &= countDOFs();

  return retval;
}

void dynamicSystem::setSystemParent(mechanism *m, mechanism *parent,
                                    const constraint *ignore) {
  auto visit = [&](mechanism *other) {
    if (other == parent || other->parent) return;
    other->parent = parent;
    setSystemParent(other, parent, ignore);
  };
  for (int i = 0; i < isize(m->myConstraints); i++) {
    constraint *c = m->myConstraints[i];
    if (c == ignore || !c->otherMechs) continue;
    visit(c->mech);
    for (int j = 0; j < isize(*c->otherMechs); j++) {
      visit((*c->otherMechs)[j]);
    }
  }
}

int dynamicSystem::removeConstraintInternal(constraint *c) {
  int i;
  mechanism *m;

  if (c->mech->parent) {
    m = c->mech->parent;
  } else {
    m = c->mech;
  }
  if (!m->removeConstraintFromSystem(c)) {
    logError("dynamicSystem::removeConstraint");
    logPrintf("  mechanism::removeConstraintFromSystem failed\n");
    return 0;
  }

  // first, set all parents to zero, indicating that each mechanism has
  // not yet been visited.
  m->parent = NULL;
  for (i = 0; i < m->numChildren(); i++) {
    m->getChild(i)->parent = NULL;
  }

  // next, set the parents of all mechs currently constrained to the old
  // parent to 1, ignoring connections through c
  setSystemParent(m, m, c);

  // now, all mechanisms have their parent set correctly

  for (i = 0; i < m->numChildren(); i++) {
    if (m->getChild(i)->parent == NULL) {
      // this one wasn't connected
      parentMechs.push_back(m->getChild(i));
      m->getChild(i)->dynamicsDirty = -1;
      setSystemParent(m->getChild(i), m->getChild(i), c);
    }
  }

  // at this point, any of m's children that have their parent set to NULL
  // are the parents for disjoint connected graphs; reparent them

  for (i = m->numChildren() - 1; i >= 0; i--) {
    mechanism *child = m->getChild(i);
    if (child->parent != m) {
      // need to reparent this one
      if (child->parent) child->parent->addChild(child);
      m->removeChild(child);
    }
  }

  // next, the constraints associated with the new parents need to be
  // added

  std::vector<constraint *> clist(m->bconstraints);
  mergeUnique(clist, m->uconstraints);

  for (i = 0; i < isize(clist); i++) {
    constraint *candidate = clist[i];
    if (candidate->mech == m || candidate->mech->parent == m) continue;

    // we've found a constraint that needs to be moved; first, remove
    // it from the current system

    if (!m->removeConstraintFromSystem(candidate)) {
      logError("dynamicSystem::removeConstraint");
      logPrintf("  mechanism::removeConstraintFromSystem() failed when\n");
      logPrintf("  trying to move constraint %p (%s)\n", candidate,
                candidate->className());
      return 0;
    }

    // figure out what the new parent is
    mechanism *newParent = candidate->mech->parent;
    if (!newParent) newParent = candidate->mech;

    // add it to the new system
    if (!newParent->addConstraintToSystem(candidate, 1)) {
      logError("dynamicSystem::removeConstraint");
      logPrintf("  mechanism::addConstraintToSystem failed when\n");
      logPrintf("  trying to move constraint %p (%s)\n", candidate,
                candidate->className());
      return 0;
    }
  }

  // that's it; we've removed the original constraint, found the
  // new parents, moved the children to new parents where necessary,
  // added the new parents to parentMechs, and moved constraints
  // from the old parent to the appropriate new parents.

  return 1;
}

int dynamicSystem::createEquations(void) {
  int i;

  for (i = 0; i < isize(parentMechs); i++) {
    if (!getParent(i)->createEquations()) {
      logError("dynamicSystem::createEquations");
      logPrintf("  mechanism::createEquations failed for parent %d\n", i);
      return 0;
    }
  }

  return 1;
}

int dynamicSystem::evaluateEquations(int onlyConst) {
  int i;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynamicSystem::evaluateEquations(%d)\n", onlyConst);
  }
  for (i = 0; i < isize(parentMechs); i++) {
    if (verboseLevel >= SO_ULTRASPEW) {
      logPrintf("  ds calling parent %d->evaluateEquations\n", i);
    }
    if (!getParent(i)->evaluateEquations(onlyConst)) {
      logError("dynamicSystem::evaluateEquations");
      logPrintf("  mechanism::evaluateEquations failed for parent %d\n", i);
      return 0;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::countDOFs(void)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::countDOFs(void) {
  int i;

  numDOFs = 0;
  stateSize = 0;

  for (i = 0; i < isize(parentMechs); i++) {
    mechanism *m = getParent(i);
#if DYNO_USE_CHECKS
    if (m->parent) {
      logError("dynamicSystem::countDOFs");
      logPrintf("  (supposed) parent mechanism %p has non-null parent %p\n", m,
                m->parent);
    }
#endif
    if (!m->countDOFs()) {
      logError("dynamicSystem::countDOFs");
      logPrintf("  countDOFs failed for parent mechanism %d\n", i);
      return 0;
    }
    numDOFs += m->systemDOFs;
    stateSize += m->systemStateSize;
  }

  stateSize *= 2;

  for (i = 0; i < numObjects(); i++) {
    dynoObject *obj = getObject(i);
    if (obj->stateSize > 0) stateSize += obj->stateSize;
  }

  if (solver && stateSize != solver->stateSize) {
    if (!solver->updateStateSize()) {
      logError("dynamicSystem::countDOFs");
      logPrintf("  solver->updateStateSize failed\n");
      return 0;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::getState(double *state)
//   see computeAccelerationFromTorque() for state format
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::getState(double *state) {
  int i, j;
  int offset = 0;
  int retval = 1;

  for (i = 0; i < isize(parentMechs); i++) {
    mechanism *parent = getParent(i);
    retval &=
        parent->getState(state + offset, state + offset + parent->stateSize);
    offset += 2 * parent->stateSize;

    for (j = 0; j < parent->numChildren(); j++) {
      mechanism *m = parent->getChild(j);

      retval &= m->getState(state + offset, state + offset + m->stateSize);
      offset += 2 * m->stateSize;
    }
  }

  for (i = 0; i < isize(objects); i++) {
    dynoObject *obj = getObject(i);
    if (obj->stateSize > 0) {
      retval &= obj->getState(state + offset);
      offset += obj->stateSize;
    }
  }

  if (!retval) {
    logError("dynamicSystem::getState");
    logPrintf("  mechanism::getState failed (see above) \n");
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::setState(double *state)
//   see computeAccelerationFromTorque() for state
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::setState(const double *state) {
  int i, j;
  int offset = 0;
  int retval = 1;

  for (i = 0; i < isize(parentMechs); i++) {
    mechanism *parent = getParent(i);
    retval &=
        parent->setState(state + offset, state + offset + parent->stateSize);
    offset += 2 * parent->stateSize;

    for (j = 0; j < parent->numChildren(); j++) {
      mechanism *m = parent->getChild(j);

      retval &= m->setState(state + offset, state + offset + m->stateSize);
      offset += 2 * m->stateSize;
    }
    parent->updateSystemVelFromMech();
  }

  if (!retval) {
    logError("dynamicSystem::setState");
    logPrintf("  mechanism::setState failed (see above) \n");
  }

  for (i = 0; i < isize(objects); i++) {
    dynoObject *obj = getObject(i);
    if (obj->stateSize > 0) {
      if (!obj->setState(state + offset)) {
        retval = 0;
        logError("dynamicSystem::setState");
        logPrintf("  %s::setState failed for object %d\n", obj->className(), i);
      }
      offset += obj->stateSize;
    }
  }

  return retval;
}

int dynamicSystem::getState(vector &state) {
  if (state.size() != stateSize) {
    state.resize(stateSize);
  }
  return getState(state.elem());
}

int dynamicSystem::setState(const vector &state) {
  if (state.size() != stateSize) {
    logError("dynamicSystem::setState");
    logPrintf("  state vector has the wrong size (%d, should be %d)\n",
              state.size(), stateSize);
    return 0;
  }
  return setState(state.elem());
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::saveSignState(void)
//
//////////////////////////////////////////////////////////////////////
void dynamicSystem::saveSignState(void) {
  int i;

  for (i = 0; i < isize(mechs); i++) {
    getMech(i)->saveSignState();
  }
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::computeAccelerationFromTorque(double *state,
//						    double *stateDot,
//						    int &appliedImpulse)
//
// state format is:
// |-----------system0---------------------------|-----system 1--------...|
// mech0->pos, mech0->vel, mech1->pos, mech1->vel, mech2->pos, mech2->vel,|
//
// stateDot format is:
// |-----------system0---------------------------|-----system 1--------...|
// mech0->vel, mech0->acc, mech1->vel, mech1->acc, mech2->vel, mech2->acc,|
//
// state and stateDot each have 2*stateSize entries.
//
//////////////////////////////////////////////////////////////////////

int dynamicSystem::computeAccelerationFromTorque(double *state,
                                                 double *stateDot,
                                                 int &appliedImpulse) {
  int i;
  int retval = 1;
  int offset = 0;

  for (i = 0; i < isize(mechs); i++) {
    retval &= getMech(i)->clearForceAccumulators();
  }

  if (!retval) {
    logError("dynamicSystem::computeAccelerationFromTorque\n");
    logPrintf("  clearForceAccumulators() failed\n");
    return 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynamicSystem::computeAccelerationFromTorque\n");
  }
  for (i = 0; i < numInfluences(); i++) {
    if (getInfluence(i)->active) retval &= getInfluence(i)->apply();
  }

  if (!retval) {
    logError("dynamicSystem::computeAccelerationFromTorque\n");
    logPrintf("  one or more influences failed\n");
    return 0;
  }

  for (i = 0; i < numLimiters(); i++) {
    if (getLimiter(i)->active) retval &= getLimiter(i)->limitForces();
  }

  if (!retval) {
    logError("dynamicSystem::computeAccelerationFromTorque\n");
    logPrintf("  one or more limiters failed\n");
    return 0;
  }

  if (!evaluateEquations()) {
    logError("dynamicSystem::computeAccelerationFromTorque");
    logPrintf("  evaluateEquations() failed (see above)\n");
    return 0;
  }
  appliedImpulse = 0;

  for (i = 0; i < isize(parentMechs); i++) {
    int mechanismAppliedImpulse = 0;
    mechanism *m = getParent(i);

    retval &= m->computeAccelerationFromTorque(
        state + offset, stateDot + offset, mechanismAppliedImpulse);
    appliedImpulse |= mechanismAppliedImpulse;
    offset += 2 * m->systemStateSize;
  }

  for (i = 0; i < numComponents(); i++) {
    int dummy;
    dynoComponent *comp = getComponent(i);
    if (comp->active && comp->applyAfterAccel) {
      if (!comp->update(dummy, 0)) {
        logError("dynamicSystem::computeAccelerationFromTorque");
        logPrintf("  %s::update failed\n", comp->className());
        retval = 0;
      }
      if (dummy < 0) {
        logWarning("dynamicSystem::computeAccelerationFromTorque");
        logPrintf("  violated value of %d from dynoComponent %s (%p)\n", dummy,
                  comp->className(), comp);
        logPrintf("  was ignored, since the component's applyAfterAccel\n");
        logPrintf("  is non-zero (%d)\n", comp->applyAfterAccel);
      }
    }
  }

  // clear stateDot for objects
  std::fill(stateDot + offset, stateDot + stateSize, 0.0);

  for (i = 0; i < numObjects(); i++) {
    dynoObject *obj = getObject(i);
    if (obj->stateSize > 0) {
      if (!obj->getState(state + offset)) {
        logError("dynamicSystem::computeAccelerationFromTorque");
        logPrintf("  %s::getState failed for object %d\n", obj->className());
      }
      offset += obj->stateSize;
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::setAccelerationFromCommand(vector &AccCmd,
//                                               double *stateDot);
//
// see computeAccelerationFromCommand() above for stateDot format.
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::setAccelerationFromCommand(double *stateDot) {
  int i;
  int retval = 1;
  int offset = 0;

  for (i = 0; i < isize(mechs); i++) {
    getMech(i)->acc = 0;
    getMech(i)->clearForceAccumulators();
  }
  for (i = 0; i < numInfluences(); i++) {
    retval &= getInfluence(i)->apply();
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynamicSystem::setAccelerationFromCommand\n");
  }
  for (i = 0; i < isize(parentMechs); i++) {
    mechanism *m = getParent(i);

    retval &= m->setAccelerationFromCommand(stateDot + offset);
    offset += 2 * m->stateSize;
  }

  if (!retval) {
    logError("dynamicSystem::setAccelerationFromCommand");
    logPrintf("  mechanism::setAccelerationFromCommand failed\n");
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::checkViolations(void)
//
//////////////////////////////////////////////////////////////////////

int dynamicSystem::checkViolations(void) {
  int i;
  int retval = 1;
  int temp;

  for (i = 0; i < isize(parentMechs); i++) {
    mechanism *m = getParent(i);
    temp = m->checkViolations();
    if (temp < retval) retval = temp;
    if (retval < 0) {
      // logPrintf("%s violated\n", bc->className());
      return -1;
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////'
//
// int dynamicSystem::saveConstraintForces(void)
//
//////////////////////////////////////////////////////////////////////'
int dynamicSystem::saveConstraintForces(void) {
  int i;
  int retval = 1;

  for (i = 0; i < isize(parentMechs); i++) {
    retval &= getParent(i)->saveConstraintForces();
  }

  if (!retval) {
    logError("dynamicSystem::saveConstraintForces");
    logPrintf("  mechanism::saveConstraintForces failed (see above)\n");
  }

  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// void dynamicSystem::printDynamics(int printValue) const
//
//////////////////////////////////////////////////////////////////////
void dynamicSystem::printDynamics(int printValue) const {
  int i;

  for (i = 0; i < isize(mechs); i++) {
    getMech(i)->printDynamics(printValue);
  }
}

//////////////////////////////////////////////////////////////////////
//
// object-related stuff
//
//////////////////////////////////////////////////////////////////////

dynoObject *dynamicSystem::getObjectByClassID(int classID, int derivedOk) {
  for (int i = 0; i < isize(objects); i++) {
    dynoObject *c = getObject(i);
    if (c->isOfType(classID, derivedOk)) return c;
  }
  return NULL;
}

int dynamicSystem::getObjectsByClassID(int classID,
                                       std::vector<dynoObject *> *l,
                                       int derivedOk) {
  l->clear();
  for (int i = 0; i < isize(objects); i++) {
    dynoObject *c = getObject(i);
    if (c->isOfType(classID, derivedOk)) l->push_back(c);
  }
  return isize(*l);
}

int dynamicSystem::updateComponents(double CurrentTime, int &violated,
                                    int shortCircuit) {
  int tempViolated = 1;
  int i;
  int retval = 1;

  _currentTime = CurrentTime;

  violated = 1;

  for (i = 0; i < numComponents(); i++) {
    dynoComponent *comp = getComponent(i);
    if (!comp->active || comp->applyAfterAccel) continue;
    if (!comp->update(tempViolated, shortCircuit)) {
      logError("dynamicSystem::update");
      logPrintf("  component %d (%p, %s)->update failed\n", i, comp,
                comp->className());
      retval = 0;
    }
    if (tempViolated < violated) violated = tempViolated;
    if (shortCircuit && violated < 0) return retval;
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::checkTimers(double _currentTime, double &nextTime)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::checkTimers(double CurrentTime, double &nextTime) {
  int i, retval = 1;
  int numActive = 0;
  dynoTimer::timerAction action;
  unsigned long nextTick = (long)((CurrentTime + 1) * ticksPerSecond);
  double tickLength = 1.0 / (double)ticksPerSecond;
  unsigned long currentTick = (long)(CurrentTime * ticksPerSecond);
  _currentTime = CurrentTime;

  for (i = 0; i < numTimers(); i++) {
    dynoTimer *timer = getTimer(i);

    if (timer->active == 1) {
      numActive++;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("timer %d %p active\n", i, timer);
      }
      if (timer->alwaysUpdate ||
          timer->nextTime <= _currentTime + tickLength * 0.5) {
        retval &= timer->doAction(_currentTime, action);
        if (action == dynoTimer::DELETE) {
          deleteObject(timer);
          i--;
          continue;
        } else if (action == dynoTimer::PAUSE) {
          timer->active = 0;
        }
      }
      if (timer->nextTime < _currentTime) {
        logWarning("dynamicSystem::checkTimers");
        logPrintf("  dynoTimer %p's nextTime (%.4f) is < currentTime (%.4f)\n",
                  timer, timer->nextTime, _currentTime);
      }

      unsigned long tick = (long)(timer->nextTime * ticksPerSecond);
      if (tick == currentTick) tick = currentTick + 1;
      if (tick > currentTick && tick < nextTick) nextTick = tick;
    }
  }

  if (numActive > 0) {
    nextTime = nextTick / (double)ticksPerSecond;
    if (nextTime < _currentTime + tickLength) {
      nextTime = _currentTime + tickLength;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynamicSystem::checkTimers");
      logPrintf("  next tick = %ld  next time = %.3f\n", nextTick, nextTime);
    }
  } else {
    nextTime = -1;
  }

  return retval;
}

void dynamicSystem::advanceTime(double dt) {
  _currentTime += dt;
  for (dynoTimer *timer : timers) timer->nextTime += dt;
  if (solver) {
    solver->currentTime = _currentTime;
    solver->nextTimerUpdate = -1;
  }
}

double dynamicSystem::stepForward(double dt, int *error) {
  if (!solver) {
    solver = std::make_unique<rungeKutta4>();
    solver->init(this);
    solver->maxDt = _maxDt;
    solver->verboseLevel = solverVerboseLevel;
  }

  int stepError = STEP_OK;
  double actualDt = solver->adaptiveStep(dt, &stepError);
  _currentTime = solver->currentTime;

  static const int MAX_FAILED_STEPS = 100;
  numFailedSteps = stepError && actualDt <= 0 ? numFailedSteps + 1 : 0;
  if (numFailedSteps >= MAX_FAILED_STEPS) stepError = STEP_STUCK;
  if (error) *error = stepError;

  return actualDt;
}

DEFINE_CLASS_ID(dynoTimer);

//////////////////////////////////////////////////////////////////////
//
// int dynoTimer::doAction(double _currentTime, timerAction &action)
//
//////////////////////////////////////////////////////////////////////
int dynoTimer::doAction(double currentTime, timerAction &action) {
  action = CONTINUE;

  int retval = (*cb)(userData, this, currentTime, action);

  if (action == PAUSE)
    active = 0;
  else if (action == DELETE)
    active = -1;
  else {
    active = 1;
    nextTime = currentTime + dt;
  }

  return retval;
}

int dynoTimer::reschedule(double newDt) {
  if (newDt > 0) dt = newDt;
  if (ds) {
    nextTime = ds->currentTime() + dt;
  } else {
    nextTime = dt;
  }
  return 1;
}
