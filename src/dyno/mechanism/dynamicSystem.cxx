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
  solver = NULL;
  verboseLevel = SO_WARNINGS;
}

dynamicSystem::~dynamicSystem(void) {
  int i;

  for (i = influences.n - 1; i >= 0; i--) {
    getInfluence(i)->ds = NULL;
    delete getInfluence(i);
  }

  for (i = limiters.n - 1; i >= 0; i--) {
    getLimiter(i)->ds = NULL;
    delete getLimiter(i);
  }

  for (i = components.n - 1; i >= 0; i--) {
    getComponent(i)->ds = NULL;
    delete getComponent(i);
  }

  for (i = timers.n - 1; i >= 0; i--) {
    getTimer(i)->ds = NULL;
    delete getTimer(i);
  }

  // delete mechs last, since other things may still refer to them
  for (i = 0; i < mechs.n; i++) {
    delete getMech(i);
  }

  if (solver) delete solver;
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

  if (p->QGET_DOUBLE(maxDt)) {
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
      solver = new rungeKutta4;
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

int dynamicSystem::addMechanism(mechanism *mech) {
  int i;
  int retval = 1;

  if (!mech) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism is NULL!\n");
    return 0;
  }

  if (mech->ds) {
    logError("dynamicSystem::addMechanism");
    logPrintf("  mechanism already belongs to dynamicSystem %p\n", mech->ds);
    logPrintf("  use dynamicSystem::removeMechanism() first\n");
    return 0;
  }

  if (mech->myConstraints->n || mech->numUConstraints() > 0 ||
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
  mechs.addPtr(mech);
  parentMechs.addPtr(mech);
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

int dynamicSystem::removeMechanism(mechanism *mech) {
  int i, j;
  int retval = 1;
  ptrList newParents;

  numDOFs = stateSize = -1;

  if (mech->ds != this) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism %p belongs to dynamicSystem %p,\n", mech, mech->ds);
    logPrintf("  not this one (%p)\n", this);
    return 0;
  }

#if DYNO_USE_CHECKS
  if (mech->parent == mech) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism's parent is itself\n");
    return 0;
  }
#endif

  if (!mech->parent) {
    ////////////////////////////////////////
    // no other parent mechanism to worry
    // about
    ////////////////////////////////////////

    if (mech->numChildren() == 0) {
      ////////////////////////////////////////
      // easy case; don't have to worry about
      // interactions with other mechanisms
      ////////////////////////////////////////
      if (!mech->deleteAllConstraints()) {
        logError("dynamicSystem::removeMechanism");
        logPrintf("  mechanism::deleteAllConstraints failed\n");
        return 0;
      }

      if (parentMechs.removePtr(mech) == -1) {
        logError("dynamicSystem::removeMechanism");
        logPrintf("  mechanism %p was not found in list of parent mechs\n");
        return 0;
      }

      if (mechs.removePtr(mech) == -1) {
        logError("dynamicSystem::removeMechanism");
        logPrintf("  mechanism %p was not found in list of mechs\n");
        return 0;
      }

    } else {
      ////////////////////////////////////////
      // have to take care of re-parenting
      // child mechanism
      ////////////////////////////////////////

      // first, delete relevant constraints from system
      ptrList parentConstraints(*mech->myConstraints);

      for (i = 0; i < parentConstraints.n; i++) {
        constraint *c = (constraint *)(parentConstraints(i));
        if (!mech->removeConstraintFromSystem(c)) {
          logError("dynamicSystem::removeMechanism");
          logPrintf("  mechanism::removeConstraintFromSystem() failed\n");
          logPrintf("  for constraint %s (%p)\n", c->className(), c);
          return 0;
        }
        // now we can delete the constraint, which will automatically
        // remove it from each relevant mechanism's list of constraints

        delete c;
      }
      parentConstraints.clear();

      // get remaining active constraints
      parentConstraints.merge(mech->uconstraints);
      parentConstraints.merge(mech->bconstraints);

      // clear parent for each of the children
      for (i = 0; i < mech->numChildren(); i++) {
        mech->getChild(i)->dynamicsDirty = -1;
        mech->getChild(i)->parent = NULL;
      }

      int foundChange = 0;

      do {
        // figure out which mechanisms will be the new parents
        for (i = 0; i < parentConstraints.n; i++) {
          constraint *c = (constraint *)parentConstraints(i);

          // look through all mechs affected by the constraint
          // for the one with the lowest parent mech
          mechanism *newParent = c->mech;
          while (newParent->parent) newParent = newParent->parent;

          if (c->otherMechs) {
            for (j = 0; j < c->otherMechs->n; j++) {
              mechanism *candidate = (mechanism *)(c->otherMechs->list[j]);
              if (candidate->parent) {
                if (candidate->parent < newParent) {
                  newParent = candidate->parent;
                  while (newParent->parent) newParent = newParent->parent;
                }
              } else {
                if (candidate < newParent) {
                  newParent = candidate;
                }
              }
            }
          }

          newParent->dynamicsDirty = -1;

          // now we've found the lowest mechanism currently linked
          // by constraints to any involved with this constraint.
          // next, set the parent for all of the current mechanism
          // to the new parent we've found

          if (c->mech != newParent) {
            foundChange = 1;
#if DYNO_USE_CHECKS
            if (c->mech == newParent) {
              logError("dynamicSystem::removeMechanism");
              logPrintf("setting %p->parent to %p\n", c, newParent);
              return 0;
            }
#endif
            c->mech->parent = newParent;
          }
          for (j = 0; j < c->otherMechs->n; j++) {
            mechanism *candidate = (mechanism *)(c->otherMechs->list[j]);
            if (candidate != newParent) {
              candidate->parent = newParent;
              foundChange = 1;
            }
          }
        }
      } while (foundChange);

      // at this point, all of the parent pointers are correctly set.
      // any of the mechanisms w/ parent == NULL become parents themselves

      for (i = 0; i < mech->numChildren(); i++) {
        mechanism *m = mech->getChild(i);
        if (m->parent == NULL) {
          // this one is a new parent
          parentMechs.addPtr(m);
          m->dynamicsDirty = -1;
        } else {
          // this one is a child; add it to its parent's list
          m->parent->addChild(m);
        }
      }
      mech->clearChildren();

      // finally, add all the constraints to the new systems
      for (i = 0; i < parentConstraints.n; i++) {
        constraint *c = (constraint *)parentConstraints(i);
        if (c->mech->parent) {
          if (!c->mech->parent->addConstraintToSystem(c, 1)) {
            logError("dynamicSystem::removeMechanism");
            logPrintf("  error re-adding constraint to system\n");
            retval = 0;
          }
        } else {
          // the constraint should be added to c->mech's system
          if (!c->mech->addConstraintToSystem(c, 1)) {
            logError("dynamicSystem::removeMechanism");
            logPrintf("  error re-adding constraint to system\n");
            retval = 0;
          }
        }
      }
    }

    // we're done; we've removed the constraints from the parent mechanism,
    // removed the children from the parent, reparented them, and re-added
    // the constraints.

  } else {
    ////////////////////////////////////////
    // the mechanism is a child mechanism;
    // remove it from parent
    ////////////////////////////////////////

    ptrList deadConstraints(*mech->myConstraints);

    for (i = 0; i < deadConstraints.n; i++) {
      constraint *c = (constraint *)(deadConstraints.list[i]);

      if (!mech->parent->removeConstraintFromSystem(c)) {
        logError("dynamicSystem::removeMechanism");
        logPrintf("  mechanism::removeConstraintFromSystem() failed\n");
        logPrintf("  for constraint %s (%p)\n", c->className(), c);
        retval = 0;
      }
      delete c;
    }

    mech->parent->removeChild(mech);
  }

  mech->ds = NULL;

  retval &= countDOFs();

  return retval;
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
      for (i = 0; i < c->otherMechs->n; i++) {
        m = (mechanism *)(c->otherMechs->list[i]);
        if (m->parent) {
          newParent = m->parent;
          break;
        }
      }
    }
    if (!newParent) {
      newParent = c->mech;
    }

    ptrList allMechs(*c->otherMechs);
    allMechs.addPtr(c->mech);

    for (i = 0; i < allMechs.n; i++) {
      m = (mechanism *)allMechs(i);

      if (m != newParent && m->parent != newParent) {
        // this mechanism's system needs to be reparented.

        // if this mech is a parent, it will no longer be; thus, we need
        // to remove it from the list of parent mechs
        if (!m->parent) parentMechs.removePtr(m);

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

int dynamicSystem::addObject(dynoObject *o) {
  int retval = 1;

  if (o->objType == CONSTRAINT) {
    retval = addConstraint((constraint *)o);

  } else if (o->objType == TIMER) {
    retval = addTimer((dynoTimer *)o);

  } else if (o->objType == LIMITER) {
    retval = addLimiter((dynoLimiter *)o);

  } else if (o->objType == INFLUENCE) {
    retval = addInfluence((dynoInfluence *)o);

  } else if (o->objType == COMPONENT) {
    retval = addComponent((dynoComponent *)o);

  } else {
    logError("dynamicSystem::addObject");
    logPrintf("  don't know what to do with object of type %s\n",
              o->className());
    return 0;
  }

  if (retval) {
    objects.addPtr(o);
    o->ds = this;
    retval &= countDOFs();
  } else {
    logError("dynamicSystem::addObject");
    logPrintf("  failed to add object %p (%s)\n", o, o->className());
  }

  return retval;
}

int dynamicSystem::deleteObject(dynoObject *o) {
  int retval = 1;

  if (o->objType == CONSTRAINT) {
    retval = deleteConstraint((constraint *)o);

  } else if (o->objType == TIMER) {
    retval = deleteTimer((dynoTimer *)o);

  } else if (o->objType == LIMITER) {
    retval = deleteLimiter((dynoLimiter *)o);

  } else if (o->objType == INFLUENCE) {
    retval = deleteInfluence((dynoInfluence *)o);

  } else if (o->objType == COMPONENT) {
    retval = deleteComponent((dynoComponent *)o);

  } else {
    logError("dynamicSystem::deleteObject");
    logPrintf("  don't know what to do with object of type %s\n",
              o->className());
    return 0;
  }

  objects.removePtr(o);
  if (!retval) {
    logError("dynamicSystem::deleteObject");
    logPrintf("  failed to delete object %p (%s)\n", o, o->className());
  }
  retval &= countDOFs();

  return retval;
}

int dynamicSystem::addConstraint(constraint *c) { return c->addToSystem(); }

int dynamicSystem::deleteConstraint(constraint *c) {
  int retval = 1;
  if (c->inSystem) retval = c->removeFromSystem();
  if (!retval) {
    logError("dynamicSystem::deleteConstraint");
    logPrintf("  removeFromSystem() failed.\n");
  }

  c->ds = NULL;
  delete c;

  return retval;
}

int dynamicSystem::setMechParent(mechanism *m, mechanism *newParent,
                                 constraint *ignore) {
  int i, j;

#if DYNO_USE_CHECKS
  if (m->parent && m->parent == newParent) {
    logError("setMechParent");
    logPrintf("re-visiting mechanism %p (parent = %p)\n", m, m->parent);
    return 0;
  }
#endif

  m->parent = newParent;
  if (!newParent) newParent = m;

  // recurse on all mechanisms connected to this one through a constraint,
  // except for those connected by 'ignore'

  for (i = 0; i < m->myConstraints->n; i++) {
    constraint *c = (constraint *)(m->myConstraints->list[i]);
    if (c == ignore || !c->otherMechs) continue;

    if (c->mech->parent == NULL && c->mech != m) {
      if (!setMechParent(c->mech, newParent, ignore)) {
        logError("setMechParent");
        logPrintf("  failed [1]\n");
        return 0;
      }
    }
#if DYNO_USE_CHECKS
    if (c->mech->parent != newParent) {
      logError("setMechParent");
      logPrintf("  found mechanism with parent = %p; should be NULL or %p\n",
                c->mech->parent, newParent);
      return 0;
    }
#endif

    if (c->otherMechs) {
      for (j = 0; j < c->otherMechs->n; j++) {
        mechanism *other = (mechanism *)(c->otherMechs->list[i]);
        if (other->parent == NULL && other != m) {
          if (!setMechParent(other, newParent, ignore)) {
            logError("setMechParent");
            logPrintf("  failed [2]\n");
            return 0;
          }
        }
#if DYNO_USE_CHECKS
        if (c->mech->parent && c->mech->parent != newParent) {
          logError("setMechParent");
          logPrintf("  found mech with parent = %p; should be NULL or %p\n",
                    c->mech->parent, newParent);
          return 0;
        }
#endif
      }
    }
  }

  return 1;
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
  if (!setMechParent(m, NULL, c)) {
    logError("dynamicSystem::removeConstraint");
    logPrintf("  setMechParent failed\n");
    return 0;
  }

  // now, all mechanisms have their parent set correctly

  for (i = 0; i < m->numChildren(); i++) {
    if (m->getChild(i)->parent == NULL) {
      // this one wasn't connected
      parentMechs.addPtr(m->getChild(i));

      if (!setMechParent(m->getChild(i), NULL, c)) {
        logError("dynamicSystem::removeConstraint");
        logPrintf("  setMechParent failed for parent = %p\n", m->getChild(i));
        return 0;
      }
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

  ptrList clist(*m->bconstraints);
  clist.merge(m->uconstraints);

  for (i = 0; i < clist.n; i++) {
    constraint *candidate = (constraint *)clist(i);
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

  for (i = 0; i < parentMechs.n; i++) {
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
  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < parentMechs.n; i++) {
    mechanism *m = getMech(i);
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

  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < objects.n; i++) {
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

  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < objects.n; i++) {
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
  return getState(&state(0));
}

int dynamicSystem::setState(const vector &state) {
  if (state.size() != stateSize) {
    logError("dynamicSystem::setState");
    logPrintf("  state vector has the wrong size (%d, should be %d)\n",
              state.size(), stateSize);
    return 0;
  }
  return setState(&state(0));
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::saveSignState(void)
//
//////////////////////////////////////////////////////////////////////
void dynamicSystem::saveSignState(void) {
  int i;

  for (i = 0; i < mechs.n; i++) {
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

  for (i = 0; i < mechs.n; i++) {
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

  for (i = 0; i < parentMechs.n; i++) {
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
  bzero(stateDot + offset, (stateSize - offset) * sizeof(double));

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

  for (i = 0; i < mechs.n; i++) {
    getMech(i)->acc = 0;
    getMech(i)->clearForceAccumulators();
  }
  for (i = 0; i < numInfluences(); i++) {
    retval &= getInfluence(i)->apply();
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynamicSystem::setAccelerationFromCommand\n");
  }
  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < parentMechs.n; i++) {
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

  for (i = 0; i < mechs.n; i++) {
    getMech(i)->printDynamics(printValue);
  }
}

//////////////////////////////////////////////////////////////////////
//
// object-related stuff
//
//////////////////////////////////////////////////////////////////////

dynoObject *dynamicSystem::getObjectByClassID(int classID, int derivedOk) {
  for (int i = 0; i < objects.n; i++) {
    dynoObject *c = getObject(i);
    if (c->isOfType(classID, derivedOk)) return c;
  }
  return NULL;
}

int dynamicSystem::getObjectsByClassID(int classID, ptrList *l, int derivedOk) {
  l->clear();
  for (int i = 0; i < objects.n; i++) {
    dynoObject *c = getObject(i);
    if (c->isOfType(classID, derivedOk)) l->addPtr(c);
  }
  return l->n;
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
          timer->ds = NULL;
          objects.removePtr(timer);
          timers.removePtr(i);
          delete timer;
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

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::addInfluence(dynoInfluence *inf)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::addInfluence(dynoInfluence *inf) {
  influences.addPtr(inf);
  inf->ds = this;

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::addInfluence: adding %p (%s)\n", inf,
              inf->className());
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::deleteInfluence(dynoInfluence *inf)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::deleteInfluence(dynoInfluence *inf) {
  if (influences.removePtr(inf) < 0) {
    logError("dynamicSystem::removeInfluence");
    logPrintf("  influence %p (%s) is not in list of influences\n", inf,
              inf->className());
    logPrintf("  inf->ds = %p; this = %p\n", inf->ds, this);
    return 0;
  }

  inf->ds = NULL;
  delete inf;

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::removeInfluence: removed %p (%s)\n", inf,
              inf->className());
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::addLimiter(dynoLimiter *inf)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::addLimiter(dynoLimiter *inf) {
  limiters.addPtr(inf);
  inf->ds = this;

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::addLimiter: adding %p (%s)\n", inf,
              inf->className());
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::deleteLimiter(dynoLimiter *inf)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::deleteLimiter(dynoLimiter *inf) {
  if (limiters.removePtr(inf) < 0) {
    logError("dynamicSystem::removeLimiter");
    logPrintf("  dynoLimiter %p (%s) is not in list of limiters\n", inf,
              inf->className());
    logPrintf("  inf->ds = %p; this = %p\n", inf->ds, this);
    return 0;
  }

  inf->ds = NULL;
  delete inf;

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynamicSystem::removeLimiter: removed %p (%s)\n", inf,
              inf->className());
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::addComponent(dynoComponent *c)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::addComponent(dynoComponent *c) {
  components.addPtr(c);
  c->ds = this;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynamicSystem::deleteComponent(dynoComponent *c)
//
//////////////////////////////////////////////////////////////////////
int dynamicSystem::deleteComponent(dynoComponent *c) {
  int retval = 1;

  if (c->ds != this) {
    logError("dynamicSystem::removeComponent");
    logPrintf("  %p (%s)'s dynamic system %p is not this one (%p)\n", c,
              c->className(), c->ds, this);
    retval = 0;
  }

  if (components.removePtr(c) == -1) {
    logError("dynamicSystem::removeComponent");
    logPrintf("  couldn't find dynoComponent %p (%s) in component list\n", c,
              c->className());
    retval = 0;
  }

  c->ds = NULL;
  delete c;

  return retval;
}

int dynamicSystem::addTimer(dynoTimer *timer) {
  timers.addPtr(timer);
  timer->ds = this;

  return 1;
}

int dynamicSystem::deleteTimer(dynoTimer *timer) {
  int retval = 1;

  if (timer->ds != this) {
    logError("dynamicSystem::deleteTimer");
    logPrintf("  %p (%s)'s dynamic system %p is not this one (%p)\n", timer,
              timer->className(), timer->ds, this);
    return 0;
  }
  if (timers.removePtr(timer) == -1) {
    logError("dynamicSystem::deleteTimer");
    logPrintf("  couldn't find dynoTimer %p (%s) in timer list\n", timer,
              timer->className());
    retval = 0;
  }

  timer->ds = NULL;
  delete timer;

  return retval;
}

double dynamicSystem::stepForward(double dt, int *error) {
  if (!solver) {
    solver = new rungeKutta4;
    solver->init(this);
    solver->maxDt = _maxDt;
    solver->verboseLevel = solverVerboseLevel;
  }

  double actualDt = solver->adaptiveStep(dt, error);
  _currentTime = solver->currentTime;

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

void dynoCleanup(void) {
  iTri::deleteFreeList();
  intersection::deleteFreeList();
  matrixSlice::deleteFreeList();
}
