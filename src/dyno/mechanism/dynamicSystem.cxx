#include <dynoLocal.h>
#pragma hdrstop
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>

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
  int i;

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
    logPrintf("  mechanism %p already has parent %p\n",
	      mech, mech->parent);
    return 0;
  }

  mech->ds = this;
  mech->parent = NULL;
  mechs->addPtr(mech);
  parentMechs->addPtr(mech);
  return 1;
}

int dynamicSystem::removeMechanism(mechanism *mech) {
  int i, j;
  int retval = 1;
  ptrList newParents;

  if (mech->ds != this) {
    logError("dynamicSystem::removeMechanism");
    logPrintf("  mechanism %p belongs to dynamicSystem %p,\n", mech, 
	      mech->ds);
    logPrintf("  not this one (%p)\n", this);
    return 0;
  }
  
  mech->ds = NULL;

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

      if (parentMechs->removePtr(mech) == -1) {
	logError("dynamicSystem::removeMechanism");
	logPrintf("  mechanism %p was not found in list of parent mechs\n");
	return 0;
      }

      if (mechs->removePtr(mech) == -1) {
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

	  // now we've found the lowest mechanism currently linked 
	  // by constraints to any involved with this constraint.
	  // next, set the parent for all of the current mechanism	
	  // to the new parent we've found 

	  if (c->mech != newParent) {
	    foundChange = 1;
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
	  parentMechs->addPtr(m);
	} else {
	  // this one is a child; add it to its parent's list
	  m->parent->children->addPtr(m);
	}
      }
      mech->children->clear();

      // finally, add all the constraints to the new systems
      for (i = 0; i < parentConstraints.n; i++) {
	constraint *c = (constraint *)parentConstraints(i);
	if (c->mech->parent) {
	  if (!c->mech->parent->addConstraintToSystem(c)) {
	    logError("dynamicSystem::removeMechanism");
	    logPrintf("  error re-adding constraint to system\n");
	    retval = 0;
	  }
	} else {
	  // the constraint should be added to c->mech's system
	  if (!c->mech->addConstraintToSystem(c)) {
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
    
    // FINISH
  }

  return 1;
}

int dynamicSystem::addConstraint(constraint *c) {
  // FINISH - do reparenting as appropriate
}

int dynamicSystem::removeConstraint(constraint *c) {
  // FINISH - do reparenting as appropriate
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

