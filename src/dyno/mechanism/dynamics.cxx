//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop

#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <svd.h>
#include <payload.h>
#include <dynoConstraint.h>
#include <dsolve.h>

extern void makeName(svAtom *s, const char *arrName, int index);   

static int limitCnt = 0, totalCnt = 0;

//////////////////////////////////////////////////////////////////////
//
// int configuration::initializeDynamics(void)
//
//////////////////////////////////////////////////////////////////////
int configuration::initializeDynamics(void) {
  int retval = 1;
  if (M) {
    if (dynamicVerboseLevel > SO_NONE) {
      logError("configuration::initializeDynamics");
      logPrintf("  error: configuration::initializeDynamics() "
		"has already been called.\n");
    }
    return 0;
  }

  M = new matrix(numDOFs, numDOFs);
  Minv = new matrix(numDOFs, numDOFs);
  T = new vector(numDOFs);
  V = new vector(numDOFs);
  accCmd = new vector(numDOFs);
  
  dynamicsFlagsDirty = 0;
  dynamicsDirty = 1;
  *T = 0;

  if (baseIsMobile()) {
    // base will call buildDynamicEqns() for serial chains attached to it
    if (!getBase()->buildDynamicEqns(numDOFs)) {
      if (dynamicVerboseLevel > SO_NONE) {
	logError("configuration::initializeDynamics");
	logPrintf("  %s::buildDynamicEqns() failed.\n", base->className());
      }
      return 0;
    }
  } else {
    for (int i = 0; i < chains->n; i++) {
      serialChain *c = getChain(i);

      if (!c->parent) {
	c->buildDynamicEqns(NULL, NULL, numDOFs);
      }
    }
  }

  if (constrainingModules) {
    for (int i = 0; i < constrainingModules->n; i++) { 
      module *m = (module *)(constrainingModules->list[i]);
      if (!m->addDynamicConstraints()) {
	if (dynamicVerboseLevel >= SO_ERRORS) {
	  logError("configuration::initializeDynamics");
	  logPrintf("%s->addConstraints returned 0.\n",
		    m->className());
	  retval = 0;
	}
      }
    }
  }

  if (addStaticJointFriction) {
    if (dynamicVerboseLevel >= SO_INFO) {
      logPrintf("adding stiction constraints\n");
    }
    if (!addJointStictionConstraints()) {
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("configuration::initializeDynamics");
	logPrintf("addJointStictionConstraints() failed.\n");
	return 0;
      }
    }
  }

  if (::addJointLimitConstraints) {
    if (dynamicVerboseLevel >= SO_INFO) {
      logPrintf("adding joint limit constraints\n");
    }
    if (!addJointLimitConstraints()) {
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("configuration::initializeDynamics");
	logPrintf("addJointLimitConstraints() failed.\n");
	return 0;
      }
    }
  }

  if (dynamicVerboseLevel >= SO_DEBUG) {
    printDynamics(0);
    printDynamicsFlags();
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
void configuration::freeDynamicEqns(void) {
  if (M) delete M;
  if (Minv) delete Minv;
  if (T) delete T;
  if (V) delete V;
  if (accCmd) delete accCmd;
  if (cs) delete cs;

  if (dynamicVerboseLevel >= SO_INFO) {
    logPrintf("limitCnt: %d  totalCnt: %d\n", limitCnt, totalCnt);
  }

  M = Minv = NULL;
  T = V = accCmd = NULL;

  if (base && base->isBase()) getBase()->freeDynamicEqns(); 

  for (int i = 0; i < chains->n; i++) {
    serialChain *c = getChain(i);
    c->freeDynamicEqns();
  }
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
void configuration::printDynamics(int printValue) {
  if (baseIsMobile()) {
    logPrintf("### base ###\n");
    getBase()->sv->print(printValue);
  }
  for (int i = 0; i < numChains(); i++) {
    logPrintf("### chain %d ###\n", i);
    getChain(i)->sv->print(printValue);
  }
}

void configuration::printDynamicsFlags(void) {
  if (baseIsMobile()) {
    logPrintf("### base ###\n");
    getBase()->sv->printFlags();
  }
  for (int i = 0; i < numChains(); i++) {
    logPrintf("### chain %d ###\n", i);
    getChain(i)->sv->printFlags();
  }
}

void configuration::printDynamicsDirty(void) {
  if (baseIsMobile()) {
    logPrintf("### base ###\n");
    getBase()->sv->printDirty();
  }
  for (int i = 0; i < numChains(); i++) {
    logPrintf("### chain %d ###\n", i);
    getChain(i)->sv->printDirty();
  }
}

//////////////////////////////////////////////////////////////////////
//
// void configuration::saveConstraintForces(void)
//
//////////////////////////////////////////////////////////////////////
void configuration::saveConstraintForces(void) {
  int i;

  if (cs) {
    for (i = 0; i < numBConstraints(); i++) {
      getBConstraint(i)->saveState(cs->f);
    }
    
    for (i = 0; i < numUConstraints(); i++) {
      getUConstraint(i)->saveState(cs->f);
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
// int configuration::addConstraint(constraint *dc)
//
//////////////////////////////////////////////////////////////////////
int configuration::addConstraint(constraint *dc) {
  if (!dc->createConstraintEquations()) {
    if (dynamicVerboseLevel >= SO_ERRORS) {
      logError("configuration::addConstraint");
      logPrintf("constraint %p (%s)->createConstraintEquations() " 
		"returned 0.\n", dc, dc->className());
    }
    return 0;
  } 

  if (constraintVerboseLevel >= dc->verboseLevel) {
    dc->verboseLevel = constraintVerboseLevel;
  }

  if (IS_OF_TYPE(dc, bconstraint, 1)) {
    bconstraints->addPtr(dc);
    constraintDOFs += dc->dim();
  } else {
    uconstraints->addPtr(dc);
  }

  dynamicsDirty = -1;       // must resize 
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
int configuration::removeConstraint(constraint *dc) {
  if (IS_OF_TYPE(dc, bconstraint, 1)) {
    if (bconstraints->removePtr(dc) == -1) {
      if (dynamicVerboseLevel >= SO_WARNINGS) {
	logWarning("configuration::removeConstraint");
	logPrintf("  bconstraint %p (%s) not found.\n", dc->className());
      }
      return 0;
    }
  } else {
    if (uconstraints->removePtr(dc) == -1) {
      if (dynamicVerboseLevel >= SO_WARNINGS) {
	logWarning("configuration::removeConstraint");
	logPrintf("  uconstraint %p (%s) not found.\n", dc,
		  dc->className()); 
      }
      return 0;
    }
  }

  if (!dc->deleteConstraintEquations()) {
    if (dynamicVerboseLevel >= SO_ERRORS) {
      logError("configuration::removeConstraint");
      logPrintf("constraint %p (%s)->deleteConstraintEquations() return 0.\n",
		dc, dc->className());
    }
    return 0;
  }

  dynamicsDirty = -1;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
void configuration::updateAfterImpulse(vector *TmV) {
  int i, j;
  serialChain *c;

  ////////////////////////////////////////
  // set dirty flags and dynamic values
  ////////////////////////////////////////
  if (baseIsMobile()) {
    getBase()->sv->setDirtyFlags();
    getBase()->setDynamicValues(0);
  } else {
    for (i = 0; i < chains->n; i++) {
      c = getChain(i);
      if (!c->parent) c->setDynamicValues(0);
      c->sv->setDirtyFlags();
    }
  }

  for (i = 0; i < numBConstraints(); i++) {
    getBConstraint(i)->setDirtyFlags();
    getBConstraint(i)->setDynamicValues();
  }

  for (i = 0; i < numUConstraints(); i++) {
    getUConstraint(i)->setDirtyFlags();
    getUConstraint(i)->setDynamicValues(); 
  }

  if (constrainingModules) {
    for (i = 0; i < constrainingModules->n; i++) {
      module *m = (module *)(constrainingModules->list[i]);
      if (!m->updateConstraintDynamicValues()) {
	if (dynamicVerboseLevel >= SO_ERRORS) {
	  logError("configuration::computeDynamics");
	  logPrintf("%s->updateConstraintDynamicValues returned 0.\n",
		    m->className());
	}
      }
    }
  }

  ////////////////////////////////////////
  // call eval() for svals - only constant
  // terms
  ////////////////////////////////////////
  if (baseIsMobile()) {
    svBaseContext *sv = getBase()->sv;
    if (constraintVerboseLevel >= SO_DEBUG) {
      logPrintf("Ldot before impulse");
      triple Ldot = sv->N->collapse(*accCmd);
      PRINT_TRIPLE(Ldot);
    }
    sv->eval(1);
    if (constraintVerboseLevel >= SO_DEBUG) {
      logPrintf("Ldot after impulse");
      triple Ldot = sv->N->collapse(*accCmd);
      PRINT_TRIPLE(Ldot);
    }

    (*V)(0) = sv->f->v[0][0];
    (*V)(1) = sv->f->v[1][0];
    (*V)(2) = sv->f->v[2][0];
    (*V)(3) = sv->n->v[0][0];
    (*V)(4) = sv->n->v[1][0];
    (*V)(5) = sv->n->v[2][0];
  }  

  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    if (locked && !computeLockedTorques) c->sv->eval(1, locked+c->offset);
    else c->sv->eval(1, NULL);
  }

  for (i = 0; i < numBConstraints(); i++) getBConstraint(i)->eval(1);
  for (i = 0; i < numUConstraints(); i++) getUConstraint(i)->eval(1);

  ////////////////////////////////////////
  // update V, Vc, TmV
  ////////////////////////////////////////
  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      svScalarResult *torqueV = c->sv->torque[j];
      
      if (c->getJoint(j)->locked == 0) (*V)(j+c->offset) = torqueV->v[0];
      else (*V)(j+c->offset) = 0;
    }
  }

  if (constraintDOFs > 0) {
    for (i = 0; i < numBConstraints(); i++) {
      bconstraint *dc = getBConstraint(i);
      
      for (j = 0; j < dc->dim(); j++) {
	const double *d = dc->getCoefficients(j);
	(*Vc)(dc->index()+j) = d[0]; 
      }
    }
  }

  dynamicsDirty = 0;
  
  if (TmV) *TmV = *T - *V;
  *accCmd = *Minv * (*TmV);
  /*
  if (!doLUD(*M, *accCmd, *TmV, locked)) {
    if (dynamicVerboseLevel >= SO_ERRORS) {
      logError("configuration::updateAfterImpulse");
      logPrintf("  doLUD failed.\n");
      PRINT_MATRIX(*M);
      PRINT_VECTOR(*TmV);
    }
  }
  */
}

int configuration::addJointLimitConstraints(void) {
  int i, j;
  
  for (i = 0; i < numChains(); i++) {
    serialChain *c = getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      joint *jt = c->getJoint(j);
      if (jt->useLimits) {
	limitConstraint *lc = new limitConstraint(this, c, j);
	if (!addConstraint(lc)) {
	  logError("configuration::addJointLimitConstraints");
	  logPrintf("  addConstraint() failed for limit constraint\n");
	  logPrintf("  chain = %d  joint = %d\n", i, j);
	  return 0;
	}
	lc->verboseLevel = constraintVerboseLevel;
      }
    }
  }
  return 1;
}

int configuration::addJointStictionConstraints(void) {
  int i, j;
  
  for (i = 0; i < numChains(); i++) {
    serialChain *c = getChain(i);
    for (j = 0; j < c->numJoints(); j++) {
      joint *jt = c->getJoint(j);
      if (jt->stiction() > 0) {
	jointStictionConstraint *lc = 
	  new jointStictionConstraint(this, c, j, jt->stiction());
	if (!addConstraint(lc)) {
	  logError("configuration::addJointStictionConstraints");
	  logPrintf("  addConstraint() failed for stiction constraint\n");
	  logPrintf("  chain = %d  joint = %d\n", i, j);
	  return 0;
	}
	lc->verboseLevel = constraintVerboseLevel;
      }
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
void configuration::computeDynamics(void) { 
  int i, j;
  serialChain *c;
  triple baseAcceleration = 0;
  triple baseOmega = 0;
  triple baseOmegaDot = 0;


  if (!M) initializeDynamics();
  
  if (dynamicsDirty == -1) {
    // constraints have been added, or dynamics eqns have otherwised changes
    // first, compute new dimension of dyn eqns;
    int oldConstraintDOFs = constraintDOFs;
    
    constraintDOFs = 0;

    // add DOFs for constraints
    for (i = 0; i < numBConstraints(); i++) {
      constraintDOFs += getBConstraint(i)->dim();
    }

    if (dynamicVerboseLevel >= SO_DEBUG) {
      logPrintf("numDOFs: %d\n", numDOFs);
      logPrintf("constraintDOFs: %d\n", constraintDOFs);
    }    

    // resize svContexts (including base)
    //if (baseIsMobile()) getBase()->sv->resize(newSize);
    for (i = 0; i < numChains(); i++) {
      c = getChain(i);
      //c->sv->resize(newSize);
    }

    // resize constraints and set offsets
    int idx = 0;
    for (i = 0; i < numBConstraints(); i++) {
      bconstraint *bc = getBConstraint(i);
      //bc->resize(newSize);
      bc->setIndex(idx);
      idx += bc->dim();
    }
    for (i = 0; i < numUConstraints(); i++) {
      uconstraint *uc = getUConstraint(i);
      //uc->resize(newSize);
      uc->setIndex(idx);
      idx += uc->dim();
    }

    dynamicsDirty = 1;

    if (constraintDOFs > 0) {
      //
      // allocate or resize matrices used for constraints
      //
      if (Mc) Mc->resize(numDOFs, constraintDOFs);
      else Mc = new matrix(numDOFs, constraintDOFs);
      if (Ec) Ec->resize(constraintDOFs, numDOFs+constraintDOFs);
      else Ec = new matrix(constraintDOFs, numDOFs+constraintDOFs);
      if (accFCmd) accFCmd->resize(numDOFs + constraintDOFs);
      else accFCmd = new vector(numDOFs + constraintDOFs);
      if (Vc) Vc->resize(constraintDOFs);
      else Vc = new vector(constraintDOFs);

      if (constraintDOFs != oldConstraintDOFs) {
	if (dynamicVerboseLevel >= SO_DEBUG) {
	  logPrintf("resizing constraint matrices: \n");
	  logPrintf("Mc = %d x %d\n", Mc->nrows(), Mc->ncols());
	  logPrintf("Ec = %d x %d\n", Ec->nrows(), Ec->ncols());
	  logPrintf("accFCmd = %d\n", accFCmd->size());
	  logPrintf("Vc = %d\n", Vc->size());
	}
      }
    }

    if (locked) {
      int *newLocked = new int[numDOFs+constraintDOFs];
      bzero(newLocked, (numDOFs+constraintDOFs)*sizeof(int));
      bcopy(locked, newLocked, numDOFs*sizeof(int));
      delete [] locked;
      locked = newLocked;
    }
  }

  if (dynamicsFlagsDirty) {
    dynamicsFlagsDirty = 0;
    if (dynamicVerboseLevel >= SO_ULTRASPEW) {
      logPrintf("**** Dynamics flags dirty--setting dirty ****\n");
      logPrintf("  before:\n");
      printDynamicsDirty();
    }

    //
    // set dirty flags
    //
    if (baseIsMobile()) getBase()->sv->setDirtyFlags();
    for (i = 0; i < chains->n; i++) {
      getChain(i)->sv->setDirtyFlags();
    }

    for (i = 0; i < bconstraints->n; i++) {
      getBConstraint(i)->setDirtyFlags();
    }
    for (i = 0; i < uconstraints->n; i++) {
      getUConstraint(i)->setDirtyFlags();
    }

    if (dynamicVerboseLevel >= SO_ULTRASPEW) {
      logPrintf("**** after setting dirty flags: ****\n");
      printDynamicsDirty();
    }

    //
    // update flags
    //
    for (i = chains->n-1; i >= 0; i--) {
      if (dynamicVerboseLevel >= SO_DEBUG) {
	logPrintf("### updating chain %d flags ###\n", i);
      }
      getChain(i)->sv->updateFlags();
    }
    if (dynamicVerboseLevel >= SO_DEBUG) {
      logPrintf("### updating base flags ###\n");
    }
    if (baseIsMobile()) getBase()->sv->updateFlags();
    for (i = 0; i < bconstraints->n; i++) {
      getBConstraint(i)->updateFlags();
    }
    for (i = 0; i < uconstraints->n; i++) {
      getUConstraint(i)->setDirtyFlags();
    }

    // equations have changed, so recompute dynamics
    dynamicsDirty = 1;
  }

  if (!dynamicsDirty) return;

  inverseIsCurrent = 0;
   
  if (baseIsMobile()) {
    getBase()->sv->baseAcceleration->set(0/*baseAcceleration*/);
    getBase()->sv->baseOmegaDot->set(0/*baseOmegaDot*/);
    getBase()->sv->setDirtyFlags();
    getBase()->setDynamicValues(0/*baseOmega*/);
  } else {
    for (i = 0; i < chains->n; i++) {
      c = getChain(i);
      if (!c->parent) { 
	c->sv->baseAcceleration->set(0/*baseAcceleration*/);
	c->sv->baseOmegaDot->set(0/*baseOmegaDot*/);
	c->setDynamicValues(0/*baseOmega*/);
      }
      c->sv->setDirtyFlags();
    }
  }

  for (i = 0; i < chains->n; i++) {
    getChain(i)->sv->setDirtyFlags();
  }

  for (i = 0; i < numBConstraints(); i++) {
    getBConstraint(i)->setDirtyFlags();
    getBConstraint(i)->setDynamicValues();
  }

  for (i = 0; i < numUConstraints(); i++) {
    getUConstraint(i)->setDirtyFlags();
    getUConstraint(i)->setDynamicValues(); 
  }

  if (constrainingModules) {
    for (i = 0; i < constrainingModules->n; i++) {
      module *m = (module *)(constrainingModules->list[i]);
      if (!m->updateConstraintDynamicValues()) {
	if (dynamicVerboseLevel >= SO_ERRORS) {
	  logError("configuration::computeDynamics");
	  logPrintf("%s->updateConstraintDynamicValues returned 0.\n",
		    m->className());
	}
      }
    }
  }

  if (baseIsMobile()) {
    svBaseContext *sv = getBase()->sv;
    sv->eval();
    double *arr = M->elem();

    bcopy(sv->f->v[0]+1, arr, numDOFs*sizeof(double)); arr += numDOFs;
    bcopy(sv->f->v[1]+1, arr, numDOFs*sizeof(double)); arr += numDOFs;
    bcopy(sv->f->v[2]+1, arr, numDOFs*sizeof(double)); arr += numDOFs;
    bcopy(sv->n->v[0]+1, arr, numDOFs*sizeof(double)); arr += numDOFs;
    bcopy(sv->n->v[1]+1, arr, numDOFs*sizeof(double)); arr += numDOFs;
    bcopy(sv->n->v[2]+1, arr, numDOFs*sizeof(double)); 

    (*V)(0) = sv->f->v[0][0];
    (*V)(1) = sv->f->v[1][0];
    (*V)(2) = sv->f->v[2][0];
    (*V)(3) = sv->n->v[0][0];
    (*V)(4) = sv->n->v[1][0];
    (*V)(5) = sv->n->v[2][0];

    if (dynamicVerboseLevel >= SO_SUPER_ULTRA_MEGA_TURBO_SPEW) {
      logPrintf("\n### base ###\n", i);
      sv->print(0);
      sv->print(1);
      sv->printFlags();
    }
  }  

  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    if (locked && !computeLockedTorques) { 
      c->sv->eval(0, locked+c->offset);
    } else {
      c->sv->eval(0, NULL);
    }
    if (dynamicVerboseLevel >= SO_SUPER_ULTRA_MEGA_TURBO_SPEW) {
      logPrintf("\n### chain %d ###\n", i);
      c->sv->print(0);
      c->sv->print(1);
      c->sv->printFlags();
    }
  }

  for (i = 0; i < numBConstraints(); i++) {
    getBConstraint(i)->eval();
  }

  for (i = 0; i < numUConstraints(); i++) {
    getUConstraint(i)->eval();
  }

  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    double *arr = M->elem() + c->offset*numDOFs;

    for (j = 0; j < c->numJoints(); j++, arr += numDOFs) {
      svScalarResult *torqueV = c->sv->torque[j];
      
      if (c->getJoint(j)->locked == 0) {
	(*V)(j+c->offset) = torqueV->v[0];
	// copy row
	bcopy(torqueV->v+1, arr, numDOFs*sizeof(double));
      } else {
	// zero it
	bzero(arr, numDOFs*sizeof(double));
	(*V)(j+c->offset) = 0;
      }
    }
  }

  if (dynamicVerboseLevel >= SO_SUPER_ULTRA_MEGA_TURBO_SPEW) {
    printDynamics(1);
  }
  if (constraintDOFs > 0) {
    // have to fill in the matrices for constraints
    // Ec has constraintDOFs rows, (numDOFs+constraintDOFs) cols
    // Mc is the transpose of the first numDOFs cols of Ec
    int rowSize = numDOFs + constraintDOFs;

    for (i = 0; i < numBConstraints(); i++) {
      bconstraint *dc = getBConstraint(i);
      
      // arr = starting address of appropriate row in Ec
      double *arr = Ec->elem() + (dc->index())*rowSize;

      for (j = 0; j < dc->dim(); j++, arr += rowSize) { 
	const double *d = dc->getCoefficients(j);
	
	(*Vc)(dc->index()+j) = d[0]; 
	bcopy(d+1, arr, numDOFs*sizeof(double)); // was rowSize
      }
    }
    for (i = 0; i < Mc->nrows(); i++) {
      for (j = 0; j < Mc->ncols(); j++) {
	(*Mc)(i, j) = -(*Ec)(j, i);
      }
    }
  }

  dynamicsDirty = 0;
}

//////////////////////////////////////////////////////////////////////
//
//  void configuration::computeAccelerationFromTorque(double *stateDot)
//
//    uses current dynamic info (M, V, T) to compute acceleration.  computes
//    Minv if it hasn't been updated already
//
//////////////////////////////////////////////////////////////////////
int configuration::computeAccelerationFromTorque(vector &Tcmd,
						 double *state,
						 double *stateDot,
						 int &appliedImpulse) {
  vector *accPtr = accCmd;
  int i;
  int retval = 1;
  vector TmV = Tcmd - *V;
  int applyUConstraints = 0;
  *T = Tcmd;

  if (dynamicsDirty) computeDynamics();
  appliedImpulse = 0;

  for (i = 0; i < uconstraints->n; i++) {
    if (getUConstraint(i)->active) applyUConstraints = 1;
  }
  for (i = 0; i < bconstraints->n; i++) {
    bconstraint *bc = getBConstraint(i);
    if (bc->active && (bc->hasForceLimits())) {
      // we'll need to go through the whole constraint satisfaction deal
      // now.  sigh.
      applyUConstraints = 1;
    }
  }

  if (constraintDOFs > 0 && !applyUConstraints) {
    if (doSVD2(*M, *Mc, *Ec, *accFCmd, TmV, -*Vc, locked) == -1) {
      logWarning("configuration::computeAccelerationFromTorque");
      logPrintf("doSVD2 failed\n");
    }
    accPtr = accFCmd;
    bcopy(&(*accFCmd)(0), &(*accCmd)(0), numDOFs*sizeof(double));
  } else if (applyUConstraints) {
    // we'll need Minv later, so compute it now and use it
    if (!inverse(*Minv, *M, locked)) {
      logError("configuration::computeAccelerationFromTorque");
      logPrintf("  singular mass matrix!\n");
      PRINT_MATRIX(*M);
      return 0;
    }
    if (locked) {
      // need to zero the rows of Minv corresponding to locked DOFs	
      for (i = 0; i < numDOFs + constraintDOFs; i++) {
	if (locked[i]) Minv->clearRow(i);
      }
    }
    *accCmd = *Minv*TmV;
    inverseIsCurrent = 1;
  } else {
    // don't need Minv, so use LUD
    if (!doLUD(*M, *accCmd, TmV, locked)) {
      logError("configuration::computeAccelerationFromTorque");
      logPrintf("  singular mass matrix!\n");
      PRINT_MATRIX(*M);
      return 0;
    }
  }
  if (applyUConstraints) {
    if (!inverseIsCurrent) {
      if (inverse(*Minv, *M, locked)) {
	inverseIsCurrent = 1;
	if (locked) {
	  // need to zero the rows of Minv corresponding to locked DOFs	
	  for (i = 0; i < numDOFs + constraintDOFs; i++) {
	    if (locked[i]) Minv->clearRow(i);
	  }
	}
      }
    }
    if (inverseIsCurrent) {
      if (!cs) {
	if (constraintUseDonlp2) {
	  cs = new donlpSolver(this);
	} else {
	  cs = new constraintSolver(this);
	}
      }
      cs->verboseLevel = constraintVerboseLevel;
      if (constraintVerboseLevel >= SO_DEBUG && constraintDOFs > 0) {
	logPrintf("matrices from doSVD:\n");
	PRINT_MATRIX(*Mc);
	PRINT_MATRIX(*Ec);
      }
      int temp;
      if (constraintUseIter) {
	temp = cs->computeForcesIter(bconstraints, uconstraints, TmV, 
				     appliedImpulse);
      } else {
	temp = cs->computeForces(bconstraints, uconstraints, TmV, 
				 appliedImpulse);
      }
	
      if (!temp) {
	if (dynamicVerboseLevel >= SO_ERRORS) {
	  logError("configuration::computeAcclerationFromTorque");
	  logPrintf("  constraintSolver::computeForces() failed.\n");
	  logPrintf("  ignoring uconstraints.\n");
	}
	retval = 0;
      }
    } else {
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("configuration::computeAcclerationFromTorque");
	logPrintf("  inverse(Minv, M) failed.\n");
	logPrintf("  ignoring uconstraints.\n");
      }
      retval = 0;
    }
  }    


  if (dynamicVerboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(Tcmd);
    PRINT_VECTOR(*V);
    PRINT_VECTOR(TmV);
    PRINT_VECTOR(*accCmd);
    VPRINT_MATRIX(*M, 3);

    if (constraintDOFs > 0) {
      PRINT_VECTOR(*Vc);
      VPRINT_MATRIX(*Mc, 3);
      VPRINT_MATRIX(*Ec, 3);
      if (!applyUConstraints) {
	PRINT_VECTOR(*accFCmd);
	PRINT_VECTOR(*Ec*(*accFCmd));
      }
      PRINT_VECTOR(*Vc);
    }
  }

  if (stateDot) { 
    // copy base stateDot
    if (baseIsMobile()) {
      svBaseContext *sv = getBase()->sv;
      triple Ldot = sv->N->collapse(*accCmd);

      quaternion qdot = 0.5*quaternion(0, sv->omega)*getBase()->root->Q;

      if (appliedImpulse) {
	// also need to copy adjusted velocity into state
	triple L = getBase()->root->I * sv->omega;
	for (i = 0; i < 3; i++) {
	  state[i+stateSize] = sv->xDot(i);
	  state[i+stateSize+3] = L(i);
	}
	if (constraintVerboseLevel >= SO_DEBUG) {
	  logPrintf("base stateDot:\n");
	  PRINT_TRIPLE(sv->xDot);
	  PRINT_TRIPLE(sv->omega);
	  PRINT_QUATERNION(qdot);
	  PRINT_TRIPLE(Ldot);
	}
      }
 
      // copy xdot, xdotdot, Ldot
      for (i = 0; i < 3; i++) {
	stateDot[i] = sv->xDot(i);
	stateDot[i+stateSize] = (*accPtr)(i);
	stateDot[i+stateSize+3] = Ldot(i);
      }
      
      // copy qdot
      stateDot[3] = qdot.r;
      stateDot[4] = qdot.i;
      stateDot[5] = qdot.j;
      stateDot[6] = qdot.k;

      stateDot[stateSize+6] = 0; // was 7
    }

    // copy chain stateDot
    for (i = 0; i < chains->n; i++) {
      serialChain *c = getChain(i);

      int stateOffset = c->stateOffset;
      int size = c->joints->n * sizeof(double);
#if 0
      for (j = 0; j < c->numJoints(); j++) {
	if (c->getJoint(j)->locked) {
	  c->sv->thetaDot[j] = 0;
	  (*accCmd)(c->offset+j) = 0;
	}
      }
#endif
      bcopy(c->sv->thetaDot, stateDot + stateOffset, size);
      bcopy(&(*accPtr)(c->offset), stateDot + stateOffset + stateSize, size);
      if (appliedImpulse) {
	bcopy(c->sv->thetaDot, state + stateOffset + stateSize, size);
      }
    }
    if (appliedImpulse && constraintVerboseLevel >= SO_DEBUG) { 
      logPrintf("stateDot after impulse: \n");
      for (i = 0; i < stateSize; i++) {
	logPrintf("%.3f ", stateDot[i]);
      }
      logPrintf("\n");
      for (; i < stateSize*2; i++) {
	logPrintf("%.3f ", stateDot[i]);
      }
      logPrintf("\n");
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
//  void configuration::setAcclerationFromCmd(double *stateDot)
//
//////////////////////////////////////////////////////////////////////
void configuration::setAccelerationFromCmd(vector &AccCmd, double *stateDot) {
  int i;

  if (accCmd) *accCmd = AccCmd;

  if (stateDot) { 
    if (baseIsMobile()) {
      triple &omega = mech->root->omega;
      quaternion qdot = 0.5*quaternion(0, omega)*getBase()->root->Q;
      triple Ldot = 
	getBase()->computeLdot(omega, triple(AccCmd(3), AccCmd(4), AccCmd(5)));
 
      // copy xdot, xdotdot, Ldot
      for (i = 0; i < 3; i++) {
	stateDot[i] = mech->root->v(i); 
	stateDot[i+stateSize] = AccCmd(i);
	stateDot[i+stateSize+3] = Ldot(i);
      }
      stateDot[stateSize+7] = 0;
      
      // copy qdot
      stateDot[3] = qdot.r;
      stateDot[4] = qdot.i;
      stateDot[5] = qdot.j;
      stateDot[6] = qdot.k;
    }

    // copy chain stateDot
    for (i = 0; i < chains->n; i++) {
      serialChain *c = getChain(i);

      int stateOffset = c->stateOffset;
      int size = c->joints->n * sizeof(double);
#if 0
      for (j = 0; j < c->numJoints(); j++) {
	if (c->getJoint(j)->locked) {
	  c->sv->thetaDot[j] = 0;
	  (AccCmd)(c->offset+j) = 0;
	}
      }
#endif
      bcopy(&c->vel(0), stateDot + stateOffset, size);
      bcopy(&AccCmd(c->offset), stateDot + stateOffset + stateSize, size);
    }
  }
}
 
//////////////////////////////////////////////////////////////////////
//
//  int configuration::limitTorques(vector &Tcmd) {
//
//////////////////////////////////////////////////////////////////////
int configuration::limitTorques(vector &Tcmd) {
  int i, j; 
  serialChain *c;
  int limited = 0;

  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    
    for (j = 0; j < c->numJoints(); j++) {
      double t = Tcmd(c->offset+j);
      double vel = c->vel(j);

      if (vel >= 0) {  // positive velocity
	if (t > 0) {   // accelerating
	  double max = c->maxTorque(j, vel);
	  if (t > max) { 
	    t = max; 
	    limited = 1; 
	  }
	} else {       // braking
	  double max = -c->maxTorque(j, -vel);
	  if (t < max) {
	    t = max;
	    limited = 1;
	  }
	}
      } else {         // negative velocity
	if (t < 0) {   // accelerating
	  double max = -c->maxTorque(j, -vel);
	  if (t < max) {  // note: t and max are negative here
	    t = max;
	    limited = 1;
	  }
	} else {       // braking
	  double max = c->maxTorque(j, vel);
	  if (t > max) {  
	    t = max;
	    limited = 1;
	  }
	}
      }
      Tcmd(c->offset+j) = t;
      c->getJoint(j)->torque = t;
      if (limited) limitCnt++;
    }
  }

  if (limited && dynamicVerboseLevel >= SO_DEBUG) {
    logPrintf("limited torques.\n");
    fflush(stdout);
    PRINT_VECTOR(Tcmd);
  }
  return limited;
}

//////////////////////////////////////////////////////////////////////
//
// int configuration::checkViolations(void)
//   returns -1 if any constraints are violated
//   returns 1 if no constraints are violated or on the edge
//   returns 0 otherwise (i.e. if one or more constraints are on 
//     the edge, but none are violated)
//
//////////////////////////////////////////////////////////////////////
int configuration::checkViolations(void) {
  int i;
  int retval = 1;
  int temp;
  
  for (i = 0; i < numBConstraints(); i++) {
    bconstraint *bc = getBConstraint(i);
    if (!bc->active) continue;
    temp = bc->violated();
    if (temp < retval) retval = temp;
    if (retval < 0) {
      //logPrintf("%s violated\n", bc->className());
      return -1;
    }
  }

  for (i = 0; i < numUConstraints(); i++) {
    constraint *c = getUConstraint(i);
    temp = c->violated();
    if (temp < retval) retval = temp;
    if (retval < 0) {
      //logPrintf("%s violated\n", c->className());
      return -1;
    }
  }
  
  return retval;
}

void printDirty(configuration *cfg) {
  cfg->printDynamicsDirty();
}


//////////////////////////////////////////////////////////////////////
//
//  void serialChain::buildDynamicEqns(svTriple *baseAcceleration,
//                                     svTriple *baseOmegaDot,
//                                     int totalJoints)
//
//////////////////////////////////////////////////////////////////////
void serialChain::buildDynamicEqns(svTriple *baseAcceleration,
				   svTriple *baseOmegaDot,
				   int totalJoints) {
  int i, j;
  serialChain *child;
  if (!sv) sv = new svContext(links->n, totalJoints, endPoints->n);
  
  if (baseAcceleration) {
    sv->baseAcceleration = baseAcceleration;
    sv->baseOmegaDot = baseOmegaDot;
    sv->baseAcceleration->ref();
    sv->baseOmegaDot->ref();
  } else {
    sv->baseAcceleration = new svTriple(sv->nj);
    sv->baseAcceleration->name = "baseAcceleration";
    sv->baseAcceleration->clear();
    sv->baseAcceleration->ref();
    sv->baseAcceleration->flags[0] = 1;

    sv->baseOmegaDot = new svTriple(sv->nj);
    sv->baseOmegaDot->name = "baseOmegaDot";
    sv->baseOmegaDot->clear();
    sv->baseOmegaDot->ref();
    sv->baseOmegaDot->flags[0] = 1;

    baseAcceleration = sv->baseAcceleration;
    baseOmegaDot = sv->baseOmegaDot;                                        
  }

  for (i = 0; i < joints->n; i++) {
    sv->thetaDotDot[i]->flags[i+offset+1] = 1;
    sv->thetaDotDot[i]->v[i+offset+1] = 1;
  }

  for (i = 0; i < endPoints->n; i++) {
    endPointRec *pt = getEndPoint(i);

    sv->toolTorque[i] = new svTripleResult(sv->nj);
    sv->toolForce[i] = new svTripleResult(sv->nj);

    sv->payloadTorque[i] = new svTripleResult(sv->nj);
    sv->payloadForce[i] = new svTripleResult(sv->nj);

    sv->appliedTorque[i] = new svTriple(sv->nj);
    sv->appliedForce[i] = new svTriple(sv->nj);
    sv->appliedTorque[i]->set(0);  // to get the flags right
    sv->appliedForce[i]->set(0);

    sv->toolForce[i]->ref();
    sv->toolTorque[i]->ref();
    sv->payloadForce[i]->ref();
    sv->payloadTorque[i]->ref();
    sv->appliedForce[i]->ref();
    sv->appliedTorque[i]->ref();

    // now, need to allocate appropriate toolForce/TorqueSum variables,
    // which will contain all forces/torques from endpoints attached
    // to link j
    j = pt->linkIndex;
    if (!sv->toolForceSum[j]) {
      sv->toolForceSum[j] = new svTripleResult(sv->nj);
      sv->toolForceSum[j]->ref();
    }

    if (!sv->toolTorqueSum[j]) {
      sv->toolTorqueSum[j] = new svTripleResult(sv->nj);
      sv->toolTorqueSum[j]->ref();
    }

    makeName(sv->toolForceSum[j], "toolForceSum", j);
    makeName(sv->toolTorqueSum[j], "toolTorqueSum", j);
    makeName(sv->toolForce[i], "toolForce", i);
    makeName(sv->toolTorque[i], "toolTorque", i);
    makeName(sv->payloadForce[i], "payloadForce", i);
    makeName(sv->payloadTorque[i], "payloadTorque", i);
    makeName(sv->appliedForce[i], "appliedForce", i);
    makeName(sv->appliedTorque[i], "appliedTorque", i);
    // propagateVelocityEqns() takes care of adding toolForce & toolTorque
    // to the appropriate svals
  }

  propagateVelocityEqns(baseAcceleration, baseOmegaDot);

  for (i = 0; i < children->n; i++) {
    child = getChild(i);

    if (joints->n > 0) { 
      j = links->n-1;
      child->buildDynamicEqns(sv->vcDot[j], sv->omegaDot[j], totalJoints);

      // NOTE: child->sv->{n, f}[0] do NOT include inertial forces
      // since they're accounted for in sv->{f,n}[n-1] of THIS chain
      // NOTE2: the moment due to child->f[0] is added to n[links->n-1] here,
      // so that we don't have to later keep track of where child->f[0] 
      // was applied.
      // should be f[0], n[0], since they include any tool forces
      // applied to link 0
      *sv->f[links->n-1] += *child->sv->f[1];
      *sv->n[links->n-1] += *child->sv->n[1] + (sv->v1[i] ^ *child->sv->f[1]);
    } else {
      child->buildDynamicEqns(baseAcceleration, baseOmegaDot, totalJoints);
    }
  }
  propagateForceEqns();
}

//////////////////////////////////////////////////////////////////////
//
//  void serialChain::freeDynamicEqns(void)
//
//////////////////////////////////////////////////////////////////////
void serialChain::freeDynamicEqns(void) {
  if (sv) delete sv;
  sv = NULL;
}

//////////////////////////////////////////////////////////////////////
//
//  void serialChain::propagateVelocityEqns(svTriple *baseAcceleration,
//                                          svTriple *baseOmegaDot)
//
//  note: baseAcceleration is acceleration of COM of link 0
//
//////////////////////////////////////////////////////////////////////
void serialChain::propagateVelocityEqns(svTriple *baseAcceleration,
					svTriple *baseOmegaDot) {
  int i;
  joint *jt;
  link *l;

  // compute inertial forces
  // vcDot[0] is only used by tools attached to link 0
  *sv->omegaDot[0] = *baseOmegaDot;
  *sv->vDot[0] = *baseAcceleration;
  *sv->vcDot[0] = *baseAcceleration;  
   

  // inertial stuff of link 0 isn't computed here.  if link[0] is fixed,
  // then we don't need them; o/w, link 0 is part of a mobile base or 
  // parent serial chain.  in either case, the base or parent chain will
  // compute inertial forces for the link.
  //*sv->vcDot[0] = *baseAcceleration;
  //*sv->F[0] = getLink(0)->mass * (*baseAcceleration);
  //*sv->N[0] = getLink(0)->I * (*baseOmegaDot) + sv->inertialGunk[0];

  for (i = 0; i < links->n-1; i++) {
    l = getLink(i+1);
    jt = getJoint(i);

    if (jt->type == joint::REVOLUTE) {
      *sv->omegaDot[i+1] = *sv->omegaDot[i] + 
	sv->omegaDotTerms[i+1] + 
	(*sv->thetaDotDot[i] * jt->axis);
      *sv->vDot[i+1] = 
	(*sv->omegaDot[i] ^ sv->p[i+1]) + 
	sv->vDotTerms[i+1] + 
	*sv->vDot[i];
    } else {
      *sv->omegaDot[i+1] = *sv->omegaDot[i];
      *sv->vDot[i+1] = (*sv->omegaDot[i] ^ sv->p[i+1]) + 
	(*sv->vDot[i]) + 
	(jt->axis * (*sv->thetaDotDot[i])) +
	 sv->vDotTerms[i+1];
    }
    *sv->vcDot[i+1] = ((*sv->omegaDot[i+1]) ^ sv->pc[i+1]) + 
      *sv->vDot[i+1] + 
      sv->vcDotTerms[i+1];
    *sv->F[i+1] = (*sv->vcDot[i+1] - cfg->gravity) * l->mass;
    *sv->N[i+1] = l->I * (*sv->omegaDot[i+1]) + 
      sv->inertialGunk[i+1];
  }

  for (i = 0; i < endPoints->n; i++) {
    double *dummy = NULL;
    matrix *mdummy = NULL;
    endPointRec *e = getEndPoint(i);
    int j = e->linkIndex;
    
    sv->payloadMA[i] = 
      (svMultOp1 *) &(dummy * 
		      (sv->endPtGunk[i] + *sv->vDot[j] +
		       (*sv->omegaDot[j] ^ sv->endPtPos[i])));
    sv->payloadIW[i] = 
      (svTripleMatrixMult *) &(mdummy * *sv->omegaDot[j]);

    *sv->payloadForce[i] = (*sv->payloadMA[i]);

    *sv->payloadTorque[i] = (*sv->payloadIW[i] + sv->endPtGunk2[i]) +
      (sv->endPtPos[i] ^ *sv->payloadForce[i]);

    // NOTE: n[i] already contains p[i] ^ f[i]; this is different
    // from the std. formulation in which n[i-1] gets the p ^ f[i] term.
    // this allows multiple endpoint forces & moments to be summed into
    // sv->n[i] w/o link i having to keep track of point of application

    if (e->usePayload && e->pl) {
      // go ahead and set mass & interia pointers for payload
      payload *pl = e->pl;
      sv->payloadMA[i]->d = &pl->l->mass;
      sv->payloadIW[i]->m = &pl->l->I;

      sv->toolFlags[i] = 1;
    } 
    if (e->useAppliedForce) {  
      sv->toolFlags[i] |= 2;
    }

    if (e->usePayload && e->useAppliedForce) {
      *sv->toolForce[i] = *sv->payloadForce[i] + *sv->appliedForce[i];
      *sv->toolTorque[i] = *sv->payloadTorque[i] + *sv->appliedTorque[i];
    } else if (e->usePayload) {
      *sv->toolForce[i] = *sv->payloadForce[i];
      *sv->toolTorque[i] = *sv->payloadTorque[i];
    } else if (e->useAppliedForce) {
      *sv->toolForce[i] = *sv->appliedForce[i];
      *sv->toolTorque[i] = *sv->appliedTorque[i];
    } else {
      sv->toolForce[i]->set(NULL);
      sv->toolTorque[i]->set(NULL);
    }

    if (sv->toolForceSum[j]) *sv->toolForceSum[j] += *sv->toolForce[i];
    else {
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("serialChain::propagateVelocityEqns");
	logPrintf("sv->toolForceSum[%d] has not been allocated (endpt %d)\n",
		  j, i);
      }
    }
    if (sv->toolTorqueSum[j]) *sv->toolTorqueSum[j] += *sv->toolTorque[i];
    else {
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("serialChain::propagateVelocityEqns");
	logPrintf("sv->toolTorqueSum[%d] has not been allocated (endpt %d)\n",
		  j, i);
      }
    }
  }
} 

void serialChain::updateEndpointDynamics(endPointRec *e) {
  if (!sv) {
    if (cfg->M) {
      // configuration's dynamics have been initialized, but for some
      // reason there's no svContext here
      if (dynamicVerboseLevel >= SO_ERRORS) {
	logError("serialChain::updateEndpointDynamics");
	logPrintf("  cfg dynamics have been initialized, but sv is null!\n");
	logPrintf("  endpoint: %p  (chainIndex = %d linkIndex = %d)\n",
		  e, e->chainIndex, e->linkIndex);
      }
    }
    return;
  }

  int i;
  for (i = 0; i < endPoints->n; i++) {
    if (getEndPoint(i) == e) break;
  }
  if (i == endPoints->n) {
    if (dynamicVerboseLevel >= SO_ERRORS) {
      logError("serialChain::updateEndpointDynamics");
      logPrintf("endpoint %p (link %d, chain %d) is not part of chain %d\n",
		e, e->linkIndex, e->chainIndex, index);
    }
    return;
  }
  if (dynamicVerboseLevel >= SO_INFO) {
    logPrintf("serialChain::updateEndpointDynamics(%p)\n", e);
    logPrintf("  chainIndex = %d, linkIndex = %d\n",
	   e->chainIndex, e->linkIndex);
    logPrintf("  e->usePayload: %d\n", e->usePayload);
    if (e->usePayload) logPrintf("  e->pl: %p (%s)\n",
			      e->pl, e->pl ? e->pl->label : "<no payload>");
    logPrintf("  e->useAppliedForce: %d\n", e->useAppliedForce);
    if (e->useAppliedForce) {
      logPrintf("  "); PRINT_TRIPLE(e->tipForce);
      logPrintf("  "); PRINT_TRIPLE(e->tipTorque);
    }
  }

  if (e->usePayload && e->pl) {
    payload *pl = e->pl;

    // set inertia pointers
    sv->payloadMA[i]->d = &pl->l->mass;
    sv->payloadIW[i]->m = &pl->l->I;

    // change toolForce/Torque s-vals 
    if (e->useAppliedForce) {  // CHANGED (was 0 && ...) 
      // using payload and applied force
      if (sv->toolFlags[i] != 3) {
	if (dynamicVerboseLevel >= SO_INFO) {
	  logPrintf("changing dynamics eqns to use payload and applied force.\n");
	  logPrintf("  (toolFlags[%d] = %d; will now be 3)\n", i,
		 sv->toolFlags[i]);
	}
	cfg->dynamicsFlagsDirty = 1;
	sv->toolForce[i]->set(&(*sv->payloadForce[i] + *sv->appliedForce[i]));
	sv->toolTorque[i]->set(&(*sv->payloadTorque[i]+*sv->appliedTorque[i]));
      }
      sv->toolFlags[i] = 3;
    } else {
      // using only payload
      if (sv->toolFlags[i] != 1) {
	cfg->dynamicsFlagsDirty = 1;
	sv->toolForce[i]->set(sv->payloadForce[i]);
	sv->toolTorque[i]->set(sv->payloadTorque[i]);
	if (dynamicVerboseLevel >= SO_INFO) {
	  logPrintf("changing dynamics eqns to use payload only.\n");
	  logPrintf("  (toolFlags[%d] = %d; will now be 1)\n", i,
		 sv->toolFlags[i]);
	}
      }
      sv->toolFlags[i] = 1;
    }
  } else if (e->useAppliedForce) { // CHANGED (was 1 || ...) 
    if (sv->toolFlags[i] != 2) {
      // change toolForce/Torque s-vals
      cfg->dynamicsFlagsDirty = 1;
      sv->toolForce[i]->set(sv->appliedForce[i]);
      sv->toolTorque[i]->set(sv->appliedTorque[i]);
      if (dynamicVerboseLevel >= SO_INFO) {
	logPrintf("changing dynamics eqns to use applied force only.\n");
	logPrintf("  (toolFlags[%d] = %d; will now be 2)\n", i,
	       sv->toolFlags[i]);
      }
    }
    sv->toolFlags[i] = 2;
  } else {
    if (sv->toolFlags[i] != 0) {
      cfg->dynamicsFlagsDirty = 1;
      sv->toolForce[i]->set(NULL);
      sv->toolTorque[i]->set(NULL);  
      if (dynamicVerboseLevel >= SO_INFO) {
	logPrintf("changing dynamics eqns to use no payload or force.\n");
	logPrintf("  (toolFlags[%d] = %d; will now be 0)\n", i,
	       sv->toolFlags[i]);
      }
    }
    sv->toolFlags[i] = 0;
  }
  if (dynamicVerboseLevel >= SO_DEBUG) {
    sv->toolForce[i]->print(0);
    sv->toolTorque[i]->print(0);
    sv->toolForceSum[e->linkIndex]->print(0);
    sv->toolTorqueSum[e->linkIndex]->print(0);

    sv->toolForce[i]->printFlags();
    sv->toolTorque[i]->printFlags();
    sv->toolForceSum[e->linkIndex]->printFlags();
    sv->toolTorqueSum[e->linkIndex]->printFlags();
  }
}

//////////////////////////////////////////////////////////////////////
//
//  void serialChain::propagateForceEqns(void)
//
//////////////////////////////////////////////////////////////////////
void serialChain::propagateForceEqns(void) {
  int i;
  joint *jt;

  // compute forces applied to last link
  i = links->n-1;
  if (i > 0) {
    // don't do anything if i == 0, since inertial forces for the link
    // will be computed by parent chain or base
    *sv->f[i] += *sv->F[i];
    *sv->n[i] += *sv->N[i] + (sv->pc[i] ^ *sv->F[i]); 
  }

  // add in tool forces - n[i] already contains moment caused by f[i]
  if (sv->toolForceSum[i]) *sv->f[i] += *sv->toolForceSum[i];
  if (sv->toolTorqueSum[i]) *sv->n[i] += *sv->toolTorqueSum[i];

  for (i = joints->n-1; i >= 0; i--) {
    jt = getJoint(i);

    if (i > 0) {
      // add moment caused by force applied to the next link.
      *sv->f[i] += *sv->f[i+1] + *sv->F[i];
      *sv->n[i] += *sv->N[i] + *sv->n[i+1];
      *sv->n[i] += (sv->pc[i] ^ *sv->F[i]);          
      *sv->n[i] += (sv->p[i+1] ^ *sv->f[i+1]);
    } else {
      // don't add inertial forces to f[0], n[0] since they'll be handled
      // by the parent chain or mobile base if they're relevant to anything.
      // also, don't add the moment caused by sv->f[0] to sv->n[0] since
      // we don't know what the point of application of f[0] is relative
      // to.
      // i.e.  f[0] = f[1], n[0] = n[1], plus whatever tip forces
      // are applied by tools attached to link 0.
      // bases & parent chains should include f[0] and n[0] in the
      // forces/moments applied to their last links, incl moment from f[0]
      *sv->f[i] += *sv->f[i+1];
      *sv->n[i] += *sv->n[i+1];
    }

    if (sv->toolTorqueSum[i]) {
      // toolTorque[i] already contains moment about joint
      // due to toolForce[i].  
      *sv->n[i] += *sv->toolTorqueSum[i];
    }

    sv->actI[i] = jt->actuatorInertia();
	
    if (jt->type == joint::PRISMATIC) {

      if (sv->toolForceSum[i+1]) {
	// need to add tip force 
	if (sv->actI[i]) {
	  *sv->torque[i] = ((*sv->f[i+1] + *sv->toolForceSum[i+1]) * jt->axis) 
	    + sv->damping[i] + (*sv->thetaDotDot[i] * sv->actI[i]); 
	} else {
	  *sv->torque[i] = ((*sv->f[i+1] + *sv->toolForceSum[i+1]) * jt->axis) 
	    + sv->damping[i];
	}
      } else {
	// no toolForce
	if (sv->actI[i]) {
	  *sv->torque[i] = (*sv->f[i+1] * jt->axis) + sv->damping[i] +
	    (*sv->thetaDotDot[i] * sv->actI[i]);
	} else {
	  *sv->torque[i] = (*sv->f[i+1] * jt->axis) + sv->damping[i];
	}
      }

    } else {
      // revolute joint
      if (sv->actI[i] != 0) {
	*sv->torque[i] = (*sv->n[i+1] * jt->axis) + sv->damping[i]
	  + (*sv->thetaDotDot[i] * sv->actI[i]);
      } else {
	*sv->torque[i] = (*sv->n[i+1] * jt->axis) + sv->damping[i];
      }
    }
  }
  if (joints->n > 0) {
    // this one hasn't been added in yet
    if (sv->toolForceSum[0]) *sv->f[0] += *sv->toolForceSum[0];
  }
}

//////////////////////////////////////////////////////////////////////
//
//  void serialChain::setDynamicValues(const triple &baseOmega)
//
//    NOTE: assumes that joint velocities for all chains have been set 
//    (jt->dval).  sets thetaDotDot to 1.0 for each joint so that the
//    mass matrix can be computed
//
//////////////////////////////////////////////////////////////////////
void serialChain::setDynamicValues(const triple &baseOmega) {
  int i;
  serialChain *child;
  joint *jt;
  link *l;
  triple p1, p2;

  for (i = 0; i < joints->n; i++) {
    joint *jt = getJoint(i);
    sv->thetaDot[i] = jt->dval;
    if (jt->locked) {
      sv->thetaDotDot[i]->flags[i+offset+1] = 1;
      sv->thetaDotDot[i]->v[i+offset+1] = 0;
      sv->thetaDot[i] = 0;
    } else {
      sv->thetaDotDot[i]->flags[i+offset+1] = 1;
      sv->thetaDotDot[i]->v[i+offset+1] = 1;
    }
  }

  // from computeTorques()
  if (joints->n > 0) {
    // children will be attached to last link, so the moment arm p1
    // is from the child's first joint to the last joint of this chain
    p1 = getJoint(joints->n-1)->pos;
  } else {
    // the moment arm p1 is from the child's joint to the COM of the
    // (only) link in this chain
    p1 = getLink(0)->x;
  }

  for (i = 0; i < children->n; i++) { 
    child = getChild(i);

    p2 = child->getJoint(0)->pos;
    sv->v1[i] = p2-p1;
  }

  
  sv->omega[0] = baseOmega;
  sv->pc[0] = 0;
  sv->p[0] = 0;

  // from propogateVelocities()
  if (joints->n > 0) {
#if 0
    if (parent == NULL || parent->joints->n == 0) p1 = getLink(0)->x;
    else p1 = parent->getJoint(parent->joints->n-1)->pos;
#endif
    // baseAcceleration is defined as the linear acceleration of the COM
    // of link 0; thus, when computing vDot[1], we need to consider
    // the contribution of omega[0] to vDot[1] due to the radial vector
    // from the COM, *not* from the previous joint
    p1 = getLink(0)->x;

    // p1 is location of previous joint (joint i-1),
    // or COM of root link

    for (i = 0; i < links->n-1; i++) {
      l = getLink(i+1);
      jt = getJoint(i);

      sv->p[i+1]  = jt->pos - p1;       // p[i+1]  = jt(i) - jt(i-1)
      sv->pc[i+1] = l->x - jt->pos;     // pc[i+1] = l(i+1) - jt(i)

      p1 = jt->pos;  // joint(i)->pos

      if (jt->type == joint::REVOLUTE) {
	sv->omega[i+1] = sv->omega[i] + sv->thetaDot[i]*jt->axis;
	sv->vDotTerms[i+1] = 
	  sv->omega[i] ^ (sv->omega[i] ^ sv->p[i+1]);
	sv->omegaDotTerms[i+1] = 
	  sv->omega[i] ^ (sv->thetaDot[i]*jt->axis);
      } else {
	sv->omega[i+1] = sv->omega[i];
	sv->vDotTerms[i+1] = 
	  (sv->omega[i] ^ (sv->omega[i] ^ sv->p[i+1])) +
	  2*(sv->omega[i+1] ^ (sv->thetaDot[i]*jt->axis));
	sv->omegaDotTerms[i+1] = 0;
      }
      sv->vcDotTerms[i+1] = 
	sv->omega[i+1] ^ (sv->omega[i+1] ^ sv->pc[i+1]);
      sv->inertialGunk[i+1] = (sv->omega[i+1] ^ (l->I * sv->omega[i+1]));
    }
  }
  sv->inertialGunk[0] = (sv->omega[0] ^ (getLink(0)->I * sv->omega[0]));

  for (int j = 0; j < endPoints->n; j++) {
    endPointRec *e = getEndPoint(j);
    i = e->linkIndex;
    
    if (e->usePayload && e->pl) {
      payload *pl = e->pl;
      if (i > 0) {
	// not on the first link; moment arm is from prev. joint
	sv->endPtPos[j] = pl->l->x - getJoint(i-1)->pos;
      } else {
	// on the first link; moment arm is from COM of link
	// NOTE: this only happens when the tool is attached to the root
	// link; o/w, the tool is associated with a distal link
	sv->endPtPos[j] = pl->l->x - getLink(i)->x;
      }
      sv->endPtGunk[j] = sv->omega[i] ^ (sv->omega[i] ^ sv->endPtPos[j]);
      sv->endPtGunk2[j] = (sv->omega[i] ^ (pl->l->I*sv->omega[i]));

      // NOTE: n[i+1] already contains p ^ f[i+1]; this is different
      // from the std. formulation in which n[i] gets the p ^ f[i+1] term
    }

    if (e->useAppliedForce) {
      sv->appliedForce[j]->set(e->tipForce);
      
      triple toolTorque = e->tipTorque;
      triple endPtPos;
      if (e->linkIndex > 0) {
	endPtPos = e->xworld - getJoint(i-1)->pos;
      } else {
	endPtPos = e->xworld - getLink(0)->x;
      }
      toolTorque += endPtPos ^ e->tipForce;
      sv->appliedTorque[j]->set(toolTorque);
    }
  }

  if (addDynamicJointFriction) {
    // set damping
    for (i = 0; i < numJoints(); i++) {
      sv->damping[i] = getJoint(i)->dynamicFriction(sv->thetaDot[i]);
    } 
  } else {
    bzero(sv->damping, numJoints()*sizeof(double));
  }

  for (i = 0; i < children->n; i++) {
    child = getChild(i);
    child->setDynamicValues(sv->omega[links->n-1]);
  }

}


//////////////////////////////////////////////////////////////////////
//
//  int baseModule::buildDynamicEqns(int totalJoints)
//
//////////////////////////////////////////////////////////////////////
int baseModule::buildDynamicEqns(int totalJoints) {
  int i, j = 0;

  for (i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);

    if (!c->parent) {
      j++;
    }
  }  

  if (!sv) sv = new svBaseContext(numDOF(), totalJoints, j);

  // set the flags for xDotDot and thetaDotDot
  sv->xDotDot->flags[1] = 1;
  sv->xDotDot->flags[2] = 1;
  sv->xDotDot->flags[3] = 1;
  sv->thetaDotDot->flags[4] = 1;
  sv->thetaDotDot->flags[5] = 1;
  sv->thetaDotDot->flags[6] = 1;

  // set the appropriate entries in xDotDot and thetaDotDot to 1
  sv->xDotDot->v[0][1] = 1;
  sv->xDotDot->v[1][2] = 1;
  sv->xDotDot->v[2][3] = 1;
  sv->thetaDotDot->v[0][4] = 1;
  sv->thetaDotDot->v[1][5] = 1;
  sv->thetaDotDot->v[2][6] = 1;

  if (!buildVelocityEqns()) {
    if (dynamicVerboseLevel > SO_NONE) {
      logError("baseModule::buildDynamicEqns");
      logPrintf("  %s::buildDynamicEqns() failed.\n", className());
    }
  }

  j = 0;
  for (i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);
    
    if (!c->parent) {
      // pass vcDot, omegaDot of link to serial chain.  
      c->buildDynamicEqns(sv->vDot, /* was chainAcceleration[j] */
			  sv->omegaDot,
			  totalJoints);
      *sv->chainTorque[j] = *c->sv->n[0];
      *sv->chainForce[j] = *c->sv->f[0];
      j++;
    }
  }

  if (!buildForceEqns()) {
    if (dynamicVerboseLevel > SO_NONE) {
      logError("baseModule::buildDynamicEqns");
      logPrintf("  %s::buildForceEqns() failed.\n", className());
    }
  }

  getInertialProperties(*sv->I, sv->m, sv->com);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int baseModule::buildVelocityEqns(void)
//
//////////////////////////////////////////////////////////////////////
int baseModule::buildVelocityEqns(void) {
  *sv->vDot = *sv->baseAcceleration + *sv->xDotDot;
  *sv->omegaDot = *sv->baseOmegaDot + *sv->thetaDotDot;
  *sv->F = (*sv->vDot - cfg->gravity) * sv->m;
  *sv->N = *sv->I * (*sv->omegaDot) + sv->inertialGunk; 
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  int baseModule::buildForceEqns(void)
//
//////////////////////////////////////////////////////////////////////
int baseModule::buildForceEqns(void) {
  for (int i = 0; i < sv->numBaseChains; i++) {
    *sv->chainForceSum += *sv->chainForce[i];
    *sv->chainTorqueSum += *sv->chainTorque[i] + 
      (sv->chainPos[i] ^ *sv->chainForce[i]);
  }


  if (sv->numBaseChains > 0) {
    *sv->f = *sv->chainForceSum + *sv->F;
    *sv->n = *sv->chainTorqueSum + *sv->N;
  } else {
    *sv->f = *sv->F;
    *sv->n = *sv->N; 
  }

  return 1;
}  


//////////////////////////////////////////////////////////////////////
//
//  int baseModule::setDynamicValues(const triple &baseOmega)
//
//////////////////////////////////////////////////////////////////////
int baseModule::setDynamicValues(const triple &baseOmega) {
  int i, j;
  // set baseAccleration, baseOmegaDot

  sv->xDot = root->v;
  sv->omega = root->omega;

  getInertialProperties(*sv->I, sv->m, sv->com);
  sv->inertialGunk = sv->omega ^ (*sv->I * sv->omega);

  j = 0;
  for (i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);

    if (!c->parent) {
      if (c->joints->n > 0) {
	sv->chainPos[j] = c->getJoint(0)->pos - sv->com;
	//sv->chainAccelTerms[j] = sv->omega ^ (sv->omega ^ sv->chainPos[j]);
      } else {
	sv->chainPos[j] = 0;
      }
      c->setDynamicValues(sv->omega);  
      j++;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  void baseModule::freeDynamicEqns(void)
//
//////////////////////////////////////////////////////////////////////
void baseModule::freeDynamicEqns(void) {
  if (sv) delete sv;
  sv = NULL;
}

