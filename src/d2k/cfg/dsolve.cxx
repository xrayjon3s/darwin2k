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
// CVS ID:
//   $Id: dsolve.cxx,v 1.10 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: dsolve.cxx,v $
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop

#include <svd.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>
#include <dsolve.h>

DEFINE_CLASS_ID(donlpSolver);

int dlpxcount = 0;

//////////////////////////////////////////////////////////////////////
//
// global, externally-visible variables used for debugging
//
//////////////////////////////////////////////////////////////////////

static void printSet(const char *name, ptrList &p) {
  if (p.n > 0) {
    logPrintf("=== %s: ", name);
    for (int i = 0; i < p.n; i++) logPrintf("%d ", p.getInt(i));
    logPrintf("\n");
  }
}

// handy place to tell your debugger to stop
void _dbpt(void) {
  logPrintf("=== at breakpoint");
}

//////////////////////////////////////////////////////////////////////
//
// int donlpSolver::composeMatrices(const vector &TmV)
//
// Composes A, Jc, B, and other intermediate matrices/vectors given the 
// configuration's mass matrix M, the jacobian for each constraint, and 
// the constant vector TmV (computed by configuration::computeDynamics).
// This vector comes from the dynamic equations
//   T = M*A + V  ->  TmV = T-V = M*A  
//////////////////////////////////////////////////////////////////////
int donlpSolver::composeMatrices(const vector &TmV) {
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("donlpSolver::composeMatrices");
  }
  if (!constraintSolver::composeMatrices(TmV)) return 0;
  return updateDInfo();
}

int donlpSolver::updateDInfo(void) {
  int i, j, r, c, col;

  updateS();
  computeAf(S);

  if (S.n) {
    // compute Fd, which maps the force vector used by donlp into the
    // 'real' force vector.  (donlp can't touch the frictional components
    // of dynamics frictional forces, since they're dependent variables)
    bzero(ignored, n*sizeof(int));
    
    nf = n - S.n;

    Fd.resize(n, nf);
    Ad.resize(n, nf);
    
    for (c = 0; c < S.n; c++) {
      ignored[S.getInt(c)] = 1;
    }
    
    for (c = col = 0; c < n; c++) {
      if (ignored[c]) continue;
      for (r = 0; r < n; r++) {
	Fd(r, col) = Rf(r, c);
	Ad(r, col) = Af(r, c);
      }
      col++;
    }

  } else {
    nf = n;
    Ad = A;
    Fd = matrix::identity(n);
  }

  dlpf.resize(nf);

  // compute indices, etc for inequality & equality equations
  ni = ne = 0;
  
  c = 0;
  for (i = 0; i < constraints.n; i++) {
    constraint *cc = getConstraint(i);
    cc->eindex = ne;
    cc->iindex = ni;
    cc->fdindex = c;
    ne += cc->ne();
    ni += cc->ni();
    if (IS_OF_TYPE(cc, frictionContact, 1)) {
      if (((frictionContact *)cc)->sliding) {
	// we don't include the frictional components in fd, when
	// cc is sliding, so don't count them here
	c += 1;
	logPrintf(" --sliding--\n");
      } else {
	c += 3;
	logPrintf(" --not sliding--\n");
      }
    } else {
      c += 3;
    }
  }

  constraintFromHIndex = new constraint * [ne];
  constraintFromGIndex = new constraint * [ni];

  for (i = 0; i < constraints.n; i++) {
    constraint *cc = getConstraint(i);
    for (j = 0; j < cc->ne(); j++) {
      constraintFromHIndex[cc->eindex + j] = cc;
    }
    for (j = 0; j < cc->ni(); j++) {
      constraintFromGIndex[cc->iindex + j] = cc;
    }
  }

  // copy previous forces into initial guess
  for (i = 0; i < constraints.n; i++) {
    constraint *cc = getConstraint(i);
    if (IS_OF_TYPE(cc, frictionContact, 1) && 
	((frictionContact *)cc)->sliding) {
      // we don't include the frictional components in fd, when
      // cc is sliding, so don't count them here
      dlpf(cc->fdindex) = cc->prevF(0);
    } else {
      dlpf.setSlice(cc->prevF, cc->fdindex);
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("donlpSolver::updateDInfo\n");
    printf("n: %d  ne: %d  ni: %d  nf: %d\n", n, ne, ni, nf);
    printSet("S", S);
    PRINT_MATRIX(Fd);
    PRINT_MATRIX(Ad);
    PRINT_MATRIX(A);
    PRINT_VECTOR(dlpf);
  }

  return 1;
}

donlpSolver::~donlpSolver(void) {
  if (constraintFromHIndex) delete [] constraintFromHIndex;
  if (constraintFromGIndex) delete [] constraintFromGIndex;
}

void donlpSolver::updateState(double *F) {
  dlpf.set(F);
  if (n != nf) {
    f = Fd*dlpf;
    a = Ad*dlpf + b;
  } else {
    f = dlpf;
    a = A*f + b;
  }

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
  }
      
  //lastCount = dlpxcount;
}


//////////////////////////////////////////////////////////////////////
//
// int donlpSolver::computeForces(ptrList *bconstraints, 
// 				       ptrList *uconstraints,
//				       const vector &TmV,
// 				       int &appliedImpulse)
//   computes contact and constraint forces satisifying all of the 
//   constraint conditions.  This is based on [1] (see comments
//   at top of file), but solves for multiple forces simultaneously.
//
//////////////////////////////////////////////////////////////////////
int donlpSolver::computeForces(ptrList *bconstraints, 
			       ptrList *uconstraints,
			       const vector &TmV,
			       int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(cfg->numDOFs);  // change to torque vector
  ptrList U(n);

  verboseLevel = dsolveVerboseLevel;
  constraints.clear();
 
  // first, add active constraints to constraints[]
  if (bconstraints) {
    for (i = 0; i < bconstraints->n; i++) {
      constraints.addPtr(bconstraints->list[i]);
    }
  }
  if (uconstraints) {
    for (i = 0; i < uconstraints->n; i++) {
      uconstraint *c = (uconstraint *)(uconstraints->list[i]);
      if (c->active) {
	constraints.addPtr(uconstraints->list[i]);
      }
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\n\n\n------donlpSolver::computeForces: %d constraints-----\n", 
	      constraints.n);
  }

  if (constraints.n == 0) return 1;

  // compose matrices that we'll need later, and resize all vectors,
  // matrices, and sets appropriately
  if (!composeMatrices(TmV)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("donlpSolver::computeConstraintForces()");
      logPrintf("composeMatrices() failed.\n");
      logPrintf("debugCount: %d\n", dsolveDebugCount);
    }
    return 0;
  }

  if (constraintApplyImpulses) {
    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    appliedImpulse = computeImpulse();
    if (appliedImpulse) appliedImpulse &= applyImpulse();
  }
  if (appliedImpulse) {
    updateDInfo();
  }

  ////////////////////////////////////////
  // compute corrective acceleration 
  ////////////////////////////////////////
  vector cc(n);
  cc = 0;
  if (constraintUseCorrections) {
    for (i = 0; i < constraints.n; i++) {
      constraint *c = getConstraint(i);
      for (j = 0; j < c->dim(); j++) {
	if (c->correctDrift(j)) {
	  doCorrections = 1;
	  cc(c->findex+j) = c->computeCorrection(j, !ignored[c->findex+j]);
	}
      }
    }
    //PRINT_VECTOR(cc);
  }

  ////////////////////////////////////////
  // compute initial forces for bilateral
  // constraints
  ////////////////////////////////////////
  if (bconstraints->n > 0) computeBilateralForces();
  
  bzero(ignored, n*sizeof(int));

  doDonlp();

  ////////////////////////////////////////
  // modify torque vector
  ////////////////////////////////////////
  dT = JcT*f;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("before:\n");
    PRINT_VECTOR(*cfg->accCmd);
    PRINT_VECTOR(dT);
  }

  if (doCorrections) {
    // add in corrections 
    if (doSVD(A, f, cc) != -1) {
      dT += JcT*f;
    } else {
      if (verboseLevel >= SO_WARNINGS) {
	logWarning("donlpSolver::computeForces");
	logPrintf("doSVD failed when solving for corrective forces\n");
	if (verboseLevel >= SO_ULTRASPEW) {
	  /* this happens a lot w/ gcc; don't bother reporting */
	  PRINT_MATRIX(A);
	}
      }
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("with corrections:\n");
      PRINT_VECTOR(dT);
    }
  }
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(*cfg->Minv*dT);

  *cfg->accCmd += *cfg->Minv*dT;
  
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("after adding dT\n");
    PRINT_VECTOR(*cfg->accCmd);
    a = Jc*(*cfg->accCmd) + bc;
    logPrintf("a: "); PRINT_VECTOR(a);
  }
  exit(0);
  return 1;
}

int donlpSolver::doDonlp(void) {
#if 0
  // need to load in initial forces here, from previous iterations or
  // from bconstraints
  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("STARTED donlpSolver::doDonlp");
  }
  int temp = computeConstraintsDonlp2(this);
  if (verboseLevel >= SO_ULTRASPEW) {
    logPrintf("FINISHED donlpSolver::doDonlp");
  }
  return temp;
#endif
}
