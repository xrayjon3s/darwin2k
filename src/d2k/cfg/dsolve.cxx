//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop

#include <svd.h>
#include <svals.h>
#include <svOps.h>
#include <constraint.h>
#include <dsolve.h>

DEFINE_CLASS_ID(donlpSolver);

//////////////////////////////////////////////////////////////////////
//
// global, externally-visible variables used for debugging
//
//////////////////////////////////////////////////////////////////////
int dsolveVerboseLevel = SO_WARNINGS;
int dsolveUseCorrections = 1;
int dsolveApplyImpulses = 1;
int dsolveComputeForces = 1;
int dsolveBreakpoint = -1;
int dsolveDebugCount = 0;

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
  constraintSolver::composeMatrices(TmV);

  AtA = transpose(A)*A;
  Atb = b*A;

  return 1;
}

double donlpSolver::computeO(void) {
#if 0
  O.resize(n, n);
  if (findNullspace(A, NS)) {
  } else {
  }

  if (!retval) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("donlpSolver::computeNullspaceFStep");
      logPrintf("  couldn't find nullspace.\n");
    }
    return -1;
  }

  // compute PNS, the projection onto the nullspace of A (or Af)
  PNS.resize(n, n);
  mmult(PNS, NS, transpose(NS));

  if (verboseLevel >= SO_DEBUG) {
    if (D.n == 0) {
      PRINT_MATRIX(A);
    } else {
      PRINT_MATRIX(Af);
    }
    PRINT_MATRIX(NS);
    PRINT_MATRIX(PNS);
  }

  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(f);
  df = PNS*f;
  df.negate();

  for (i = 0; i < D.n; i++) {
    int k = D.getInt(i);  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex+1) continue;  // handle w/ 1st component
    j = fc->findex;      // index of normal component
    if (fc->sliding) {
      df(k) = fc->muD*fc->dx*df(j);
      df(k+1) = fc->muD*fc->dy*df(j);
    } else {
      df(k) = fc->muS*fc->dx*df(j);
      df(k+1) = fc->muS*fc->dy*df(j);
    }
  }
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(df);

  double fdfSum = 0, dfSqSum = 0;
  for (i = 0; i < n; i++) {
    fdfSum += f(i)*df(i);
    dfSqSum += df(i)*df(i);
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("fdfSum: %g  dfSqSum: %g\n", fdfSum, dfSqSum);
  }

  if (dfSqSum < CONSTRAINT_TOL || fabs(fdfSum) < CONSTRAINT_TOL) {
    // df is zero; we are trying to move in a direction perpendicular to 
    // the nullspace (or f is already 0), so return 0
    return -1;
  }

  double smax = -fdfSum/dfSqSum;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("smax: %g\n", smax);
  }
  return smax;
#endif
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
    logPrintf("\n\n\n-----------computeForces: %d constraints---------\n", 
	      constraints.n);
  }

  if (constraints.n == 0) return 1;

  // compose matrices that we'll need later, and resize all vectors,
  // matrices, and sets appropriately
  if (!composeMatrices(TmV)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("donlpSolver::computeConstraintForces()");
      logPrintf("composeA() failed.\n");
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
	  cc(c->findex+j) = -kp*c->C(j);
	  if (0 /* ignored[c->findex+j]*/) {
	    // didn't apply an impulse, so add damping
	    // term	
	    cc(c->findex+j) -= kv*c->Cdot(j);
	  }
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

  ////////////////////////////////////////
  // determine which frictional contacts	
  // are sliding and place them in S
  ////////////////////////////////////////
  S.clear();
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      if (fc->sliding) {
	S.addInt(c->findex+1);
	S.addInt(c->findex+2);
      }
    }
  }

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
  return 1;
}

int donlpSolver::doDonlp(void) {
  // need to load in initial forces here, from previous iterations or
  // from bconstraints
  return computeConstraintsDonlp2(this);
}
