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

//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// The constraintSolver class implements a modified version of
// Baraff's algorithm [1], [2] for bilateral and unilateral constraints,
// with and without static and dynamic friction.  Note that the names
// and algorithms for most of the major functions correspond to those
// found in [1], except for the modifcations as noted below and throughout
// the code.  Also note that there's still a lot of leftover debugging
// code--I guess I'm not complete convinced that it's bug-free yet.
//
// Building constraint equations, matrices, and vectors
// ----------------------------------------------------
// While it is possible to build up your own constraint matrix A 
// and vector b that relate contact forces to accelerations,
//   a = A*f + b,
// this code builds up A and b from the jacobian Jc of each constraint
// and the robot's dynamic equations
//   T = M*acc + V
// which are computing using s-vals (see svals.{cxx,h} and 
// dynamics.cxx for the gory details).  If you don't need this stuff,
// then you can probably ignore/rewrite composeMatrices and applyImpulse()
//
// Conveniently, acceleration constraints can be expressed with s-vals
// and easily translated into the appropriate jacobian Jc.  If we want
// a certain acceleration to be zero, we simply construct an s-val
// equation that computes the acceleration.  If this accleration is
// called a and has dimension d, then it has the form:
//   a = Jc*acc
// where a is a vector of dimension d, acc is a vector of joint-space
// accelerations (dimension n, where n is the # of DOFs of the robot),
// and Jc is the Jacobian for the constraint (d x n).  One might compute
// Jc 'manually', but each row of Jc is simply the s-val coefficients for
// an element of a.
//
// The constraint matrix A and vector b can thus be computed as follows:
//   T = M*acc + V - JcT*f
// (where JcT is the transpose of the jacobian composed of *all* constraint
// jacobians stacked on top of each other and f is the constraint forces
// to be applied)
// 
//     Minv*(T-V) = acc - Minv*JcT*f    (multiplying by Minv and rearranging)
// ->  acc = Minv*JcT*f + Minv*(T-V)    (solving for acc)
// 
//     a = Jc*acc                       (from above) 
// ->  a = Jc*Minv*JcT*f + Jc*Minv*(T-V)   (substituting acc)
//         -----------     -------------
//     a =      A     *f +       b
//
// Thus, once we solve for an f (using our fancy, incredibly complicated
// and probably chock-full-of-bugs algorithm) we just do 
//    acc += Minv*JcT*f
// since acc was originally computed with f = 0.
//
// Computing impulses
// ------------------
// Before we can compute contact forces, we must ensure that the 
// relative approach velocity at each contact is zero.  This requires
// computing an appropriate impluse, applying to the system, and updating
// the vectors V (which depends on velocity), TmV, and b (which both
// depend on V).  I fully admit that I pulled this method out of my...out
// of thin air, and it may not do things "important" things like conserving 
// momentum, but it seems to work--that is, the relative approach velocity 
// is non-negative at each contact point.  Note that the coefficient of
// restitution is assumed to be zero, though I think it should be trivial
// to change (see computeImpulse() below).
//
// The Jacobian Jc mentioned above also maps joint-space velocity into
// constraint-space velocity:
//   v = Jc*vel
// 
// We want v to be nonnegative.  For now, assume that every entry of v
// is negative; thus, we want v to be zero.  We must solve for a 
// contact-space impulse q such that v = 0 after applying the impulse, 
// i.e. an impulse q such that
//   v = Jc*vel + Jc*Minv*JcT*q = 0
// thus
//   A*q = -Jc*vel
// This contact-space impulse is then mapped to joint-space chance of
// velocity by
//   dvel = Minv*JcT*q
// or (since M is symmetric and we have Jc*Minv handy)
//   dvel = transpose(q)*Jc*Minv
// and we update velocity simply as
//   vel += dvel
// 
// We assumed above that all entries of v were negative and that 
// we wanted to zero all of them (including, say, the tangential
// components of a frictional contact's velocity).  When this isn't
// true, we simply remove the rows and columns of the system 
//   A*q = -Jc*vel
// when solving it.  If our solution impulse ends up making some other
// approach velocities negative, we add them to the system (i.e. stop
// ignoring them) and solve again.  This is almost definitely not the 
// most efficient method, but it seems to work.  
//
// Computing contact forces
// ------------------------
// This algorithm is way too complicated for me to describe here, so
// just browse the code and read comments within.  The general idea
// for computing contact forces in the presence of static and dynamic
// friction is outlined in [2], though I discovered that some important 
// details are left out.  My implementation of [2] failed to provide
// "correct" (i.e. physically observed) behavior for some simple cases
// with static friction, such as a block resting on a plane near the edge 
// of stability.  Basically, the direction of the frictional force
// at each contact is constrained only by a*f <= 0, so you can end up 
// with situations where the block *should* be at rest, but some 
// friction forces are opposing each other (not just the pull of gravity)
// and thus don't have sufficient components opposing gravity to keep
// the block from accelerating.  My solution to this was to solving for 
// multiple constraint forces simultaneously, rather than iteratively.
// It seems to work fine, but in case there's some horrible fundamental
// problem with it, the original iterative algorithm is also included
// (computeForcesIter()).  The "missing piece" from [1] is how to get
// physically realistic motion (that is, no motion at all in the above
// example) given the supplied algorithm.
//
// Another missing piece is computing impulses to resolve inconsisent
// configurations when an "unbounded ray" is encountered by the algorithm.
// These configurations can occur when there is dynamic friction in the
// system; see [1] for details.  In [1], when Lemke's algorithm finds an 
// unbounded ray 'z' it is claimed that this ray represents an impulse 
// such that
//  (1) adding a positive multiple of z will convert at least one
//      contact from sliding to non-sliding (e.g. tangential velocity
//      will be zero after the impulse); and 
//  (2) the relative approach velocity after applying z will be 
//      non-positive at at least one contact point.
//
// While this is true for 2-D systems, it is certainly not always true
// in 3-D systems.  Consider the case in which we have a single sliding
// contact with tangential velocity of (-1, -1) and coefficient of 
// friction mu = 0.7.  The frictional force must be directly opposed to
// the velocity and must have magnitude equal to mu*fn (where fn is
// the normal force).  If we are increasing fn by 1, we must thus
// increase (fx, fy) by (0.5, 0.5).  If we find an unbounded ray z,
// it will be 
//   z = (1 0.5 0.5)
// The problem is that when we map the impulse z into a change in velocity
//   dv = A*z,
// the tangential componets of dv will not necessarily be directly opposed 
// to the tangential velocity because A is not diagonal.  In this case,
// there is *no* multiple of z that will cause dv to cancel out the
// tangential velocity and thus convert the contact from sliding to
// non-sliding.  This fact is not mentioned at all in either [1] or [2].
// Fortunately, it's not a show stopper--we can construct an impulse z
// that satisfies conditions (1) and (2) above; see 
// computeConsistencyImpulse() below.
//
// Refernces:
// [1] D. Baraff, Fast Contact Force Computation for Nonpenetrating 
//     Rigid Bodies. SIGGRAPH 94, pp. 23-34
// [2] D. Baraff, Issues in Computing Contact Forces for 
//     Non-Penetrating Rigid Bodies.  Algorithmica (1993) 10: 292-352
//
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop

#include <svd.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>

#define USE_EXTRA_CHECKS 0

DEFINE_CLASS_ID(constraintSolver);

//////////////////////////////////////////////////////////////////////
//
// global, externally-visible variables used for debugging
//
//////////////////////////////////////////////////////////////////////

// handy place to tell your debugger to stop
void _cbpt(void) {
  logPrintf("=== at breakpoint");
}

static void printSet(const char *name, ptrList &p) {
  if (p.n > 0) {
    logPrintf("=== %s: ", name);
    for (int i = 0; i < p.n; i++) logPrintf("%d ", p.getInt(i));
    logPrintf("\n");
  }
}

constraintSolver::~constraintSolver(void) {
  if (ignored) delete [] ignored;
  if (driveForce) delete [] driveForce;
  if (sign) delete [] sign;
  if (constraintFromIndex) delete [] constraintFromIndex;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::composeMatrices(const vector &TmV)
//
// Composes A, Jc, B, and other intermediate matrices/vectors given the 
// configuration's mass matrix M, the jacobian for each constraint, and 
// the constant vector TmV (computed by configuration::computeDynamics).
// This vector comes from the dynamic equations
//   T = M*A + V  ->  TmV = T-V = M*A  
//////////////////////////////////////////////////////////////////////
int constraintSolver::composeMatrices(const vector &TmV) {
  int i, j;

  nullspaceCurrent = 0;
  // first figure out the dimensions of A by summing up the
  // dimensions of all constraints
  int newN = 0;
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->findex != newN) {
      if (IS_OF_TYPE(c, bconstraint, 1)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::composeMatrices");
	  logPrintf("  indices for constraint %d (%s) are mismatched.\n",
		    i, c->className()); 
	  logPrintf("debugCount: %d\n", constraintDebugCount);
	}
	return 0;
      } else {
	c->setIndex(newN);
      }
    }
    newN += c->dim();
  }

  // resize matrices and vectors if necessary
  if (newN != n) {
    n = newN;
    if (verboseLevel >= SO_DEBUG) logPrintf("new size: %d\n", n);
    A.resize(n, n);
    JcT.resize(cfg->numDOFs, n);
    Jc.resize(n, cfg->numDOFs);
    JcMinv.resize(n, cfg->numDOFs);
    b.resize(n);
    bc.resize(n);
    a.resize(n);
    f.resize(n);
    da.resize(n);
    df.resize(n);
    v1.resize(n);
    x.resize(n);
    tol.resize(n);

    // clean up old arrays
    if (ignored) delete [] ignored;
    if (driveForce) delete [] driveForce;
    if (sign) delete [] sign;
    if (constraintFromIndex) delete [] constraintFromIndex;

    ignored = new int[n];
    driveForce = new int[n];
    sign = new int[n];
    constraintFromIndex = new constraint *[newN];
  }

  f = 0;

  // build the index-to-constraint mapping for later convenience
  for (i = j = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      constraintFromIndex[c->findex+j] = c;
    }
  }

  // spew debugging info if we're in the mood
  if (verboseLevel >= SO_ULTRASPEW) PRINT_MATRIX(*cfg->M);
  if (verboseLevel >= SO_ULTRASPEW) PRINT_MATRIX(*cfg->Minv);
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(TmV);
  if (verboseLevel >= SO_ULTRASPEW) PRINT_VECTOR(*cfg->V);

  S.clear();

  // next, build up the system's Jc (jacobian) matrix from the Jc matrices
  // of all constraints.  Also add bilateral contacts to C, since they'll
  // always be maintained.
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->jdirty) c->computeJacobian();

    for (j = 0; j < c->dim(); j++) {
      // each row of Jc is simply the row of coefficients from
      // a constraint's acceleration constraint s-val equation
      Jc.setRow(j+c->findex, c->getCoefficients(j)+1); 

      // the constant term is just the 0th entry
      bc(j+c->findex) = *(c->getCoefficients(j));

      if (c->isBilateral()) {
	// add each of c's indices to C
	C.addInt(c->findex+j);
      }
      
      // set tolerances appropriately
      if (c->isFrictional(c->findex+j)) {
	tol(c->findex+j) = FRICTION_TOL;
      } else tol(c->findex+j) = CONSTRAINT_TOL;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("constraint %d (%s)  findex = %d dim = %d\n",
		i, c->className(), c->findex, c->dim());
    }
    if (verboseLevel >= SO_ULTRASPEW) {
      PRINT_MATRIX(c->Jc);
      vector ba = c->Jc*(*cfg->accCmd);
      PRINT_VECTOR(ba);
    }
  }
  
  // the constraint matrix A is equal to Jc*inverse(M)*transpose(Jc).
  // well will be using Jc*inverse(M) later, so we'll save it to avoid
  // recomputing.
  transpose(JcT, Jc); 
  mmult(JcMinv, Jc, *cfg->Minv);
  mmult(A, JcMinv, JcT);
  b = bc + JcMinv*TmV;
  a = b;

#if 0
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (IS_OF_TYPE(c, bconstraint, 1)) {
      // constraint will always be in C; add it now,
      // and set elements of f and a appropriately - 
      // f and a already satisfy a = Af + b = 0;
      for (j = 0; j < c->dim(); j++) {
	C.addInt(c->findex+j);
	//f(c->findex+j) = cfg->accFCmd->elem(cfg->numDOFs+c->findex+j);
	//a(c->findex+j) = 0;
      }
      if (verboseLevel >= SO_DEBUG) {
	c->print(1);
	logPrintf("bilateral constraint %s (%d)\n", c->className(), i);
	/*
	PRINT_MATRIX(c->Jc);
	PRINT_VECTOR(*cfg->accFCmd);
	PRINT_VECTOR(f);
	*/
      }
    } 
  }
#endif

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(JcT);
    PRINT_MATRIX(Jc);
    PRINT_MATRIX(A);
    PRINT_VECTOR(b);
    PRINT_VECTOR(bc);
  }
  bzero(ignored, n*sizeof(int));
  bzero(sign, n*sizeof(int));
  bzero(driveForce, n*sizeof(int));

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeBilateralForces(void) 
//   computes the forces required to initially satisify all
//   bilateral constraints
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeBilateralForces(void) {
  int i;

  // first, zero ignored[] 
  bzero(ignored, n*sizeof(int));

  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->isBilateral()) continue;

    // if c isn't bilaterail, set the corresponding element
    // of ignored[] so that c will be ignored when solving
    // for the constraint force
    for (int j = 0; j < c->dim(); j++) {
      ignored[j+c->findex] = 1;
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("computeBilateralForces:");
    logPrintf("ignored: ");
    for (i = 0; i < n; i++) {
      logPrintf("%d", ignored[i]);
    }
    logPrintf("\n");
  }

  // solve for f
  f = 0;
  if (!doLUD(A, f, -b, ignored) && verboseLevel >= SO_ERRORS) {
    logError("constraintSolver::computeBilateralForces");
    logPrintf("  doLUD failed to compute initial force.");
    logPrintf("debugCount: %d\n", constraintDebugCount);
    return 0;
  }

  // compute a given our new value for f
  a = A*f + b; 

  if (verboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeImpulse(void)
//   computes an impulse that results in non-negative relative
//   approach velocities for unilateral constraints, and zero
//   velocity for bilateral constraints
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeImpulse(void) {
  int i, j, satisfied = 0;
  int iterations = 0;
  int applyImpulse = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("constraintSolver::computeImpulse\n");
  }

  dvel.resize(cfg->numDOFs);

  // figure out which constraints need an impulse.  set ignored to 0
  // for constraints that need an impulse, and 1 o/w
  for (i = 0; i < constraints.n; i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      if (c->needsImpulse(j)) {
	ignored[c->findex+j] = 0;
	applyImpulse = 1;
      } else ignored[c->findex+j] = 1;
    }
  }

  if (!applyImpulse) {
    if (verboseLevel >= SO_DEBUG) logPrintf("===no impulses needed.\n");
    return 0;
  }

  // I think you can multiply the RHS by 1+ki (ki = coef of restitution)
  // to model nonzero coefficient of restitution.  I'm not making any
  // claims about physical correctness though.
  // actually, on second thought, a solution may not exist unless you
  // use the same ki for all entries on the RHS. maybe.
  vector bi = -(Jc*(*cfg->vel));
  dvel = 0;

  // make sure we include bilateral constraints here, since we don't
  // want to break them by applying the impulse
  for (i = 0; i < n; i++) {
    constraint *c = constraintFromIndex[i];
    if (c->isBilateral()) ignored[i] = 0;
    /*
    else if (c->isFrictional(i) && ((frictionContact *)c)->sliding == 1 && 
	     !ignored[c->findex]) {
      // this is the frictional component of a frictional contact, and we're
      // computing an impulse for the normal component.
      bi(i) = 0;
      ignored[i] = 0;
    }
    */
  }

  while (!satisfied) {
    iterations++;
    if (verboseLevel >= SO_DEBUG) {
      //PRINT_MATRIX(MinvJcT);
      PRINT_MATRIX(A);
      PRINT_VECTOR(bi);

      logPrintf("ignored: ");
      for (i = 0; i < n; i++) {
	logPrintf("%d", ignored[i]);
      }
      logPrintf("\n");
    }

    // solve for an impulse x
    if (!doLUD(A, x, bi, ignored)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("constraintSolver::computeImpulse");
	logPrintf("doLUD failed\n");
	logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      dvel = 0;
      return 0;
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(x);
      PRINT_VECTOR(A*x-bi);
    }
    // compute dvel, the change in velocity 
    dvel = x*JcMinv;
    satisfied = 1;

    // compute the new velocity at each contact
    vector b2 = Jc*(*cfg->vel + dvel);
    for (i = 0; i < n; i++) {
      constraint *c = constraintFromIndex[i];
      if (ignored[i] && b2(i) < -c->cDotTol && !c->isFrictional(i)) {
	// our impulse caused the velocity at this point to be
	// negative; add this constraint to the system and try again
	ignored[i] = 0;
	satisfied = 0;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("adding constraint %d to impulseComputation\n", i);
	}
      }
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(b2);
      PRINT_VECTOR(*cfg->vel);
      PRINT_VECTOR(dvel);
      PRINT_VECTOR(*cfg->vel+dvel);
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("iterations: %d\n", iterations);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeConsistencyImpulse(void)
//   computes an impulse that converts one or more inconsistent
//   frictional contacts from sliding to non-sliding, and also 
//   results in non-positive approach velocity (see [2] for reasoning
//   behind this).
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeConsistencyImpulse(void) {
  int i, satisfied = 0;
  int iterations = 0;
  int applyImpulse = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("constraintSolver::computeConsistencyImpulse\n");
  }

  dvel.resize(cfg->numDOFs);
  
  for (i = 0; i < n; i++) {
    ignored[i] = 1;
  }

  // figure out which friction constraints need impulses
  for (i = 0; i < constraints.n; i++) {
    constraint *c = getConstraint(i);
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      // note: commenting out this next line may be a bad idea.
      // - CL 1/4/2001
      //if (!fc->sliding) continue;
      if (da(c->findex)*df(c->findex) <= 0) {
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("  inconsistent: %d\n", c->findex);
	}
	// we've found an inconsistent contact
	ignored[c->findex] = 0;
	ignored[c->findex+1] = 0;
	ignored[c->findex+2] = 0;
	applyImpulse = 1;
      }
    } 
  }

  if (!applyImpulse) {
    if (verboseLevel >= SO_INFO) {
      logError("constraintSolver::computeConsistencyImpulse");
      logPrintf("===no impulses needed!\n");
    }
    return -1;
  }

  //matrix MinvJcT = *cfg->Minv*JcT;
  vector bi = -(Jc*(*cfg->vel));
  dvel = 0;

  // need to make sure that bilateral constraints are observered
  for (i = 0; i < n; i++) {
    constraint *c = constraintFromIndex[i];
    if (c->isBilateral()) ignored[i] = 0;
  }

  while (!satisfied) {
    iterations++;
    if (verboseLevel >= SO_DEBUG) {
      //PRINT_MATRIX(MinvJcT);
      PRINT_MATRIX(A);
      PRINT_VECTOR(bi);

      logPrintf("ignored: ");
      for (i = 0; i < n; i++) {
	logPrintf("%d", ignored[i]);
      }
      logPrintf("\n");
    }

    if (!doLUD(A, x, bi, ignored)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("constraintSolver::computeConsistencyImpulse");
	logPrintf("doLUD failed\n");
	logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      dvel = 0;
      return 0;
    }

    if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(x);
    //dvel = MinvJcT*x;
    dvel = x*JcMinv;
    satisfied = 1;

    vector b2 = Jc*(*cfg->vel + dvel);
    for (i = 0; i < n; i++) {
      constraint *c = constraintFromIndex[i];
      if (ignored[i] && b2(i) < -c->cDotTol && !c->isFrictional(i)) {
	ignored[i] = 0;
	satisfied = 0;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("adding constraint %d to impulseComputation\n", i);
	}
      }
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(b2);
      PRINT_VECTOR(*cfg->vel);
      PRINT_VECTOR(dvel);
      PRINT_VECTOR(*cfg->vel+dvel);
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("iterations: %d\n", iterations);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::applyImpulse(void)
//   applies the impulse dvel computed by computeImpulse() or
//   computeConsistencyImpulse().  Mostly just updates the
//   configuration's state variables and then calls 
//   configuration::updateAfterImpulse() to update s-val constant
//   coefficients.
//
//   return values:
//     1 - succesfully applied impulse
//     2 - one or more constraints were deactivated by the impulse;
//         all matrices & vectors should be recomputed
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::applyImpulse(void) {
  int i, j;

#if 0
  double V = 0.5*((*cfg->vel)*((*cfg->M)*(*cfg->vel)));
  double dV = 0.5*(dvel*(*cfg->M*dvel)) + (*cfg->M*(*cfg->vel))*dvel;
  
  logPrintf("dV: %g\n", dV);
  if (dV > 0) {
    logPrintf("***increase in kinetic energy!: %g\n", dV);
    logPrintf("  V: %g\n", V);
  }
#endif
  *cfg->vel += dvel;

  // update base omega, xdot
  if (cfg->baseIsMobile()) {
    svBaseContext *sv = cfg->getBase()->sv;
    if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(sv->omega);
    for (i = 0; i < 3; i++) {
      sv->xDot(i) += dvel(i);
      sv->omega(i) += dvel(i+3);
    }
    if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(sv->omega);
    cfg->getBase()->root->v = sv->xDot;
    cfg->getBase()->root->omega = sv->omega;
  }
  // update joint velocities
  for (i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);
    for (int j = 0; j < c->numJoints(); j++) {
      c->sv->thetaDot[j] += dvel(c->offset+j);
      c->getJoint(j)->dval = c->sv->thetaDot[j];
    }
  }

  // re-evaluate s-vals to reflect changes
  vector TmV(cfg->numDOFs);
  cfg->updateAfterImpulse(&TmV);

  // need to recompute bc, since it depends on constraint::eval()
  // also, check to see if any constraints have become deactivated by
  // the impulse (stiction, for example, if a joint velocity is now
  // nonzero).  Note that technically we should also see if any new
  // constraints are active, but that could lead to infinite loops so 
  // we'll skip it. 
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      bc(j+c->findex) = *(c->getCoefficients(j));
    }
#if 0
    if (!c->active) {
      // bail now; we'll need to recompute matrices and such
      return 2;
    }
#endif
  }

  // update b as well
  b = bc + JcMinv*TmV;
  a = b;

  if (verboseLevel >= SO_DEBUG) {
    vector vimp = Jc*(*cfg->vel);
    logPrintf("constraintSolver::applyImpulse\n");
    PRINT_VECTOR(TmV);	
    PRINT_VECTOR(*cfg->V);
    PRINT_VECTOR(b);
    PRINT_VECTOR(a);
    PRINT_VECTOR(bc);
    PRINT_VECTOR(*cfg->vel);
    PRINT_VECTOR(vimp);
  }

  return 1;
}

void constraintSolver::computeAf(ptrList &D) {
  Af.resize(n, n);
  Rf.resize(n, n);
  Rf.makeIdentity();
  Af = 0;

  for (int i = 0; i < D.n; i++) {
    int k = D.getInt(i);  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex+1) continue;  // handle w/ 1st component
    int j = fc->findex;      // index of normal component
    if (fc->sliding) {
      // use dynamic coefficient of friction
      Rf(k, j) += fc->muD*fc->dx;
      Rf(k+1, j) += fc->muD*fc->dy;
    } else {
      // use static coefficient of friction
      Rf(k, j) += fc->muS*fc->dx;
      Rf(k+1, j) += fc->muS*fc->dy;
    }
    //Rf(k, k) = 0;
    //Rf(k+1, k+1) = 0;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("findex = %d, k = %d mu = %.2f   (%.3f, %.3f)\n",
		j, k, fc->sliding ? fc->muD : fc->muS, fc->dx, fc->dy);
      logPrintf("  Rf(%d, %d) = %.3f\n", k, j, Rf(k, j));
      logPrintf("  Rf(%d, %d) = %.3f\n", k+1, j, Rf(k+1, j));
    }
  }

  // is it ok to use ignored here? maybe not!  only want to ignore
  // forces/accelerations in U--still need to worry about those
  // in NCf/S
  //mmult(Af, A, Rf), ignored, ignored);
  mmult(Af, A, Rf);
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeFDirection(ptrList &U)
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeFDirection(ptrList &U) {
  int i, j;
  int d;
  vector adir(n);
  ptrList D;

  df = 0;
  v1 = 0;
  adir = 0;

  bzero(sign, n*sizeof(int));

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("--computeFDirection--\n");
  }

  for (i = 0; i < U.n; i++) {
    d = U.getInt(i);
    constraint *c = constraintFromIndex[d];
    if (driveForce[d]) {
      if (fabs(f(d)) < tol(d)) sign[d] = 0;
      else if (f(d) > 0) sign[d] = -1;
      else sign[d] = 1;
      adir(d) = -f(d);
      if (verboseLevel >= SO_ULTRASPEW) {
	logPrintf("  [%d] f(%d) = %.3f  adir(%d) = %.3f\n",
		  c->findex, d, f(d), d, adir(d));
      }
    } else {
      if(c->isFrictional(d) || c->isBilateral()) {
	// force should oppose acceleration
	if (fabs(a(d)) < tol(d)) sign[d] = 0;
	else if (c->isFrictional(d) && a(d) > 0) sign[d] = -1;
	else sign[d] = 1;
      } else sign[d] = 1;  // unilateral or normal force; always +ve
      adir(d) = -a(d);
      if (verboseLevel >= SO_ULTRASPEW) {
	logPrintf("  [%d] a(%d) = %.3f  adir(%d) = %.3f\n",
		  c->findex, d, a(d), d, adir(d));
      }
    }
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      if (fc->sliding && d == fc->findex) {
	// we're driving this index, but also need to drive the
	// friction directions
	adir(c->findex+1) = fc->muD*fc->dx*adir(d);
	adir(c->findex+2) = fc->muD*fc->dy*adir(d);
      }
      if (verboseLevel >= SO_ULTRASPEW) {
	logPrintf("  [%d] fc->muD: %.3f  dx,dy: %.3f,%.3f  adir(%d) = %.3f\n",
		  c->findex, fc->muD, fc->dx, fc->dy, d, adir(d));
      }
    }
  }

  D = NCf;
  D.merge(&S);

  adir.normalize();
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(adir);

  if (verboseLevel >= SO_DEBUG) {
    printSet("U", U);
    printSet("D", D);
    logPrintf("ignored: ");
    for (i = 0; i < n; i++) {
      logPrintf("%d", ignored[i]);
    }
    logPrintf("\nsign: ");
    for (i = 0; i < n; i++) {
      logPrintf("%c", sign[i] == 0 ? '0' : (sign[i] > 0 ? '+' : '-'));
    }
    logPrintf("\ndriveForce: ");
    for (i = 0; i < n; i++) {
      logPrintf("%d", driveForce[i]);
    }
    logPrintf("\n");
  }
  
  if (C.n > 0) {
    for (i = 0; i < U.n; i++) {
      d = U.getInt(i);
      constraint *c = constraintFromIndex[d];

      // compute the contribution from v1 from the dth column of A
      for (j = 0; j < n; j++) {
	ignored[j] = 1;
	v1(j) -= adir(d)*A(j, d);
      }

      if (IS_OF_TYPE(c, frictionContact, 1)) {
	frictionContact *fc = (frictionContact *)c;
	if (fc->sliding && d == fc->findex) {
	  // we'll also have to add in components from c's frictional
	  // components
	  for (j = 0; j < n; j++) {
	    v1(j) -= (adir(c->findex+1)*A(j, c->findex+1) +
		      adir(c->findex+2)*A(j, c->findex+2));
	  }
	}
      }
    }

    // now, set ignored to zero for every j that's in C
    for (i = 0; i < C.n; i++) {
      j = C.getInt(i);
      ignored[j] = 0;
    }

    // same for Cf
    for (i = 0; i < Cf.n; i++) {
      frictionContact *fc = 
	(frictionContact *)(constraintFromIndex[Cf.getInt(i)]);
      // we could be working on the other component of a force
      // in Cf, so check for that
      if (!U.isPresent(fc->findex+1)) ignored[fc->findex+1] = 0;
      if (!U.isPresent(fc->findex+2)) ignored[fc->findex+2] = 0;
    }

    if (D.n == 0) {
      // don't have to worry about keeping friction forces satisfied
      if (!doLUD(A, x, v1, ignored)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::computeFDirection");
	  logPrintf("  doLUD() failed, constraint\n");
	  logPrintf("C.n: %d\n", C.n);
	  logPrintf("debugCount: %d\n", constraintDebugCount);
	  PRINT_MATRIX(A);
	}
	return 0;
      }
      if (verboseLevel >= SO_DEBUG) {
	PRINT_VECTOR(v1);
	PRINT_MATRIX(A);
      }
    } else {
      // have to ensure that (dfx, dfy) = mu*dfn*(dx, dy) for each
      // constraint in D
      if (verboseLevel >= SO_ULTRASPEW) {
	logPrintf("computeFDirection: using friction constraints\n");
	ludVerboseLevel = SO_DEBUG;
      }
      computeAf(D);
      if (verboseLevel >= SO_ULTRASPEW) {
	PRINT_MATRIX(Af);
	PRINT_VECTOR(v1);
      }

      if (!doLUD(Af, x, v1, ignored)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::computeFDirection");
	  logPrintf("  doLUD() failed\n");
	  logPrintf("C.n: %d\n", C.n);
	  logPrintf("debugCount: %d\n", constraintDebugCount);
	  PRINT_MATRIX(A);
	}
	ludVerboseLevel = SO_ERRORS;
	return 0;
      }      
      ludVerboseLevel = SO_ERRORS;
      if (verboseLevel >= SO_ULTRASPEW) {
	PRINT_VECTOR(x);
      }
    }

    for (i = 0; i < n; i++) {
      if (!ignored[i]) {
	// this entry was computed by doLUD() above
	df(i) = x(i);
      } // else leave entry alone
    }
  }

  // fill in driving entries of df
  // this loop skips the friction components of forces being driven;
  // they'll get accounted for in the next loop over D
  for (i = 0; i < U.n; i++) {
    d = U.getInt(i);
    df(d) = adir(d);
    //df(d) = sign[d];
  }

  // compute dfx, dfy for constraints in D
  for (i = 0; i < D.n; i++) {
    int k = D.getInt(i);  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex+1) continue; // handle w/ 1st component
    double dfn = df(fc->findex);
    if (fc->sliding) {
      df(k) = fc->muD*fc->dx*dfn;
      df(k+1) = fc->muD*fc->dy*dfn;
    } else {
      df(k) = fc->muS*fc->dx*dfn;
      df(k+1) = fc->muS*fc->dy*dfn;
    }
  }

  return 1;
}

double constraintSolver::computeNullspaceFStep(ptrList &U) {
  int i, j, retval;
  ptrList D;
  int *ignoredCols = NULL;

  D = NCf;
  D.merge(&S);

  if (D.n > 0) {
    // first, compute Af.  don't ignore any rows/cols when computing it, so
    // we need to zero ignored[]
    bzero(ignored, n*sizeof(int));
    computeAf(D);
  }

  // by default, ignore all rows (output)
  for (i = 0; i < n; i++) {
    ignored[i] = 1;
  }

  // now, set ignored to zero for every j that's in C
  for (i = 0; i < C.n; i++) {
    j = C.getInt(i);
    ignored[j] = 0;
  }

  // same for Cf
  for (i = 0; i < Cf.n; i++) {
    frictionContact *fc = 
      (frictionContact *)(constraintFromIndex[Cf.getInt(i)]);
    ignored[fc->findex+1] = 0;
    ignored[fc->findex+2] = 0;
  }

#if 0
  if (D.n) {
    // ignore columns corresponding to S/NCf when computing nullspace of Af,
    // since we will already be accounting for elements of S
    ignoredCols = new int[n];
    bzero(ignoredCols, n*sizeof(int));
    for (i = 0; i < D.n; i++) {
      ignoredCols[S.getInt(i)] = 1;
    }
  }
#endif
  
  // want to keep same acceleration for i in NCf, so set ignored to 0 for
  // these entries
  for (i = 0; i < NCf.n; i++) {
    frictionContact *fc = 
      (frictionContact *)(constraintFromIndex[NCf.getInt(i)]);
    ignored[fc->findex+1] = 0;
    ignored[fc->findex+2] = 0;
  }

  if (D.n == 0) {
    retval = findNullspace(A, NS);
  } else {
    retval = findNullspace(Af, NS, ignored, ignoredCols);
  }

  if (ignoredCols) delete [] ignoredCols;

  if (!retval) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("constraintSolver::computeNullspaceFStep");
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
}

static double computeForceLimitStep(vector &f, vector &df,
				    constraint *c, int &limited,
				    int i) {
  double s = HUGE_VAL, s2;
  int ci = i - c->index();

  if (df(i) > 0) {
    if (c->hasPosLimit(ci)) {
      s = (c->maxForce[ci]-f(i)) / df(i);
      limited = 1;   // limited in +ve dir; d should move to Lp
    }
  } else if (df(i) < 0 && c->hasNegLimit(ci)) {
    s2 = (c->minForce[ci]-f(i)) / df(i);
    if (s2 < s) {
      s = s2;
      limited = -1;    // limited in -ve dir; d should move to Ln
    }
  }

  return s;
}

//////////////////////////////////////////////////////////////////////
//
// double constraintSolver::maxStep(ptrList &U, int &j, int &limited) 
//   computes the maximum step that can be taken in the df direction.
// 
//////////////////////////////////////////////////////////////////////
double constraintSolver::maxStep(ptrList &U, int &j, int &limited) { 
  double s = HUGE_VAL;
  double s2;
  int i, d, k;
  int zeroStep = -1;
  int limitDir;

  j = -1;

  // first check stepsizes for indices in U
  for (i = 0; i < U.n; i++) {
    d = U.getInt(i);
    constraint *c = constraintFromIndex[d];

    // if we're driving d's force to zero, check the stepsize for that
    if (driveForce[d]) {
      s2 = -f(d)/df(d);
      if (s2 < 0) s2 = 0;
      if (s2 < s) {
	j = d;
	s = s2;
	limited = 0;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("maxStep[1f]: j = %d, s = %g\n", j, s);
	}
      }
    } else {
      // see if we'll drive acceleration to zero
      if (fabs(a(d)) > tol(d) && da(d)*a(d) < 0) {
	s2 = -a(d)/da(d);
	if (s2 < s) {
	  j = d;
	  s = s2;
	  limited = 0;
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("maxStep[1]: j = %d, s = %g\n", j, s);
	  }
	}

	if (c->isFrictional(d)) {
	  frictionContact *fc = (frictionContact *)c;
	  s2 = fc->computeMaxStep(f, df, d);
	  if (s2 < s) {
	    s = s2;
	    j = d;
	    limited = 0;
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("maxStep[2]: j = %d, s = %g\n", j, s);
	    }
	    fc->atForceLimit = 1;
	  }
	}
      } else if (fabs(a(d)) < tol(d)) {
	// a(d) is very small, or da(d)*a(d) >= 0, so we should take a step
	// of zero.
	zeroStep = d;
      }

      if (!c->isFrictional(d)) {
	// see if we need to limit the stepsize based on max force
	s2 = computeForceLimitStep(f, df, c, limitDir, d);
	if (s2 < s) {
	  s = s2;
	  j = d;
	  limited = limitDir;
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("maxStep[forceLimit1]: j = %d, s = %g limited = %d\n", 
		      j, s, limited);
	  }
	}  
      }
    }
  }

  if (j == -1 && zeroStep != -1) {
    j = zeroStep;
    limited = 0;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("maxStep[0]: j = %d (a = %g, da = %g)\n", j, a(j), da(j));
    }
    return 0;
  }

  // for constraints in C, compute step size that will make f(i) zero
  for (k = 0; k < C.n; k++) {
    i = C.getInt(k);
    constraint *Cc = constraintFromIndex[i];

    if (df(i) < -CONSTRAINT_TOL && !Cc->isBilateral()) {
      s2 = Cc->computeFStep(a, da, f, df, i);
      if (s2 < s) {
	limited = 0; 
	s = s2;
	j = i;
	if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[f]: j = %d, s = %g\n",
						j, s);
      }
    }
    s2 = computeForceLimitStep(f, df, Cc, limitDir, i);
    if (s2 < s) {
      s = s2;
      j = i;
      limited = limitDir;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("maxStep[forceLimit2]: j = %d, s = %g limited = %d\n", 
		  j, s, limited);
      }
    }  
  }
  
  // for constraints in NC, compute step size that will make a(i) zero
  for (k = 0; k < NC.n; k++) {
    i = NC.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    if (da(i) < -CONSTRAINT_TOL && !Cc->isBilateral()) {
      s2 = Cc->computeAStep(a, da, f, df, i);
      if (s2 < s) {
	s = s2;
	j = i;
	limited = 0;
	if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[a]: j = %d, s = %g\n",
						j, s);
      }
    }
  }

  // for constraints in Cf, compute step size that will make (fx, fy) greater
  // than muS*fn
  for (k = 0; k < Cf.n; k++) {
    i = Cf.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    int otherD = Cc->findex+1;
    if (otherD == i) otherD = Cc->findex+2;
    if (U.isPresent(otherD)) {
      // we're working on the other component of c
      if (driveForce[otherD]) continue;
    }
    s2 = Cc->computeFStep(a, da, f, df, i);
    if (s2 < s) {
      s = s2;
      j = i;
      limited = 0;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("maxStep[ff]: j = %d, s = %g\n", j, s);
      }
    }
  }

  // for constraints in NCf, compute step size that will make a(i) zero
  for (k = 0; k < NCf.n; k++) {
    i = NCf.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    s2 = Cc->computeAStep(a, da, f, df, i);
    if (s2 < s) {
      s = s2;
      j = i;
      limited = 0;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("maxStep[af]: j = %d, s = %g\n", j, s);
      }
    }
  }

  for (i = 0; i < U.n; i++) {
    d = U.getInt(i);
    constraint *c = constraintFromIndex[d];

    if (c->isFrictional(d) && j != c->findex+1 && j != c->findex+2) {
      // the constraint being driven is frictional but wasn't responsible
      // for the stepsize limit, so we need to clear c's atForceLimit
      // flag
      ((frictionContact *)c)->atForceLimit = 0;
    }
  }

  return s;
}


//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::driveToZero(ptrList &U, int &gaveUp)
//   tries to drive the acceleration to zero for every constraint
//   index in U.  In Baraff's algorithm from [1], this function
//   only drives a single constraint dimension to zero.
//
//   In general I'm opposed to 500-line functions, but this one
//   was unavoidable.
//  
//   return values:
//     0 - failed
//     1 - success
//    -1 - applied impulse
//    -2 - applied impulse, and one or more constraints were deactivated
//         afterwards; restart w/ new constraint set
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::driveToZero(ptrList &U, int &gaveUp) {
  int i, j = -1, k, lastJ = -1;
  int timeout = n*n*10;
  double s = 1, lastStep, smax;
  vector a2(n);
  ptrList *lastSet = NULL;
  int removeJ;
  int d;
  constraint *c;
  int limited = 0;
  ptrList G;
  int Ghead = 0;
  ptrList G2;
  int givingUpIdx = -1;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("driveToZero()\n");
  }

  bzero(driveForce, n*sizeof(int));
  gaveUp = 0;

  // see if we need to drive any friction forces to zero--these are 
  // constraints that were given up on earlier. if we had just set their 
  // corresponding forces to zero, some other constraints might have been 
  // broken.  Note that non-frictional forces that we've given up on don't
  // need to be driven to zero, since we give up on them only when
  // the cycle between NC and C (and thus have zero force already)
  for (i = 0; i < U.n; i++) {
    d = U.getInt(i);
    c = constraintFromIndex[d];

    if (c->isFrictional(d)) {
      if (fabs(f(c->findex+1)) > tol(d)) driveForce[c->findex+1] = 1;
      if (fabs(f(c->findex+2)) > tol(d)) driveForce[c->findex+2] = 1;
    }
  }
  
  for (int lim = 0; lim < timeout; lim++) {
    constraintDebugCount++;    
    if (verboseLevel >= SO_DEBUG) logPrintf("\n=== debug count: %d\n", 
					    constraintDebugCount);
    if (constraintDebugCount >= constraintBreakpoint &&
	constraintBreakpoint >= 0) {
      if (verboseLevel < 0) verboseLevel = -verboseLevel;
      else if (verboseLevel < SO_DEBUG) verboseLevel = SO_DEBUG;
      constraintVerboseLevel = verboseLevel;
      _cbpt();
    }

    if (verboseLevel >= SO_DEBUG) {
      printSet("U", U);
      printSet("C", C);
      printSet("NC", NC);
      printSet("Lp", Lp);
      printSet("Ln", Ln);
      printSet("Cf", Cf);
      printSet("NCf", NCf);
      printSet("G", G);
      printSet("G2", G2);
    }

    // 
    // see if any constraints in U have become satisfied 
    //
    for (i = 0; i < U.n; i++) {
      int d = U.getInt(i); 
      constraint *c = constraintFromIndex[d];

      if (c->satisfied(a, f, d-c->findex)) {
	driveForce[d] = 0;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== constraint dim %d is also satisfied now.\n", d);
	}

	if (c->isFrictional(d)) {
	  d = c->findex+1;
	  if (!Cf.isPresent(d) && !NCf.isPresent(d)) {
	    if (fabs(a(c->findex+1)) < tol(c->findex+1) &&
		fabs(a(c->findex+2)) < tol(c->findex+2)) {
	      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Cf\n", d);
	      Cf.addInt(d);
	    } else {
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("=== %d -> NCf\n", d);
		logPrintf(" a = (%g, %g) f = (%g, %g)\n",
			  a(c->findex+1), a(c->findex+2),
			  f(c->findex+1), f(c->findex+2));
	      }
	      NCf.addInt(d);
	    }
	  } else if (verboseLevel >= SO_DEBUG) {
	    logPrintf("%d was already present in Cf or NCf.\n", d);
	  }
	} else {
	  if (fabs(a(d)) < tol(d)) {
	    if (c->hasPosLimit(d-c->findex) &&
		fabs(c->maxForce[d-c->findex]/f(d) - 1) < tol(d)) {
	      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Lp\n", d);
	      Lp.addInt(d);
	    } else if (c->hasNegLimit(d-c->findex) &&
		       fabs(c->minForce[d-c->findex]/f(d) - 1) < tol(d)) {
	      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Ln\n", d);
	      Ln.addInt(d);
	    } else {
	      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> C\n", d);
	      C.addInt(d);
	    }
	  } else { 
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("=== %d -> NC\n", d);
	      logPrintf("   a(%d) = %g\n", d, a(d));
	    }
	    NC.addInt(d);
	  }
	}
	U.removePtr(i);
	i--;
      } else if (driveForce[d] && fabs(f(d)) < tol(d)) {
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== f[%d] = %g\n", d, f(d));
	}
	driveForce[d] = 0;
      }
    } 

    if (U.n == 0) {
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("no more constraints in U.\n");
      }
      if (G.n > 0) {
	int idx = lrand48()%G.n;
	int d = G.getInt(idx);
	G.removePtr(idx);
	
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("adding constraint %d from G.  |G| = %d\n", d, G.n-Ghead);
	}

	constraint *c = constraintFromIndex[d];
	if (c->isFrictional(d)) {
	  // add both friction components
	  U.addInt(d);
	  U.addInt(d+1);
	  if (fabs(f(d)) > tol(d)) driveForce[d] = 1;
	  if (fabs(f(d+1)) > tol(d+1)) driveForce[d+1] = 1;
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("  adding other component %d\n", d+1);
	  }
	} else {
	  U.addInt(d);
	}
	// loop back here so we test to see if c is now satisfied; this
	// can occur when (for example) we give up on a frictional 
	// contact w/ 0 force, and then the normal force ends up in NC.
	continue;
      } else {
	return 1;
      }
    }

    
    if (!computeFDirection(U)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("constraintSolver::driveToZero");
	logPrintf("  computeFDirection(%s, %d) failed.\n",
		  c->className(), d);
	logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }

    da = A*df;

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(df);
      PRINT_VECTOR(da);
    }

    lastStep = s;
    lastJ = j;
    removeJ = 0;

    s = maxStep(U, j, limited);

    if (j == -1) {
      int impulseResult = computeConsistencyImpulse();
      if (impulseResult == 1) {
	// successfully applied impulse; clear sets and return -1
	// to indicate that things should be restarted
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== successfully applied impulse.\n");
	  logPrintf("  clearing sets.\n");
	  NC.clear();
	  NCf.clear();
	  C.clear();
	  Cf.clear();
	  S.clear();
	  U.clear();
	  Lp.clear();
	  Ln.clear();
	}
	if (applyImpulse() == 2) return -2;  // constraints were deactivated
	return -1; 
      } else if (impulseResult == 0) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("driveToZero");
	  logPrintf("  unable to compute or apply impulse to resolve\n");
	  logPrintf("  inconsistent configuration.\n");
	}
	return 0;
      } else {
	// no consistency impulse computed
	return 1;
      }
    } 
    if (lastJ == j && fabs(lastStep) < 1e-9) {
      removeJ = 1;
    }
    f += s*df;
    a += s*da;

#if USE_EXTRA_CHECKS
    for (k = 0; k < NCf.n; k++) {
      int idx = NCf.getInt(k);
      frictionContact *fc = 
	(frictionContact *)(constraintFromIndex[idx]);
      double fn = f(fc->findex);
      double fx = f(fc->findex+1);
      double fy = f(fc->findex+2);
      if (fx*fx + fy*fy - fc->muS*fc->muS*fn*fn > FRICTION_TOL) {
	logPrintf("Bad friction force found for constraint %d in NCf.\n", 
		  idx);
	logPrintf("fn: %g  fx: %g  fy: %g\n", fn, fx, fy);
	logPrintf("abs(ff): %g  mu*fn: %g\n", sqrt(fx*fx + fy*fy),
		  fc->muS*fn);
	logPrintf("debugCount: %d\n", constraintDebugCount);
      }
    }
#endif

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(f);
      PRINT_VECTOR(a);
    }

    givingUpIdx = -1;

    // see if j is in U; k == index of j in U 
    if ((k = U.getIndex(j)) >= 0) {
      d = j;
      constraint *c = constraintFromIndex[d];

      if (!c->isFrictional(d)) {
	// not frictional; a(d) must be 0, or we've hit a force limit,
	// so we're done with this one
	if (limited == 0) {
	  C.addInt(d);
	} else if (limited == 1) {
	  Lp.addInt(d);
	} else {
	  Ln.addInt(d);
	}
	U.removePtr(k);
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== %d ->%s\n", j, limited == 0 ? "C" :
		    (limited == 1 ? "Lp" : "Ln"));
	  logPrintf("driveToZero: %d iterations for constraint %s, d = %d\n",
		    lim, c->className(), d);
	}
      } else {
	//
	// c is frictional
	//
	frictionContact *fc = (frictionContact *)c;
	int otherD = fc->findex+2;
	if (otherD == d) otherD = fc->findex+1;

	if (driveForce[fc->findex+1] || driveForce[fc->findex+2]) {
	  // driving at least one force
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("=== f[%d] = %g\n", d, f(d));
	  }

	  driveForce[d] = 0;
	} else { // not driving forces
	  // driving acceleration

	  if (fabs(a(d)) < tol(d)) {
	    // don't need to drive a(d) any more
	    U.removePtr(k);
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("=== direction %d satisfied\n", d);
	    }
	    if (!Cf.isPresent(c->findex+1)) {
	      Cf.addInt(c->findex+1);
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("=== %d -> Cf\n", d);
	      }
	    } else if (verboseLevel >= SO_DEBUG) {
	      logPrintf("=== leaving %d in Cf\n", d);
	    }
	  } else if (fc->atForceLimit) {
	    // if the force limit has been reached then we need to add
	    // c to NCf
	    U.removePtr(k);
	    k = U.getIndex(otherD);
	    if (k >= 0) U.removePtr(k);

	    // if c was in Cf, we have to remove it first
	    k = Cf.getIndex(fc->findex+1);
	    if (k >= 0) {
	      Cf.removePtr(k);
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("=== %d removed from Cf\n", fc->findex+1);
	      }
	    }
	    if (verboseLevel >= SO_DEBUG) logPrintf("=== %d ->NCf\n", 
						    fc->findex+1);
	    NCf.addInt(fc->findex+1);
	    fc->computeDirection(f);
	  } 
	}
      }
    } else if ((k = C.getIndex(j)) >= 0) {
      C.removePtr(k);
      ptrList *newSet;
      if (limited == 0) newSet = &NC;
      else if (limited == 1) newSet = &Lp;
      else newSet = &Ln;
      
      if (lastSet == newSet && removeJ) {
	givingUpIdx = j;
      } else {
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== %d C->%s\n", j, limited == 0 ? "NC" :
		    (limited == 1 ? "Lp" : "Ln"));
	}
	lastSet = &C;
	newSet->addInt(j);
      }
    } else if ((k = NC.getIndex(j)) >= 0) {
      NC.removePtr(k);
      if (lastSet == &C && removeJ) {
	givingUpIdx = j;
      } else {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NC->C\n", j);
	lastSet = &NC;
	C.addInt(j);
      }
    } else if ((k = Cf.getIndex(j)) >= 0) {
      Cf.removePtr(k);
      if (lastSet == &NCf && removeJ) {
	givingUpIdx = j;
      } else {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== %d Cf->NCf\n", j);
	lastSet = &Cf;
	NCf.addInt(j);
	frictionContact *fc = (frictionContact *)(constraintFromIndex[j]);
	fc->computeDirection(f);
      }
    } else if ((k = NCf.getIndex(j)) >= 0) {
      NCf.removePtr(k);
      if (lastSet == &Cf && removeJ) {
	givingUpIdx = j;
      } else {
	double ff = sqrt(f(j)*f(j) + f(j+1)*f(j+1));
	double aa = sqrt(a(j)*a(j) + a(j+1)*a(j+1));
	if (((f(j)*a(j) + f(j+1)*a(j+1)) > -FRICTION_TOL*ff*aa) &&
	    aa > FRICTION_TOL) {
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("=== f*a broken for %d\n", j);
	  }
	  givingUpIdx = j;
	} else {
	  if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NCf->Cf\n", j);
	  lastSet = &NCf;
	  Cf.addInt(j);
	}
      }
    }

    if (givingUpIdx >= 0) {
      if (G2.isPresent(givingUpIdx)) {
	// we've already given up on this one before, and may be in a loop.
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("%d already present in G2.\n", givingUpIdx);
	}
	constraint *c = constraintFromIndex[givingUpIdx];
	if (IS_OF_TYPE(c, frictionContact, 1)) {
	  frictionContact *fc = (frictionContact *)c;
	  if (givingUpIdx == c->findex) {
	    if (fc->sliding == 2) {
	      // we've alread given up on the frictional conditions for this
	      // one.  recompute dx and dy to oppose velocity.
	      fc->dx = -fc->Cdot(0)/FRICTION_SLIDE_TOL;
	      fc->dy = -fc->Cdot(1)/FRICTION_SLIDE_TOL;

	      // we want to use muS, but later we'll multiply by muD so
	      // divide by muD now.
	      fc->dx *= fc->muS/fc->muD;
	      fc->dy *= fc->muS/fc->muD;
	      fc->sliding = 1;
	      if (verboseLevel >= SO_INFO) {
		logPrintf("Recomputing pseudo-sliding direction: %d", 
			  fc->findex+1);
		logPrintf("  (dx, dy) = %g %g\n", fc->dx, fc->dy);
	      }
	    }
	  } else {
	    // we're giving up on the frictional conditions.  convert to
	    // pseudo-sliding, and maintain current direction
	    if (verboseLevel >= SO_INFO) {
	      logPrintf("Converting to pseudo-sliding: %d", givingUpIdx);
	    }
	    fc->dx *= fc->muS/fc->muD;
	    fc->dy *= fc->muS/fc->muD;
	    fc->sliding = 2;
	    S.addInt(fc->findex+1);
	    S.addInt(fc->findex+2);
	  } 
	}
      } else {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== giving up on %d\n", 
						givingUpIdx);
	G.addInt(givingUpIdx);
	G2.addInt(givingUpIdx);
      }
      gaveUp = 1;
    }
  }

  if (verboseLevel >= SO_ERRORS) {
    logError("constraintSolver::driveToZero");
    logPrintf("  reached timeout.\n");
    logPrintf("  last step: %g\n", s);
    logPrintf("  timeout: %d\n", timeout);
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
    PRINT_VECTOR(df);
    PRINT_VECTOR(da);
    PRINT_MATRIX(A);

    printSet("U", U);
    printSet("C", C);
    printSet("NC", NC);
    printSet("Lp", Lp);
    printSet("Ln", Ln);
    printSet("Cf", Cf);
    printSet("NCf", NCf);
    printSet("S", S);
    logPrintf("debugCount: %d\n", constraintDebugCount);
  }

  // failed; remove unsatisfied constraints from any sets they're in
  for (i = 0; i < U.n; i++) {
    int d = U.getInt(i);
    constraint *c = constraintFromIndex[d];
    if (c->isFrictional(d)) {
      // remove both friction directions
      C.removePtr((void *)(c->findex+1));
      Cf.removePtr((void *)(c->findex+1));
      NC.removePtr((void *)(c->findex+1));
      NCf.removePtr((void *)(c->findex+1));
      C.removePtr((void *)(c->findex+2));
      Cf.removePtr((void *)(c->findex+2));
      NC.removePtr((void *)(c->findex+2));
      NCf.removePtr((void *)(c->findex+2));
    } else {
      C.removePtr((void *)d);
      Cf.removePtr((void *)d);
      NC.removePtr((void *)d);
      NCf.removePtr((void *)d);
      Lp.removePtr((void *)d);
      Ln.removePtr((void *)d);
    }
  }
  

  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// void constraintSolver::updateS(void)
//   computes S, the indices of the components of sliding frictional
//   contacts
//
//////////////////////////////////////////////////////////////////////

void constraintSolver::updateS(void) {
  int i;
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
}

int constraintSolver::verifyForces(void) {
  int i, j;
  int ok = 1;

  for (i = 0; i < constraints.n; i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      if (!c->satisfied(a, f, j)) {
	ok = 0;
	logError("constraintSolver::verifyForces");
	logPrintf("constraint %s, dim %d not satisifed.\n", c->className(), j);
	logPrintf("  a(%d) = %g  f(%d) = %g\n", c->findex+j, a(c->findex+j), 
		  c->findex+j, f(c->findex+j));
	PRINT_VECTOR(a);
	PRINT_VECTOR(f);
	logPrintf("constraintDebugCount: %d  patchDebugCount: %d\n",
		  constraintDebugCount, patchDebugCount);
      }
    }
  }

  return ok;
}



//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeForces(ptrList *bconstraints, 
// 				       ptrList *uconstraints,
//				       const vector &TmV,
// 				       int &appliedImpulse)
//   computes contact and constraint forces satisifying all of the 
//   constraint conditions.  This is based on [1] (see comments
//   at top of file), but solves for multiple forces simultaneously.
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeForces(ptrList *bconstraints, 
				    ptrList *uconstraints,
				    const vector &TmV,
				    int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(cfg->numDOFs);  // change to torque vector
  ptrList U(n);

 reset:
  verboseLevel = constraintVerboseLevel;
  constraints.clear();
  C.clear();
  NC.clear();
  Cf.clear();
  NCf.clear();
  Lp.clear();
  Ln.clear();
 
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
      logError("constraintSolver::computeConstraintForces()");
      logPrintf("composeA() failed.\n");
      logPrintf("debugCount: %d\n", constraintDebugCount);
    }
    return 0;
  }

  if (constraintApplyImpulses) {
    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    appliedImpulse = computeImpulse();

    if (appliedImpulse) {
      int retval = applyImpulse();
      if (retval == 2) {
	// impulse caused some constraints to deactivate (probably stiction
	// constraints); recompute matrices and everything
	appliedImpulse = 1;
	goto reset;
      } else if (retval == 1) appliedImpulse = 1;
    }
  }

  // look out, I actually use a GOTO below!
 restart:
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

  updateS();

  if (constraintComputeForces) {
    ////////////////////////////////////////
    // compute constraint forces
    ////////////////////////////////////////
    int satisfied;
    int doFriction = 0;
    int normalSatisfied;
    int gaveUp;
    int hasFriction = 0;
    int firstTime = 1;

    do {
      satisfied = 1;
      normalSatisfied = 1;
      U.clear();
      gaveUp = 0;

      for (i = 0; i < constraints.n; i++) {
	int addConstraint = 0;
	constraint *c = (constraint *)(constraints.list[i]);

	for (j = 0; j < c->dim(); j++) {
	  if (c->isFrictional(j+c->findex)) {
	    // if sliding, don't handle here 
	    if (((frictionContact *)c)->sliding) continue;
	    hasFriction = 1;
	    // if we're not doing friction now, skip this component
	    if (!doFriction) continue;
	    // if this is the first time through, add this constraint
	    // to initialize the index sets
	    if (firstTime) addConstraint = 1;
	  } 
	  if (firstTime && !doFriction && !c->isBilateral()) addConstraint = 1;
	  if (addConstraint || !c->satisfied(a, f, j)) {
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("constraint %d, (%s) dim %d (d = %d) not satisfied\n",
			i, c->className(), j, j+c->findex);
	      logPrintf("a(%d) = %g\n", j+c->findex, a(j+c->findex));
	    }
	    if (c->isFrictional(j+c->findex)) {
	      // add both of c's frictional coords
	      U.addInt(c->findex+1);
	      U.addInt(c->findex+2);
	      break;
	    } else U.addInt(j+c->findex);
	  }
	}
      }

      firstTime = 0;
      if (U.n > 0) {
	int retval = driveToZero(U, gaveUp);
	if (!retval) satisfied = 0;
	else if (retval == -1) {
	  if (verboseLevel >= SO_DEBUG) {
	    appliedImpulse = 1;
	    logPrintf("restarting after impulse.\n");
	  }
	  goto restart;
	} else if (retval == -2) {
	  appliedImpulse = 1;
	  if (verboseLevel >= SO_INFO) {
	    logPrintf("resetting after impulse.\n");
	  }
	  goto reset;
	}
      }
      if (gaveUp || U.n > 0) satisfied = 0;
      else normalSatisfied = 1;
      
      if (normalSatisfied && hasFriction && !doFriction) {
	// satisfied normal conditions but haven't done friction yet;
	// add friction conditions and loop again
	satisfied = 0;
	doFriction = 1;
	firstTime = 1;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("normal conditions satisfied; adding friction\n");
	}
      }
    } while (!satisfied); 
  }

  //verifyForces();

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
	logWarning("constraintSolver::computeForces");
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


//////////////////////////////////////////////////////////////////////
//
//  int constraintSolver::computeForcesIter(ptrList *bconstraints, 
//					    ptrList *uconstraints,
//					    const vector &TmV,
//					    int &appliedImpulse)
//  This is the older, (more) iterative version of computeForces()
//  that solves for forces one-at-a-time rather than simultaneously
//  See [1] for details.
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeForcesIter(ptrList *bconstraints, 
					ptrList *uconstraints,
					const vector &TmV,
					int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(cfg->numDOFs);  // change to torque vector
  ptrList U(n);

  verboseLevel = constraintVerboseLevel;

 reset:
  constraints.clear();
  C.clear();
  NC.clear();
  Cf.clear();
  NCf.clear();
 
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

  if (!composeMatrices(TmV)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("constraintSolver::computeConstraintForces()");
      logPrintf("composeA() failed.\n");
      logPrintf("debugCount: %d\n", constraintDebugCount);
    }
    return 0;
  }

  if (constraintApplyImpulses) {
    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    appliedImpulse = computeImpulse();
    if (appliedImpulse) {
      int retval = applyImpulse();
      if (retval == 2) {
	// impulse caused some constraints to deactivate (probably stiction
	// constraints); recompute matrices and everything
	appliedImpulse = 1;
	goto reset;
      } else if (retval == 1) appliedImpulse = 1;
    }
  }

  // look out, I actually use a GOTO below!
 restart: 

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

  if (constraintComputeForces) {
    ////////////////////////////////////////
    // compute constraint forces
    ////////////////////////////////////////
    int satisfied;
    int doFriction = 0;
    int normalSatisfied;
    int gaveUp;
    int hasFriction = 0;
    int firstTime = 1;

    do {
      satisfied = 1;
      normalSatisfied = 0;
      U.clear();
      gaveUp = 0;

      for (i = 0; i < constraints.n && U.n == 0; i++) {
	int addConstraint = 0;
	constraint *c = (constraint *)(constraints.list[i]);
	for (j = 0; j < c->dim(); j++) {
	  if (c->isFrictional(j+c->findex)) {
	    if (((frictionContact *)c)->sliding) continue;
	    hasFriction = 1;
	    if (!doFriction) continue;
	    if (firstTime) addConstraint = 1;
	  } 
	  if (firstTime && !doFriction) addConstraint = 1;
	  if (addConstraint || !c->satisfied(a, f, j)) {
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("constraint %d, (%s) dim %d (d = %d) not satisfied\n",
			i, c->className(), j, j+c->findex);
	      logPrintf("a(%d) = %g\n", j+c->findex, a(j+c->findex));
	    }
	    if (c->isFrictional(j+c->findex)) {
	      // add both of c's frictional coords
	      U.addInt(c->findex+1);
	      U.addInt(c->findex+2);
	    } else {
	      if (firstTime && !c->isBilateral()) {
		// if c is bilateral, then it has already been added to C
		U.addInt(j+c->findex);
	      }
	    }
	    int retval = driveToZero(U, gaveUp);
	    if (retval == 0 || U.n > 0 || gaveUp) satisfied = 0;
	    else if (retval == -1) {
	      appliedImpulse = 1;
	      if (verboseLevel >= SO_INFO) {
		logPrintf("restarting after impulse.\n");
	      }
	      goto restart;
	    } else if (retval == -2) {
	      appliedImpulse = 1;
	      if (verboseLevel >= SO_INFO) {
		logPrintf("resetting after impulse.\n");
	      }
	      goto reset;
	    }
	  }
	}
      }
      firstTime = 0;
      if (satisfied) normalSatisfied = 1;

      if (normalSatisfied && hasFriction && !doFriction) {
	// satisfied normal conditions but haven't done friction yet;
	// add friction conditions and loop again
	satisfied = 0;
	doFriction = 1;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("normal conditions satisfied; adding friction\n");
	}
      }
    } while (!satisfied); 
  }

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
	logWarning("constraintSolver::computeForces");
	logPrintf("doSVD failed when solving for corrective forces\n");
	PRINT_MATRIX(A);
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

