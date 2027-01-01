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
//   $Id: csolve.cxx,v 1.39 2003/02/12 01:04:42 xrayjones Exp $
//
// Change history:
//   $Log: csolve.cxx,v $
//   Revision 1.39  2003/02/12 01:04:42  xrayjones
//   Added dependent include files
//
//   Revision 1.38  2002/03/20 16:49:33  xrayjones
//   Bug fixes
//
//   Revision 1.37  2002/03/19 16:59:00  xrayjones
//   Fixing rigidClosure bugs
//
//   Revision 1.36  2002/03/19 05:32:43  xrayjones
//   misc changes
//
//   Revision 1.35  2002/03/17 05:12:15  xrayjones
//   Fixed bugs
//
//   Revision 1.34  2002/03/17 00:02:34  xrayjones
//   Fixed memory bugs
//
//   Revision 1.33  2002/03/08 03:17:15  xrayjones
//   Featherstone stuff
//
//   Revision 1.32  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.31  2002/03/05 04:03:22  xrayjones
//   Featherstone constraints seem to be working.  Woo!
//
//   Revision 1.30  2002/03/05 01:41:22  xrayjones
//   Featherstone stuff
//
//   Revision 1.29  2002/03/04 15:44:20  xrayjones
//   Featherstone stuff
//
//   Revision 1.28  2002/03/02 21:53:09  xrayjones
//   Fixing more featherstone bugs
//
//   Revision 1.27  2002/03/02 17:31:23  xrayjones
//   Fixing impulse stuff for featherstone dynamics
//
//   Revision 1.26  2002/02/28 15:33:36  xrayjones
//   Featherstone constraint stuff
//
//   Revision 1.25  2002/02/28 02:06:22  xrayjones
//   Featherstone fixes
//
//   Revision 1.24  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.23  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.22  2002/01/27 20:20:43  xrayjones
//   Trying to get LAPACK SVD working
//
//   Revision 1.21  2001/12/13 18:26:38  xrayjones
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

#include <dynoLocal.h>
#pragma hdrstop

#include <ddglobals.h>
#include <ddRandom.h>
#include <svd.h>
#include <dynoConstraint.h>

#define USE_EXTRA_CHECKS 0

DEFINE_CLASS_ID(constraintSolver);

//////////////////////////////////////////////////////////////////////
//
// global, externally-visible variables used for debugging
//
//////////////////////////////////////////////////////////////////////

// handy place to tell your debugger to stop
void _cbpt(void) { logPrintf("=== at breakpoint"); }

// Constraints that are nearly dependent need huge forces to be fulfilled
// exactly, for example if a closed loop of links is close to a singular pose.
// Singular values of A smaller than this fraction of the largest one are taken
// for zero.  With 1e-8, some loops that start in a singular pose still diverge.
static const double DEPENDENT_TOL = 1e-6;

int constraintSolver::solveSystem(const matrix &A, vector &x, const vector &b,
                                  const std::vector<int> &ignored) {
  if (!useLUD || !doLUD(A, x, b, dataOrNull(ignored), 0, DEPENDENT_TOL)) {
    useLUD = 0;
    if (doSVD(A, x, b, NULL, NULL, NULL, dataOrNull(ignored),
              dataOrNull(ignored), DEPENDENT_TOL) == -1) {
      logError("solveSystem");
      logPrintf("  Singular matrix\n");
      return 0;
    }
  }
  return 1;
}

static void printSet(const char *name, std::vector<int> &p) {
  if (isize(p) > 0) {
    logPrintf("=== %s: ", name);
    for (int i = 0; i < isize(p); i++) logPrintf("%d ", p[i]);
    logPrintf("\n");
  }
}

static void printArr(const char *name, const std::vector<int> &arr) {
  logPrintf("%s: ", name);
  for (int val : arr) logPrintf("%d", val);
  logPrintf("\n");
}

static void printIgnored(constraintSolver *cs) {
  printArr("ignored", cs->ignored);
}

int constraintSolver::composeMatricesCommon(void) {
  int i, j;

  nullspaceCurrent = 0;
  // first figure out the dimensions of A by summing up the
  // dimensions of all constraints
  int newN = 0;
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->findex != newN && !useFeatherstoneConstraints) {
      // don't change the index for constraints if we're using featherstone
      c->setIndex(newN);
    }
    newN += c->dim();
  }

  // resize matrices and vectors if necessary
  if (newN != n) {
    n = newN;
    if (verboseLevel >= SO_DEBUG) logPrintf("new size: %d\n", n);
    A.resize(n, n);
    JcT.resize(mech->systemDOFs, n);
    Jc.resize(n, mech->systemDOFs);
    JcMinv.resize(n, mech->systemDOFs);
    b.resize(n);
    bc.resize(n);
    a.resize(n);
    f.resize(n);
    if (!bilateralOnly) {
      da.resize(n);
      df.resize(n);
      v1.resize(n);
      tol.resize(n);
    }

    x.resize(n);

    ignored.assign(n, 0);
    driveForce.assign(n, 0);
    sign.assign(n, 0);
    constraintFromIndex.resize(n);
  }

  f = 0;
  b = 0;
  A = 0;

  // build the index-to-constraint mapping for later convenience
  for (i = j = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      constraintFromIndex[c->findex + j] = c;
    }

    S.clear();
  }

  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);

    for (j = 0; j < c->dim(); j++) {
      if (!bilateralOnly) {
        // set tolerances appropriately
        if (c->isFrictional(c->findex + j)) {
          tol(c->findex + j) = FRICTION_TOL;
        } else
          tol(c->findex + j) = CONSTRAINT_TOL;
      }
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("constraint %d (%s)  findex = %d dim = %d\n", i, c->className(),
                c->findex, c->dim());
    }
    if (verboseLevel >= SO_ULTRASPEW) {
      if (!useFeatherstoneConstraints) {
        PRINT_MATRIX(c->Jc);
        vector ba = c->Jc * ((*mech->systemAcc));
        PRINT_VECTOR(ba);
      }
    }
  }

  if (!bilateralOnly) {
    ignored.assign(n, 0);
    sign.assign(n, 0);
    driveForce.assign(n, 0);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::composeMatrices(const vector &TmV)
//
// Composes A, Jc, B, and other intermediate matrices/vectors given the
// mechanism's mass matrix M, the jacobian for each constraint, and
// the constant vector TmV (computed by mechanism::computeDynamics).
// This vector comes from the dynamic equations
//   T = M*A + V  ->  TmV = T-V = M*A
//////////////////////////////////////////////////////////////////////
int constraintSolver::composeMatrices(const vector &TmV) {
  int i, j;

  if (!composeMatricesCommon()) {
    logError("constraintSolver::composeMatrices");
    logPrintf("  composeMatricesCommon() failed\n");
    return 0;
  }

  // spew debugging info if we're in the mood
  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(*mech->Ms);
    PRINT_MATRIX(*mech->Minvs);
    PRINT_VECTOR(*mech->Vs);
  }

  // next, build up the system's Jc (jacobian) matrix from the Jc matrices
  // of all constraints.  Also add bilateral contacts to C, since they'll
  // always be maintained.
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->jdirty) c->computeJacobian();

    for (j = 0; j < c->dim(); j++) {
      // each row of Jc is simply the row of coefficients from
      // a constraint's acceleration constraint s-val equation
      Jc.setRow(j + c->findex, c->getCoefficients(j) + 1);

      // the constant term is just the 0th entry
      bc(j + c->findex) = *(c->getCoefficients(j));
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("constraint %d (%s)  findex = %d dim = %d\n", i, c->className(),
                c->findex, c->dim());
    }
    if (verboseLevel >= SO_ULTRASPEW) {
      PRINT_MATRIX(c->Jc);
      vector ba = c->Jc * ((*mech->systemAcc));
      PRINT_VECTOR(ba);
    }
  }

  // the constraint matrix A is equal to Jc*inverse(M)*transpose(Jc).
  // well will be using Jc*inverse(M) later, so we'll save it to avoid
  // recomputing.
  transpose(JcT, Jc);
  mmult(JcMinv, Jc, *mech->Minvs);
  mmult(A, JcMinv, JcT);
  b = bc + JcMinv * TmV;
  a = b;

  if (verboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(JcT);
    PRINT_MATRIX(Jc);
    LPRINT_MATRIX(A);
    LPRINT_VECTOR(b);
    PRINT_VECTOR(bc);
  }

  return 1;
}

// Adds J*H to the rows of A that start at rowOffset.
static void addToA(matrix &A, const matrixX6 &J, const sparseColMatrix &H,
                   int rowOffset) {
  for (const sparseColMatrix::block &b : H.getBlocks()) {
    A.block(rowOffset, b.c0, J.rows(), b.m.cols()).noalias() +=
        J.lazyProduct(b.m);
  }
}

// Adds J*sa to the elements of b that start at rowOffset.
static void addToB(vector &b, const matrixX6 &J, const vector6 &sa,
                   int rowOffset) {
  b.segment(rowOffset, J.rows()).noalias() += J.lazyProduct(sa);
}

int constraintSolver::composeB(void) {
  int i;
  int j;

  b = 0;

  for (i = 0; i < isize(constraints); i++) {
    constraint *c = getConstraint(i);
    if (!c->active) continue;

    for (j = 0; j < isize(c->links); j++) {
      link *l = c->getLink(j);
      matrixX6 Jcl(c->dim(), 6);
      c->computeLinkJacobian(l, Jcl);
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("constraint %d, link %d\n", i, l->idx);
        PRINT_MATRIX(Jcl);
        PRINT_SMATRIX(l->H);
        PRINT_VECTOR(l->sa);
      }
      addToB(b, Jcl, l->sa, c->findex);
    }
    c->addConstantAccelerations(b.addr(c->findex));
  }
  return 1;
}

int constraintSolver::composeMatricesFeatherstone(void) {
  int i, j;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("in composeMatricesFeatherstone\n");
  }

  if (!composeMatricesCommon()) {
    logError("constraintSolver::composeMatrices");
    logPrintf("  composeMatricesCommon() failed\n");
    return 0;
  }

  for (i = 0; i < isize(constraints); i++) {
    constraint *c = getConstraint(i);
    if (!c->active) continue;

    for (j = 0; j < isize(c->links); j++) {
      link *l = c->getLink(j);
      matrixX6 Jcl(c->dim(), 6);
      c->computeLinkJacobian(l, Jcl);
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("constraint %d (%p), link %d\n", c->findex, c, l->idx);
        LPRINT_MATRIX(Jcl);
        LPRINT_SMATRIX(l->H);
        PRINT_VECTOR(l->sa);
      }
      addToA(A, Jcl, l->H, c->findex);
      addToB(b, Jcl, l->sa, c->findex);
    }
    c->addConstantAccelerations(b.addr(c->findex));
  }
  a = b;
  if (verboseLevel >= SO_DEBUG) {
    LPRINT_MATRIX(A);
    LPRINT_VECTOR(b);
  }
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

  if (!bilateralOnly) {
    // first, zero ignored[]
    ignored.assign(n, 0);

    for (i = 0; i < numConstraints(); i++) {
      constraint *c = getConstraint(i);
      if (c->isBilateral()) continue;

      // if c isn't bilateral, set the corresponding element
      // of ignored[] so that c will be ignored when solving
      // for the constraint force
      for (int j = 0; j < c->dim(); j++) {
        ignored[j + c->findex] = 1;
      }
    }
  }

  if (!bilateralOnly && verboseLevel >= SO_DEBUG) {
    logPrintf("computeBilateralForces:");
    printIgnored(this);
  }

  // solve for f
  f = 0;
  if (!solveSystem(A, f, -b, bilateralOnly ? std::vector<int>() : ignored) &&
      verboseLevel >= SO_ERRORS) {
    logError("constraintSolver::computeBilateralForces");
    logPrintf("  solveSystem failed to compute initial force.");
    logPrintf("debugCount: %d\n", constraintDebugCount);
    PRINT_MATRIX(A);
    PRINT_VECTOR(f);
    PRINT_VECTOR(b);
    return 0;
  }

  // compute a given our new value for f
  a = A * f + b;

  if (verboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
  }

  return 1;
}

void constraintSolver::computeImpulseVector(vector &bi) {
  int i, j;
  if (useFeatherstoneConstraints) {
    vector6 sv;
    bi = 0;

    for (i = 0; i < isize(constraints); i++) {
      constraint *c = getConstraint(i);
      if (!c->active) continue;

      for (j = 0; j < isize(c->links); j++) {
        link *l = c->getLink(j);
        matrixX6 Jcl(c->dim(), 6);
        c->computeLinkJacobian(l, Jcl);
        sv.setSV(l->omega, l->v);
        addToB(bi, Jcl, sv, c->findex);
      }
    }
    bi.negate();
  } else {
    bi = -(Jc * (*mech->systemVel));
  }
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

  dvel.resize(mech->systemDOFs);

  // figure out which constraints need an impulse.  set ignored to 0
  // for constraints that need an impulse, and 1 o/w
  for (i = 0; i < isize(constraints); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      if (c->needsImpulse(j)) {
        ignored[c->findex + j] = 0;
        applyImpulse = 1;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("constraint %s (findex = %d), dim %d needs impulse\n",
                    c->className(), c->findex, j);
          logPrintf("  ");
          PRINT_VECTOR(c->Cdot);
        }
      } else
        ignored[c->findex + j] = 1;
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
  vector bi(n);

  computeImpulseVector(bi);

  dvel = 0;

  // make sure we include bilateral constraints here, since we don't
  // want to break them by applying the impulse
  for (i = 0; i < n; i++) {
    constraint *c = constraintFromIndex[i];
    if (c->isBilateral() && c->transmitsImpulse()) ignored[i] = 0;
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
      // PRINT_MATRIX(MinvJcT);
      PRINT_MATRIX(A);
      PRINT_VECTOR(bi);
      printIgnored(this);
    }

    // solve for an impulse x
    if (!solveSystem(A, x, bi, ignored)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeImpulse");
        logPrintf("solveSystem failed\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      dvel = 0;
      return 0;
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(x);
    }

    if (!useFeatherstoneConstraints) {
      dvel = x * JcMinv;
    }
    vector b2 = A * x - bi;

    // compute the new velocity at each contact

    satisfied = 1;

    for (i = 0; i < n; i++) {
      constraint *c = constraintFromIndex[i];
      if (ignored[i] && b2(i) < -c->cDotTol && !c->isFrictional(i) &&
          c->transmitsImpulse()) {
        // our impulse caused the velocity at this point to be
        // negative; add this constraint to the system and try again
        ignored[i] = 0;
        satisfied = 0;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("adding constraint %d to impulseComputation\n", i);
        }
      }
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

  dvel.resize(mech->systemDOFs);

  for (i = 0; i < n; i++) {
    ignored[i] = 1;
  }

  // figure out which friction constraints need impulses
  for (i = 0; i < isize(constraints); i++) {
    constraint *c = getConstraint(i);
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      if (!fc->sliding) continue;
      if (da(c->findex) * df(c->findex) <= 0) {
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("  inconsistent: %d\n", c->findex);
        }
        // we've found an inconsistent contact
        ignored[c->findex] = 0;
        ignored[c->findex + 1] = 0;
        ignored[c->findex + 2] = 0;
        applyImpulse = 1;
      }
    }
  }

  if (!applyImpulse) {
    if (verboseLevel >= SO_ERRORS) {
      logError("constraintSolver::computeConsistencyImpulse");
      logPrintf("===no impulses needed!\n");
    }
    return 0;
  }

  // matrix MinvJcT = *mech->Minvs*JcT;
  vector bi(n);
  computeImpulseVector(bi);
  dvel = 0;

  // need to make sure that bilateral constraints are observered
  for (i = 0; i < n; i++) {
    constraint *c = constraintFromIndex[i];
    if (c->isBilateral() && c->transmitsImpulse()) ignored[i] = 0;
  }

  while (!satisfied) {
    iterations++;
    if (verboseLevel >= SO_DEBUG) {
      // PRINT_MATRIX(MinvJcT);
      PRINT_MATRIX(A);
      PRINT_VECTOR(bi);
      printIgnored(this);
    }

    if (!solveSystem(A, x, bi, ignored)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeImpulse");
        logPrintf("solveSystem failed\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      dvel = 0;
      return 0;
    }

    satisfied = 1;

    vector b2 = A * x - bi;

    for (i = 0; i < n; i++) {
      constraint *c = constraintFromIndex[i];
      if (ignored[i] && b2(i) < -c->cDotTol && !c->isFrictional(i) &&
          c->transmitsImpulse()) {
        ignored[i] = 0;
        satisfied = 0;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("adding constraint %d to impulseComputation\n", i);
        }
      }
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
//   applies the impulse dvel (or x) computed by computeImpulse() or
//   computeConsistencyImpulse().  Mostly just updates the
//   mechanism's state variables and then calls
//   mechanism::updateAfterImpulse() to update s-val constant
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

  if (verboseLevel >= SO_DEBUG) {
    LPRINT_VECTOR(*mech->systemVel);
    LPRINT_VECTOR(*mech->systemAcc);
  }

  // whether the impulse moved a joint that was held by friction
  auto deactivated = [this] {
    for (int k = 0; k < numConstraints(); k++) {
      constraint *c = getConstraint(k);
      if (!c->active && !c->transmitsImpulse()) return true;
    }
    return false;
  };

  if (useFeatherstoneConstraints) {
    mech->applyImpulseF(x);
    if (deactivated()) return 2;
    composeB();
  } else {
    // need to update mechanism state; re-evaluate s-vals to reflect changes
    vector TmV(mech->systemDOFs);
    *mech->systemVel += dvel;

    mech->updateAfterImpulse(&TmV);
    if (deactivated()) return 2;

    // need to recompute bc, since it depends on constraint::eval()
    // also, check to see if any constraints have become deactivated by
    // the impulse (stiction, for example, if a joint velocity is now
    // nonzero).  Note that technically we should also see if any new
    // constraints are active, but that could lead to infinite loops so
    // we'll skip it.

    for (i = 0; i < numConstraints(); i++) {
      constraint *c = getConstraint(i);
      for (j = 0; j < c->dim(); j++) {
        bc(j + c->findex) = *(c->getCoefficients(j));
      }
    }

    // update b as well
    b = bc + JcMinv * TmV;
  }
  a = b;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("constraintSolver::applyImpulse\n");
    PRINT_VECTOR(*mech->Vs);
    PRINT_VECTOR(b);
    PRINT_VECTOR(a);
    PRINT_VECTOR(bc);
    LPRINT_VECTOR(*mech->systemVel);
    LPRINT_VECTOR(*mech->systemAcc);
  }

  return 1;
}

void constraintSolver::computeAf(std::vector<int> &D) {
  Af.resize(n, n);
  Rf.resize(n, n);
  Rf.makeIdentity();
  Af = 0;

  for (int i = 0; i < isize(D); i++) {
    int k = D[i];  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex + 1) continue;  // handle w/ 1st component
    int j = fc->findex;                 // index of normal component
    if (fc->sliding) {
      // use dynamic coefficient of friction
      Rf(k, j) += fc->muD * fc->dx;
      Rf(k + 1, j) += fc->muD * fc->dy;
    } else {
      // use static coefficient of friction
      Rf(k, j) += fc->muS * fc->dx;
      Rf(k + 1, j) += fc->muS * fc->dy;
    }
    // Rf(k, k) = 0;
    // Rf(k+1, k+1) = 0;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("findex = %d, k = %d mu = %.2f   (%.3f, %.3f)\n", j, k,
                fc->sliding ? fc->muD : fc->muS, fc->dx, fc->dy);
      logPrintf("  Rf(%d, %d) = %.3f\n", k, j, Rf(k, j));
      logPrintf("  Rf(%d, %d) = %.3f\n", k + 1, j, Rf(k + 1, j));
    }
  }

  // is it ok to use ignored here? maybe not!  only want to ignore
  // forces/accelerations in U--still need to worry about those
  // in NCf/S
  // mmult(Af, A, Rf), ignored, ignored);
  mmult(Af, A, Rf);
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeFDirection(std::vector<int> &U)
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeFDirection(std::vector<int> &U) {
  int i, j;
  int d;
  vector adir(n);
  std::vector<int> D;

  df = 0;
  v1 = 0;
  adir = 0;

  sign.assign(n, 0);

  for (i = 0; i < isize(U); i++) {
    d = U[i];
    constraint *c = constraintFromIndex[d];
    if (driveForce[d]) {
      if (fabs(f(d)) < tol(d))
        sign[d] = 0;
      else if (f(d) > 0)
        sign[d] = -1;
      else
        sign[d] = 1;
      adir(d) = -f(d);
    } else {
      if (c->isFrictional(d) || c->isBilateral()) {
        // force should oppose acceleration
        if (fabs(a(d)) < tol(d))
          sign[d] = 0;
        else if (c->isFrictional(d) && a(d) > 0)
          sign[d] = -1;
        else
          sign[d] = 1;
      } else
        sign[d] = 1;  // unilateral or normal force; always +ve
      adir(d) = -a(d);
    }
    if (IS_OF_TYPE(c, frictionContact, 1)) {
      frictionContact *fc = (frictionContact *)c;
      if (fc->sliding && d == fc->findex) {
        // we're driving this index, but also need to drive the
        // friction directions
        adir(c->findex + 1) = fc->muD * fc->dx * adir(d);
        adir(c->findex + 2) = fc->muD * fc->dy * adir(d);
      }
    }
  }

  D = NCf;
  mergeUnique(D, S);

  adir.normalize();
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(adir);

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("--computeFDirection--\n");
    printSet("U", U);
    printSet("D", D);
    printIgnored(this);
    logPrintf("sign: ");
    for (i = 0; i < n; i++) {
      logPrintf("%c", sign[i] == 0 ? '0' : (sign[i] > 0 ? '+' : '-'));
    }
    logPrintf("\n");
    printArr("driveForce", driveForce);
  }

  if (isize(C) > 0) {
    for (i = 0; i < isize(U); i++) {
      d = U[i];
      constraint *c = constraintFromIndex[d];

      // compute the contribution from v1 from the dth column of A
      for (j = 0; j < n; j++) {
        ignored[j] = 1;
        v1(j) -= adir(d) * A(j, d);
      }

      if (IS_OF_TYPE(c, frictionContact, 1)) {
        frictionContact *fc = (frictionContact *)c;
        if (fc->sliding && d == fc->findex) {
          // we'll also have to add in components from c's frictional
          // components
          for (j = 0; j < n; j++) {
            v1(j) -= (adir(c->findex + 1) * A(j, c->findex + 1) +
                      adir(c->findex + 2) * A(j, c->findex + 2));
          }
        }
      }
    }

    // now, set ignored to zero for every j that's in C
    for (i = 0; i < isize(C); i++) {
      j = C[i];
      ignored[j] = 0;
    }

    // same for Cf
    for (i = 0; i < isize(Cf); i++) {
      frictionContact *fc = (frictionContact *)(constraintFromIndex[Cf[i]]);
      // we could be working on the other component of a force
      // in Cf, so check for that
      if (!contains(U, fc->findex + 1)) ignored[fc->findex + 1] = 0;
      if (!contains(U, fc->findex + 2)) ignored[fc->findex + 2] = 0;
    }

    if (isize(D) == 0) {
      // don't have to worry about keeping friction forces satisfied
      if (!solveSystem(A, x, v1, ignored)) {
        if (verboseLevel >= SO_ERRORS) {
          logError("constraintSolver::computeFDirection");
          logPrintf("  solveSystem() failed, constraint\n");
          logPrintf("C.n: %d\n", isize(C));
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

      if (!solveSystem(Af, x, v1, ignored)) {
        if (verboseLevel >= SO_ERRORS) {
          logError("constraintSolver::computeFDirection");
          logPrintf("  solveSystem() failed\n");
          logPrintf("C.n: %d\n", isize(C));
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
        // this entry was computed by solveSystem() above
        df(i) = x(i);
      }  // else leave entry alone
    }
  }

  // fill in driving entries of df
  // this loop skips the friction components of forces being driven;
  // they'll get accounted for in the next loop over D
  for (i = 0; i < isize(U); i++) {
    d = U[i];
    df(d) = adir(d);
    // df(d) = sign[d];
  }

  // compute dfx, dfy for constraints in D
  for (i = 0; i < isize(D); i++) {
    int k = D[i];  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex + 1) continue;  // handle w/ 1st component
    double dfn = df(fc->findex);
    if (fc->sliding) {
      df(k) = fc->muD * fc->dx * dfn;
      df(k + 1) = fc->muD * fc->dy * dfn;
    } else {
      df(k) = fc->muS * fc->dx * dfn;
      df(k + 1) = fc->muS * fc->dy * dfn;
    }
  }

  return 1;
}

double constraintSolver::computeNullspaceFStep(std::vector<int> &U) {
  int i, j, retval;
  std::vector<int> D;

  D = NCf;
  mergeUnique(D, S);

  if (isize(D) > 0) {
    // first, compute Af.  don't ignore any rows/cols when computing it, so
    // we need to zero ignored[]
    ignored.assign(n, 0);
    computeAf(D);
  }

  // by default, ignore all rows (output)
  for (i = 0; i < n; i++) {
    ignored[i] = 1;
  }

  // now, set ignored to zero for every j that's in C
  for (i = 0; i < isize(C); i++) {
    j = C[i];
    ignored[j] = 0;
  }

  // same for Cf
  for (i = 0; i < isize(Cf); i++) {
    frictionContact *fc = (frictionContact *)(constraintFromIndex[Cf[i]]);
    ignored[fc->findex + 1] = 0;
    ignored[fc->findex + 2] = 0;
  }

  // want to keep same acceleration for i in NCf, so set ignored to 0 for
  // these entries
  for (i = 0; i < isize(NCf); i++) {
    frictionContact *fc = (frictionContact *)(constraintFromIndex[NCf[i]]);
    ignored[fc->findex + 1] = 0;
    ignored[fc->findex + 2] = 0;
  }

  if (isize(D) == 0) {
    retval = findNullspace(A, NS);
  } else {
    retval = findNullspace(Af, NS, dataOrNull(ignored));
  }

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
    if (isize(D) == 0) {
      PRINT_MATRIX(A);
    } else {
      PRINT_MATRIX(Af);
    }
    PRINT_MATRIX(NS);
    PRINT_MATRIX(PNS);
  }

  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(f);
  df = PNS * f;
  df.negate();

  for (i = 0; i < isize(D); i++) {
    int k = D[i];  // index of 1st frictional component
    frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
    if (k != fc->findex + 1) continue;  // handle w/ 1st component
    j = fc->findex;                     // index of normal component
    if (fc->sliding) {
      df(k) = fc->muD * fc->dx * df(j);
      df(k + 1) = fc->muD * fc->dy * df(j);
    } else {
      df(k) = fc->muS * fc->dx * df(j);
      df(k + 1) = fc->muS * fc->dy * df(j);
    }
  }
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(df);

  double fdfSum = 0, dfSqSum = 0;
  for (i = 0; i < n; i++) {
    fdfSum += f(i) * df(i);
    dfSqSum += df(i) * df(i);
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("fdfSum: %g  dfSqSum: %g\n", fdfSum, dfSqSum);
  }

  if (dfSqSum < CONSTRAINT_TOL || fabs(fdfSum) < CONSTRAINT_TOL) {
    // df is zero; we are trying to move in a direction perpendicular to
    // the nullspace (or f is already 0), so return 0
    return -1;
  }

  double smax = -fdfSum / dfSqSum;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("smax: %g\n", smax);
  }
  return smax;
}

static double computeForceLimitStep(vector &f, vector &df, constraint *c,
                                    int &limited, int i) {
  double s = HUGE_VAL, s2;
  int ci = i - c->index();

  if (df(i) > 0) {
    if (c->hasPosLimit(ci)) {
      s = (c->maxForce[ci] - f(i)) / df(i);
      limited = 1;  // limited in +ve dir; d should move to Lp
    }
  } else if (df(i) < 0 && c->hasNegLimit(ci)) {
    s2 = (c->minForce[ci] - f(i)) / df(i);
    if (s2 < s) {
      s = s2;
      limited = -1;  // limited in -ve dir; d should move to Ln
    }
  }

  return s;
}

//////////////////////////////////////////////////////////////////////
//
// double constraintSolver::maxStep(std::vector<int> &U, int &j, int &limited)
//   computes the maximum step that can be taken in the df direction.
//
//////////////////////////////////////////////////////////////////////
double constraintSolver::maxStep(std::vector<int> &U, int &j, int &limited) {
  double s = HUGE_VAL;
  double s2;
  int i, d, k;
  int zeroStep = -1;
  int limitDir;

  j = -1;

  // first check stepsizes for indices in U
  for (i = 0; i < isize(U); i++) {
    d = U[i];
    constraint *c = constraintFromIndex[d];

    // if we're driving d's force to zero, check the stepsize for that
    if (driveForce[d]) {
      s2 = -f(d) / df(d);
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
      if (fabs(a(d)) > tol(d) && da(d) * a(d) < 0) {
        s2 = -a(d) / da(d);
        if (s2 < 0) s2 = 0;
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
          if (s2 < 0) s2 = 0;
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
        if (s2 < 0) s2 = 0;
        if (s2 < s) {
          s = s2;
          j = d;
          limited = limitDir;
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("maxStep[forceLimit1]: j = %d, s = %g limited = %d\n", j,
                      s, limited);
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
  for (k = 0; k < isize(C); k++) {
    i = C[k];
    constraint *Cc = constraintFromIndex[i];

    if (df(i) < -CONSTRAINT_TOL && !Cc->isBilateral()) {
      s2 = Cc->computeFStep(a, da, f, df, i);
      if (s2 < 0) s2 = 0;
      if (s2 < s) {
        limited = 0;
        s = s2;
        j = i;
        if (verboseLevel >= SO_DEBUG)
          logPrintf("maxStep[f]: j = %d, s = %g\n", j, s);
      }
    }
    s2 = computeForceLimitStep(f, df, Cc, limitDir, i);
    if (s2 < 0) s2 = 0;
    if (s2 < s) {
      s = s2;
      j = i;
      limited = limitDir;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("maxStep[forceLimit2]: j = %d, s = %g limited = %d\n", j, s,
                  limited);
      }
    }
  }

  // for constraints in NC, compute step size that will make a(i) zero
  for (k = 0; k < isize(NC); k++) {
    i = NC[k];
    constraint *Cc = constraintFromIndex[i];
    if (da(i) < -CONSTRAINT_TOL && !Cc->isBilateral()) {
      s2 = Cc->computeAStep(a, da, f, df, i);
      if (s2 < 0) s2 = 0;
      if (s2 < s) {
        s = s2;
        j = i;
        limited = 0;
        if (verboseLevel >= SO_DEBUG)
          logPrintf("maxStep[a]: j = %d, s = %g\n", j, s);
      }
    }
  }

  // for constraints in Cf, compute step size that will make (fx, fy) greater
  // than muS*fn
  for (k = 0; k < isize(Cf); k++) {
    i = Cf[k];
    constraint *Cc = constraintFromIndex[i];
    int otherD = Cc->findex + 1;
    if (otherD == i) otherD = Cc->findex + 2;
    if (contains(U, otherD)) {
      // we're working on the other component of c
      if (driveForce[otherD]) continue;
    }
    s2 = Cc->computeFStep(a, da, f, df, i);
    if (s2 < 0) s2 = 0;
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
  for (k = 0; k < isize(NCf); k++) {
    i = NCf[k];
    constraint *Cc = constraintFromIndex[i];
    s2 = Cc->computeAStep(a, da, f, df, i);
    if (s2 < 0) s2 = 0;

    if (s2 < s) {
      s = s2;
      j = i;
      limited = 0;
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("maxStep[af]: j = %d, s = %g\n", j, s);
      }
    }
  }

  for (i = 0; i < isize(U); i++) {
    d = U[i];
    constraint *c = constraintFromIndex[d];

    if (c->isFrictional(d) && j != c->findex + 1 && j != c->findex + 2) {
      // the constraint being driven is frictional but wasn't responsible
      // for the stepsize limit, so we need to clear c's atForceLimit
      // flag
      ((frictionContact *)c)->atForceLimit = 0;
    }
  }

  return s;
}

// Several constraints can hold the same motion, for example if a joint rests on
// its limit while friction or a closed loop of links holds it, too. Then df is
// a set of forces between them that has no effect, and they can't correct their
// errors independently. The errors are small, so do without these corrections.
// Returns whether there were any.
bool constraintSolver::dropCorrections(void) {
  const double max = d2kMath::base(df).cwiseAbs().maxCoeff();
  bool dropped = false;
  for (int i = 0; i < n; i++) {
    if (fabs(df(i)) <= DEPENDENT_TOL * max || cc(i) == 0) continue;
    dropCorrection[i] = 1;
    dropped = true;
  }
  return dropped;
}

// No force has an effect on some rows, for example if a pin should move a link
// in a direction in which its joints can't. If there are only bilateral
// constraints, their accelerations are as small as possible, but not zero. Do
// the same here. Returns whether there were any such rows among those in U.
bool constraintSolver::ignoreUnreachable(const std::vector<int> &U) {
  const double scale = d2kMath::base(A).cwiseAbs().maxCoeff() *
                       d2kMath::base(df).cwiseAbs().maxCoeff();
  bool found = false;
  for (int d : U) {
    if (!constraintFromIndex[d]->isBilateral() || unreachable[d]) continue;
    if (fabs(da(d)) > DEPENDENT_TOL * scale) continue;
    unreachable[d] = 1;
    found = true;
  }
  return found;
}

bool constraintSolver::isSatisfied(constraint *c, int j) {
  return unreachable[c->findex + j] || c->satisfied(a, f, j);
}

// Puts the bilateral constraints, which are always maintained, into C, and
// clears the other sets.
void constraintSolver::resetSets(void) {
  C.clear();
  NC.clear();
  Cf.clear();
  NCf.clear();
  Lp.clear();
  Ln.clear();
  for (int i = 0; i < numConstraints(); i++) {
    const constraint *c = getConstraint(i);
    if (!c->isBilateral()) continue;
    for (int j = 0; j < c->dim(); j++) C.push_back(c->findex + j);
  }
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::driveToZero(std::vector<int> &U, int &gaveUp)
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
//    -3 - restart without some of the corrections; see dropCorrections()
//         and ignoreUnreachable()
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::driveToZero(std::vector<int> &U, int &gaveUp) {
  int i, j = -1, k, lastJ = -1;
  int timeout = n * n / 4;
  double s = 1, lastStep, smax;
  vector a2(n);
  std::vector<int> *lastSet = NULL;
  int removeJ;
  int d;
  constraint *c;
  int limited = 0;
  std::vector<int> G;
  int Ghead = 0;
  std::vector<int> G2;
  int givingUpIdx = -1;
  int noUchange = 0;

  if (timeout < 20) timeout = 20;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("driveToZero()\n");
  }

  driveForce.assign(n, 0);
  gaveUp = 0;

  // see if we need to drive any friction forces to zero--these are
  // constraints that were given up on earlier. if we had just set their
  // corresponding forces to zero, some other constraints might have been
  // broken.  Note that non-frictional forces that we've given up on don't
  // need to be driven to zero, since we give up on them only when
  // the cycle between NC and C (and thus have zero force already)
  for (i = 0; i < isize(U); i++) {
    d = U[i];
    c = constraintFromIndex[d];

    if (c->isFrictional(d)) {
      if (fabs(f(c->findex + 1)) > tol(d)) driveForce[c->findex + 1] = 1;
      if (fabs(f(c->findex + 2)) > tol(d)) driveForce[c->findex + 2] = 1;
    }
  }

  for (int lim = 0; lim < timeout && noUchange < 10 * n; lim++, noUchange++) {
    constraintDebugCount++;
    if (verboseLevel >= SO_DEBUG)
      logPrintf("\n=== debug count: %d\n", constraintDebugCount);
    if (constraintDebugCount >= constraintBreakpoint &&
        constraintBreakpoint >= 0) {
      if (verboseLevel < 0)
        verboseLevel = -verboseLevel;
      else if (verboseLevel < SO_DEBUG)
        verboseLevel = SO_DEBUG;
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
    for (i = 0; i < isize(U); i++) {
      int d = U[i];
      constraint *c = constraintFromIndex[d];

      if (isSatisfied(c, d - c->findex)) {
        noUchange = 0;
        driveForce[d] = 0;
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("=== constraint dim %d is also satisfied now.\n", d);
        }

        if (c->isFrictional(d)) {
          d = c->findex + 1;
          if (!contains(Cf, d) && !contains(NCf, d)) {
            if (fabs(a(c->findex + 1)) < tol(c->findex + 1) &&
                fabs(a(c->findex + 2)) < tol(c->findex + 2)) {
              if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Cf\n", d);
              Cf.push_back(d);
            } else {
              if (verboseLevel >= SO_DEBUG) {
                logPrintf("=== %d -> NCf\n", d);
                logPrintf(" a = (%g, %g) f = (%g, %g)\n", a(c->findex + 1),
                          a(c->findex + 2), f(c->findex + 1), f(c->findex + 2));
              }
              NCf.push_back(d);
            }
          } else if (verboseLevel >= SO_DEBUG) {
            logPrintf("%d was already present in Cf or NCf.\n", d);
          }
        } else {
          if (fabs(a(d)) < tol(d)) {
            if (c->hasPosLimit(d - c->findex) &&
                fabs(c->maxForce[d - c->findex] / f(d) - 1) < tol(d)) {
              if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Lp\n", d);
              Lp.push_back(d);
            } else if (c->hasNegLimit(d - c->findex) &&
                       fabs(c->minForce[d - c->findex] / f(d) - 1) < tol(d)) {
              if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> Ln\n", d);
              Ln.push_back(d);
            } else {
              if (verboseLevel >= SO_DEBUG) logPrintf("=== %d -> C\n", d);
              C.push_back(d);
            }
          } else {
            if (verboseLevel >= SO_DEBUG) {
              logPrintf("=== %d -> NC\n", d);
              logPrintf("   a(%d) = %g\n", d, a(d));
            }
            NC.push_back(d);
          }
        }
        removeAt(U, i);
        i--;
      } else if (driveForce[d] && fabs(f(d)) < tol(d)) {
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("=== f[%d] = %g\n", d, f(d));
        }
        driveForce[d] = 0;
        noUchange = 0;
      }
    }

    if (isize(U) == 0) {
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("no more constraints in U.\n");
      }
      if (isize(G) > 0) {
        int idx = randomInteger() % isize(G);
        int d = G[idx];
        removeAt(G, idx);

        if (verboseLevel >= SO_DEBUG) {
          logPrintf("adding constraint %d from G.  |G| = %d\n", d,
                    isize(G) - Ghead);
        }

        constraint *c = constraintFromIndex[d];
        if (c->isFrictional(d)) {
          // add both friction components
          U.push_back(d);
          U.push_back(d + 1);
          if (fabs(f(d)) > tol(d)) driveForce[d] = 1;
          if (fabs(f(d + 1)) > tol(d + 1)) driveForce[d + 1] = 1;
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("  adding other component %d\n", d + 1);
          }
        } else {
          U.push_back(d);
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
        logPrintf("  computeFDirection(%s, %d) failed.\n", c->className(), d);
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }

    da = A * df;
    // Forces that have no effect on an acceleration can change it by rounding.
    // They must not count as a way to drive it to zero.
    const double noise = 1e-14 * d2kMath::base(A).cwiseAbs().maxCoeff() *
                         d2kMath::base(df).cwiseAbs().maxCoeff();
    for (int k = 0; k < n; k++) {
      if (fabs(da(k)) <= noise) da(k) = 0;
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(df);
      PRINT_VECTOR(da);
    }

    lastStep = s;
    lastJ = j;
    removeJ = 0;

    s = maxStep(U, j, limited);

    if (j == -1 && (dropCorrections() || ignoreUnreachable(U))) return -3;

    if (j == -1) {
      if (computeConsistencyImpulse()) {
        // successfully applied impulse; clear sets and return -1
        // to indicate that things should be restarted
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("=== successfully applied impulse.\n");
        }
        if (applyImpulse() == 2) return -2;  // constraints were deactivated
        return -1;
      } else {
        if (verboseLevel >= SO_ERRORS) {
          logError("driveToZero");
          logPrintf("  unable to compute or apply impulse to resolve\n");
          logPrintf("  inconsistent mechanism.\n");
        }
        return 0;
      }
    }
    if (lastJ == j && fabs(lastStep) < 1e-9) {
      removeJ = 1;
    }
    f += s * df;
    a += s * da;

#if USE_EXTRA_CHECKS
    for (k = 0; k < NCf.n; k++) {
      int idx = NCf.getInt(k);
      frictionContact *fc = (frictionContact *)(constraintFromIndex[idx]);
      double fn = f(fc->findex);
      double fx = f(fc->findex + 1);
      double fy = f(fc->findex + 2);
      if (fx * fx + fy * fy - fc->muS * fc->muS * fn * fn > FRICTION_TOL) {
        logPrintf("Bad friction force found for constraint %d in NCf.\n", idx);
        logPrintf("fn: %g  fx: %g  fy: %g\n", fn, fx, fy);
        logPrintf("abs(ff): %g  mu*fn: %g\n", sqrt(fx * fx + fy * fy),
                  fc->muS * fn);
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
    if ((k = indexOf(U, j)) >= 0) {
      d = j;
      constraint *c = constraintFromIndex[d];

      if (!c->isFrictional(d)) {
        // not frictional; a(d) must be 0, or we've hit a force limit,
        // so we're done with this one
        if (limited == 0) {
          C.push_back(d);
        } else if (limited == 1) {
          Lp.push_back(d);
        } else {
          Ln.push_back(d);
        }
        removeAt(U, k);
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("=== %d ->%s\n", j,
                    limited == 0 ? "C" : (limited == 1 ? "Lp" : "Ln"));
          logPrintf("driveToZero: %d iterations for constraint %s, d = %d\n",
                    lim, c->className(), d);
        }
      } else {
        //
        // c is frictional
        //
        frictionContact *fc = (frictionContact *)c;
        int otherD = fc->findex + 2;
        if (otherD == d) otherD = fc->findex + 1;

        if (driveForce[fc->findex + 1] || driveForce[fc->findex + 2]) {
          // driving at least one force
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("=== f[%d] = %g\n", d, f(d));
          }

          driveForce[d] = 0;
        } else {  // not driving forces
          // driving acceleration

          if (fabs(a(d)) < tol(d)) {
            // don't need to drive a(d) any more
            removeAt(U, k);
            if (verboseLevel >= SO_DEBUG) {
              logPrintf("=== direction %d satisfied\n", d);
            }
            if (!contains(Cf, c->findex + 1)) {
              Cf.push_back(c->findex + 1);
              if (verboseLevel >= SO_DEBUG) {
                logPrintf("=== %d -> Cf\n", d);
              }
            } else if (verboseLevel >= SO_DEBUG) {
              logPrintf("=== leaving %d in Cf\n", d);
            }
          } else if (fc->atForceLimit) {
            // if the force limit has been reached then we need to add
            // c to NCf
            removeAt(U, k);
            k = indexOf(U, otherD);
            if (k >= 0) removeAt(U, k);

            // if c was in Cf, we have to remove it first
            k = indexOf(Cf, fc->findex + 1);
            if (k >= 0) {
              removeAt(Cf, k);
              if (verboseLevel >= SO_DEBUG) {
                logPrintf("=== %d removed from Cf\n", fc->findex + 1);
              }
            }
            if (verboseLevel >= SO_DEBUG)
              logPrintf("=== %d ->NCf\n", fc->findex + 1);
            NCf.push_back(fc->findex + 1);
            fc->computeDirection(f);
          }
        }
      }
    } else if ((k = indexOf(C, j)) >= 0) {
      removeAt(C, k);
      std::vector<int> *newSet;
      if (limited == 0)
        newSet = &NC;
      else if (limited == 1)
        newSet = &Lp;
      else
        newSet = &Ln;

      if (lastSet == newSet && removeJ) {
        givingUpIdx = j;
      } else {
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("=== %d C->%s\n", j,
                    limited == 0 ? "NC" : (limited == 1 ? "Lp" : "Ln"));
        }
        lastSet = &C;
        newSet->push_back(j);
      }
    } else if ((k = indexOf(NC, j)) >= 0) {
      removeAt(NC, k);
      if (lastSet == &C && removeJ) {
        givingUpIdx = j;
      } else {
        if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NC->C\n", j);
        lastSet = &NC;
        C.push_back(j);
      }
    } else if ((k = indexOf(Cf, j)) >= 0) {
      removeAt(Cf, k);
      if (lastSet == &NCf && removeJ) {
        givingUpIdx = j;
      } else {
        if (verboseLevel >= SO_DEBUG) logPrintf("=== %d Cf->NCf\n", j);
        lastSet = &Cf;
        NCf.push_back(j);
        frictionContact *fc = (frictionContact *)(constraintFromIndex[j]);
        fc->computeDirection(f);
      }
    } else if ((k = indexOf(NCf, j)) >= 0) {
      removeAt(NCf, k);
      if (lastSet == &Cf && removeJ) {
        givingUpIdx = j;
      } else {
        double ff = sqrt(f(j) * f(j) + f(j + 1) * f(j + 1));
        double aa = sqrt(a(j) * a(j) + a(j + 1) * a(j + 1));
        if (((f(j) * a(j) + f(j + 1) * a(j + 1)) > -FRICTION_TOL * ff * aa) &&
            aa > FRICTION_TOL) {
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("=== f*a broken for %d\n", j);
          }
          givingUpIdx = j;
        } else {
          if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NCf->Cf\n", j);
          lastSet = &NCf;
          Cf.push_back(j);
        }
      }
    }

    if (givingUpIdx >= 0) {
      if (contains(G2, givingUpIdx)) {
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
              fc->dx = -fc->Cdot(0) / FRICTION_SLIDE_TOL;
              fc->dy = -fc->Cdot(1) / FRICTION_SLIDE_TOL;

              // we want to use muS, but later we'll multiply by muD so
              // divide by muD now.
              fc->dx *= fc->muS / fc->muD;
              fc->dy *= fc->muS / fc->muD;
              fc->sliding = 3;
              if (verboseLevel >= SO_INFO) {
                logPrintf("Recomputing pseudo-sliding direction: %d",
                          fc->findex + 1);
                logPrintf("  (dx, dy) = %g %g\n", fc->dx, fc->dy);
              }
              noUchange = 0;
            }
          } else {
            // we're giving up on the frictional conditions.  convert to
            // pseudo-sliding, and maintain current direction
            if (verboseLevel >= SO_INFO) {
              logPrintf("Converting to pseudo-sliding: %d", givingUpIdx);
            }
            fc->dx *= fc->muS / fc->muD;
            fc->dy *= fc->muS / fc->muD;
            fc->sliding = 2;
            S.push_back(fc->findex + 1);
            S.push_back(fc->findex + 2);
            noUchange = 0;
          }
        }
      } else {
        if (verboseLevel >= SO_DEBUG)
          logPrintf("=== giving up on %d\n", givingUpIdx);
        G.push_back(givingUpIdx);
        G2.push_back(givingUpIdx);
      }
      gaveUp = 1;
    }
  }

  if (verboseLevel >= SO_WARNINGS) {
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
  for (i = 0; i < isize(U); i++) {
    int d = U[i];
    constraint *c = constraintFromIndex[d];
    if (c->isFrictional(d)) {
      // remove both friction directions
      removeValue(C, c->findex + 1);
      removeValue(Cf, c->findex + 1);
      removeValue(NC, c->findex + 1);
      removeValue(NCf, c->findex + 1);
      removeValue(C, c->findex + 2);
      removeValue(Cf, c->findex + 2);
      removeValue(NC, c->findex + 2);
      removeValue(NCf, c->findex + 2);
    } else {
      removeValue(C, d);
      removeValue(Cf, d);
      removeValue(NC, d);
      removeValue(NCf, d);
      removeValue(Lp, d);
      removeValue(Ln, d);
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
        S.push_back(c->findex + 1);
        S.push_back(c->findex + 2);
      }
    }
  }
}

int constraintSolver::verifyForces(void) {
  int i, j;
  int ok = 1;

  for (i = 0; i < isize(constraints); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      if (!c->satisfied(a, f, j)) {
        ok = 0;
        if (verboseLevel >= SO_WARNINGS) {
          logWarning("constraintSolver::verifyForces");
          logPrintf("constraint %s, dim %d not satisifed.\n", c->className(),
                    j);
          logPrintf("  a(%d) = %g  f(%d) = %g\n", c->findex + j,
                    a(c->findex + j), c->findex + j, f(c->findex + j));
          PRINT_VECTOR(a);
          PRINT_VECTOR(f);
          logPrintf("constraintDebugCount: %d\n", constraintDebugCount);
        }
      }
    }
  }

  return ok;
}

//////////////////////////////////////////////////////////////////////
//
// int constraintSolver::computeForces(std::vector<constraint *> *bconstraints,
// 				       std::vector<constraint *> *uconstraints,
//				       const vector &TmV,
// 				       int &appliedImpulse)
//   computes contact and constraint forces satisifying all of the
//   constraint conditions.  This is based on [1] (see comments
//   at top of file), but solves for multiple forces simultaneously.
//
//////////////////////////////////////////////////////////////////////
int constraintSolver::computeForces(std::vector<constraint *> *bconstraints,
                                    std::vector<constraint *> *uconstraints,
                                    const vector &InitialTmV,
                                    int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(mech->systemDOFs);  // change to torque vector
  std::vector<int> U;
  vector TmV = InitialTmV;

reset:

  bilateralOnly = 0;

  constraints.clear();

  // first, add active constraints to constraints[]
  if (bconstraints) {
    for (i = 0; i < isize(*bconstraints); i++) {
      bconstraint *c = (bconstraint *)((*bconstraints)[i]);
      if (c->active) {
        constraints.push_back((*bconstraints)[i]);
        bilateralOnly = 1;
      }
    }
  }

  if (uconstraints) {
    for (i = 0; i < isize(*uconstraints); i++) {
      uconstraint *c = (uconstraint *)((*uconstraints)[i]);
      if (c->active) {
        constraints.push_back((*uconstraints)[i]);
        bilateralOnly = 0;
      }
    }
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\n\n\n-----------computeForces: %d constraints---------\n",
              isize(constraints));
  }

  if (isize(constraints) == 0) return 1;

  // compose matrices that we'll need later, and resize all vectors,
  // matrices, and sets appropriately
  if (useFeatherstoneConstraints) {
    if (!composeMatricesFeatherstone()) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeConstraintForces()");
        logPrintf("composeMatricesFeatherstone() failed.\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }
  } else {
    if (!composeMatrices(TmV)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("constraintSolver::computeConstraintForces()");
        logPrintf("composeMatrices() failed.\n");
        logPrintf("debugCount: %d\n", constraintDebugCount);
      }
      return 0;
    }
  }

  if (!bilateralOnly && constraintApplyImpulses) {
    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    if (computeImpulse()) {
      int retval = applyImpulse();
      if (retval == 2) {
        // impulse caused some constraints to deactivate (probably stiction
        // constraints); recompute matrices and everything
        appliedImpulse = 1;
        TmV = *mech->Ts - *mech->Vs;
        goto reset;
      } else if (retval == 1)
        appliedImpulse = 1;
    }
  }

  dropCorrection.assign(n, 0);
  unreachable.assign(n, 0);

  // look out, I actually use a GOTO below!
restart:
  if (!bilateralOnly) resetSets();

  ////////////////////////////////////////
  // compute corrective acceleration
  ////////////////////////////////////////
  cc.resize(n);
  cc = 0;
  if (constraintUseCorrections) {
    for (i = 0; i < isize(constraints); i++) {
      constraint *c = getConstraint(i);
      for (j = 0; j < c->dim(); j++) {
        if (c->correctDrift(j) && !dropCorrection[c->findex + j]) {
          doCorrections = 1;
          cc(c->findex + j) = c->computeCorrection(j, !ignored[c->findex + j]);
          if (verboseLevel >= SO_ULTRASPEW) {
            logPrintf("constraint %s, dim %d [%d]: kp = %f kv = %f\n",
                      c->className(), j, c->findex + j, c->kp, c->kv);
            PRINT_VECTOR(c->C);
            PRINT_VECTOR(c->Cdot);
            PRINT_VECTOR(cc);
            logPrintf("  set cc(%d) = %f\n", c->findex + j, cc(c->findex + j));
          }
        }
      }
    }
  }

  if (doCorrections) {
    b -= cc;
    a = b;
  }

  ////////////////////////////////////////
  // compute initial forces for bilateral
  // constraints
  ////////////////////////////////////////
  if (isize(*bconstraints) > 0) computeBilateralForces();

  if (!bilateralOnly && constraintComputeForces) {
    ////////////////////////////////////////
    // compute constraint forces
    ////////////////////////////////////////
    int satisfied;
    int doFriction = 0;
    int normalSatisfied;
    int gaveUp;
    int hasFriction = 0;
    int firstTime = 1;
    int bailCount = 0;

    ignored.assign(n, 0);
    updateS();

    do {
      satisfied = 1;
      normalSatisfied = 1;
      U.clear();
      gaveUp = 0;

      for (i = 0; i < isize(constraints); i++) {
        int addConstraint = 0;
        constraint *c = constraints[i];

        for (j = 0; j < c->dim(); j++) {
          if (c->isFrictional(j + c->findex)) {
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
          if (addConstraint || !isSatisfied(c, j)) {
            if (verboseLevel >= SO_DEBUG) {
              logPrintf("constraint %d, (%s) dim %d (d = %d) not satisfied\n",
                        i, c->className(), j, j + c->findex);
              logPrintf("a(%d) = %g\n", j + c->findex, a(j + c->findex));
            }
            if (c->isFrictional(j + c->findex)) {
              // add both of c's frictional coords
              U.push_back(c->findex + 1);
              U.push_back(c->findex + 2);
              break;
            } else
              U.push_back(j + c->findex);
          }
        }
      }

      firstTime = 0;
      if (isize(U) > 0) {
        int retval = driveToZero(U, gaveUp);
        if (!retval) {
          satisfied = 0;
          failedCount++;
        } else if (retval == -1) {
          appliedImpulse = 1;
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("restarting after impulse.\n");
          }
          goto restart;
        } else if (retval == -3) {
          b += cc;
          a = b;
          goto restart;
        } else if (retval == -2) {
          appliedImpulse = 1;
          if (verboseLevel >= SO_INFO) {
            logPrintf("resetting after impulse.\n");
          }
          TmV = *mech->Ts - *mech->Vs;
          goto reset;
        }
      }
      if (gaveUp) bailCount++;
      if (gaveUp || isize(U) > 0)
        satisfied = 0;
      else
        normalSatisfied = 1;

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
    } while (!satisfied && bailCount < n * 2 && failedCount < n);
  }

  // verifyForces();

  ////////////////////////////////////////
  // modify torque vector
  ////////////////////////////////////////
  if (!useFeatherstoneConstraints) {
    dT = JcT * f;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("before:\n");
    PRINT_VECTOR((*mech->systemAcc));
    if (!useFeatherstoneConstraints) PRINT_VECTOR(dT);
    PRINT_VECTOR(f);
  }

#if 0
  if (doCorrections) {
    // add in corrections 
    if (doSVD(A, df, cc) != -1) {
      if (useFeatherstoneConstraints) {
	f += df;
      } else {
	dT += JcT*df;
      }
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
#endif
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(*mech->Minvs * dT);

  if (useFeatherstoneConstraints) {
    mech->updateFeatherstone(f);
  } else {
    *mech->systemAcc += *mech->Minvs * dT;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("after adding dT\n");
      PRINT_VECTOR(*mech->systemAcc);
      a = Jc * (*mech->systemAcc) + bc;
      logPrintf("a: ");
      PRINT_VECTOR(a);
    }
  }

  if (failedCount >= n) return 0;
  return 1;
}
