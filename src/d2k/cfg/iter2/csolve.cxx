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

#include <svd.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>

DEFINE_CLASS_ID(constraintSolver);

int constraintVerboseLevel = SO_WARNINGS;
int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;

int constraintBreakpoint = -1;
int constraintDebugCount = 0;

int constraintSolver::composeMatrices(const vector &TmV) {
  int i, j;

  int newN = 0;
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->findex != newN) {
      if (IS_OF_TYPE(c, bconstraint, 1)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::composeMatrices");
	  logPrintf("  indices for constraint %d (%s) are mismatched.\n",
		    i, c->className()); 
	}
	return 0;
      } else {
	c->setIndex(newN);
      }
    }
    newN += c->dim();
  }
  constraintFromIndex = new constraint *[newN];

  for (i = j = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      constraintFromIndex[c->findex+j] = c;
    }
  }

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

    ignored = new int[n];
  }

  f = 0;

  if (verboseLevel >= SO_DEBUG) PRINT_MATRIX(*cfg->M);
  if (verboseLevel >= SO_DEBUG) PRINT_MATRIX(*cfg->Minv);
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(TmV);
  if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(*cfg->V);

  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->jdirty) c->computeJacobian();

    for (j = 0; j < c->dim(); j++) {
      Jc.setRow(j+c->findex, c->getCoefficients(j)+1); 
      bc(j+c->findex) = *(c->getCoefficients(j));
      if (c->isBilateral()) {
	C.addInt(c->findex+j);
      }
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("constraint %d (%s)  findex = %d dim = %d\n",
		i, c->className(), c->findex, c->dim());
    }
    if (verboseLevel >= SO_DEBUG) {
      PRINT_MATRIX(c->Jc);
      vector ba = c->Jc*(*cfg->accCmd);
      PRINT_VECTOR(ba);
    }
  }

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

  if (verboseLevel >= SO_DEBUG) {
    PRINT_MATRIX(JcT);
    PRINT_MATRIX(Jc);
    PRINT_MATRIX(A);
    PRINT_VECTOR(b);
    PRINT_VECTOR(bc);
  }

  return 1;
}

int constraintSolver::computeBilateralForces(void) {
  // need to recompute bc, since it depends on constraint::eval()
  bzero(ignored, n*sizeof(int));
  for (int i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    if (c->isBilateral()) continue;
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

  f = 0;
  if (!doLUD(A, f, -b, ignored) && verboseLevel >= SO_ERRORS) {
    logError("constraintSolver::applyImpulse");
    logPrintf("  doLUD failed to compute initial force.");
    return 0;
  }
  a = A*f + b; 

  if (verboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
  }
  return 1;
}

int constraintSolver::computeImpulse(void) {
  int i, satisfied = 0;
  int iterations = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("constraintSolver::computeImpulse\n");
  }

  thetaDot.resize(cfg->numDOFs);

  matrix MinvJcT = *cfg->Minv*JcT;
  vector bi = -(Jc*(*cfg->vel));
  thetaDot = 0;

  for (i = 0; i < n; i++) {
    constraint *c = constraintFromIndex[i];
    if (c->isBilateral()) ignored[i] = 0;
  }

  while (!satisfied) {
    iterations++;
    if (verboseLevel >= SO_DEBUG) {
      PRINT_MATRIX(MinvJcT);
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
	logError("constraintSolver::computeImpulse");
	logPrintf("doLUD failed\n");
      }
      thetaDot = 0;
      return 0;
    }

    if (verboseLevel >= SO_DEBUG) PRINT_VECTOR(x);
    thetaDot = MinvJcT*x;
    satisfied = 1;

    vector b2 = Jc*(*cfg->vel + thetaDot);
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
      PRINT_VECTOR(thetaDot);
      PRINT_VECTOR(*cfg->vel+thetaDot);
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("iterations: %d\n", iterations);
  }
  return 1;
}


int constraintSolver::applyImpulse(void) {
  int i, j;

  *cfg->vel += thetaDot;

  // update base omega, xdot
  if (cfg->baseIsMobile()) {
    svBaseContext *sv = cfg->getBase()->sv;
    if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(sv->omega);
    for (i = 0; i < 3; i++) {
      sv->xDot(i) += thetaDot(i);
      sv->omega(i) += thetaDot(i+3);
    }
    if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(sv->omega);
    cfg->getBase()->root->v = sv->xDot;
    cfg->getBase()->root->omega = sv->omega;
  }
  // update joint velocities
  for (i = 0; i < cfg->chains->n; i++) {
    serialChain *c = cfg->getChain(i);
    for (int j = 0; j < c->numJoints(); j++) {
      c->sv->thetaDot[j] += thetaDot(c->offset+j);
      c->getJoint(j)->dval = c->sv->thetaDot[j];
    }
  }

  // re-evaluate s-vals to reflect changes
  vector TmV(cfg->numDOFs);
  cfg->updateAfterImpulse(&TmV);

  // need to recompute bc, since it depends on constraint::eval()
  for (i = 0; i < numConstraints(); i++) {
    constraint *c = getConstraint(i);
    for (j = 0; j < c->dim(); j++) {
      bc(j+c->findex) = *(c->getCoefficients(j));
    }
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
    PRINT_VECTOR(vimp);
  }

  return 1;
}

int constraintSolver::computeFDirection(constraint *c, int d, int driveForce) {
  int i;
  double sign = 1;

  df = 0;
  if (driveForce) { 
    if (f(d) > 0) sign = -1;
  } else {
    if (c->isFrictional(d) && a(d) > 0) sign = -1;
  }

  if (C.n > 0) {
    // copy dth column of A into v1, and set ignored to 1 for every entry
    // note: d is not in C, so its column will be ignored by doLUD
    if (sign > 0) {
      for (i = 0; i < n; i++) {
	ignored[i] = 1;
	v1(i) = -A(i, d);
      }
    } else {
      // df(d) = -1
      for (i = 0; i < n; i++) {
	ignored[i] = 1;
	v1(i) = A(i, d);
      }
    }
    
    // now, set ignored to zero for every j that's in C
    for (i = 0; i < C.n; i++) {
      ignored[C.getInt(i)] = 0;
    }
    // same for Cf
    for (i = 0; i < Cf.n; i++) {
      frictionContact *fc = 
	(frictionContact *)(constraintFromIndex[Cf.getInt(i)]);
      // we could be working on the other component of a force
      // in Cf, so check for that
      if (d != fc->findex+1) ignored[fc->findex+1] = 0;
      if (d != fc->findex+2) ignored[fc->findex+2] = 0;
    }

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("computeFDirection(%s, %d)\n", c->className(), d);
      logPrintf("ignored: ");
      for (i = 0; i < n; i++) {
	logPrintf("%d", ignored[i]);
      }
      logPrintf("\n");
    }

    if (NCf.n == 0) {
      // don't have to worry about keeping friction forces satisfied
      if (!doLUD(A, x, v1, ignored)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::computeFDirection");
	  logPrintf("  doLUD() failed, constraint %s, d = %d\n",
		    c->className(), d);
	  logPrintf("C.n: %d\n", C.n);
	  PRINT_MATRIX(A);
	}
	return 0;
      }
      if (verboseLevel > SO_DEBUG) {
	PRINT_VECTOR(v1);
	PRINT_MATRIX(A);
      }
    } else {
      // have to ensure that (dfx, dfy) = mu*dfn*(dx, dy) for each
      // constraint in NCf
      matrix Rf(n);
      Rf.makeIdentity();
      
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("computeFDirection: using friction constraints\n");
      }
      for (i = 0; i < NCf.n; i++) {
	int k = NCf.getInt(i);  // index of 1st frictional component
	frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
	int j = fc->findex;      // index of normal component
	Rf(k, j) += fc->muS*fc->dx;
	Rf(k+1, j) += fc->muS*fc->dy;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("findex = %d, k = %d mu = %.2f   (%.3f, %.3f)\n",
		    j, k, fc->muS, fc->dx, fc->dy);
	  logPrintf("  Rf(%d, %d) += %.3f\n", k, j, fc->muS*fc->dx);
	  logPrintf("  Rf(%d, %d) += %.3f\n", k+1, j, fc->muS*fc->dy);
	}
      }
      matrix Af(n);
      mmult(Af, A, Rf);

      if (!doLUD(Af, x, v1, ignored)) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("constraintSolver::computeFDirection");
	  logPrintf("  doLUD() failed, constraint %s, d = %d\n",
		    c->className(), d);
	  logPrintf("C.n: %d\n", C.n);
	  PRINT_MATRIX(A);
	}
	return 0;
      }      
    }

    for (i = 0; i < n; i++) {
      if (!ignored[i]) {
	// this entry was computed by doLUD() above
	df(i) = x(i);
      } // else leave entry alone
    }

    // compute dfx, dfy for constraints in NCf
    for (i = 0; i < NCf.n; i++) {
      int k = NCf.getInt(i);  // index of 1st frictional component
      frictionContact *fc = (frictionContact *)(constraintFromIndex[k]);
      double dfn = df(fc->findex);
      df(k) = fc->muS*fc->dx*dfn;
      df(k+1) = fc->muS*fc->dy*dfn;
    }
  }
  df(d) = sign;

  return 1;
}

double constraintSolver::maxStep(constraint *c, int d, int &j, 
				 int driveForce) {
  double s = HUGE_VAL;
  j = -1;

  if (driveForce) {
    j = d;
    s = -f(d)/df(d);
    if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[1f]: j = %d, s = %g\n",
					    j, s);
    //} else if ((da(d) > 0 && !c->isBilateral()) || c->isFrictional(d)) {
  } else {
    if (da(d)*a(d) < 0) {
      j = d;
      //s = c->computeAStep(a, da, f, df, d);
      s = -a(d)/da(d);
      if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[1]: j = %d, s = %g\n",
					      j, s);
    }
    if (c->isFrictional(d)) {
      frictionContact *fc = (frictionContact *)c;
      double s2 = fc->computeMaxStep(f, df, d);
      if (s2 < s) {
	s = s2;
	j = d;
	if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[2]: j = %d, s = %g\n",
						j, s);
	fc->atForceLimit = 1;
      }
    }
  }

  // for constraints in C, compute step size that will make f(i) zero
  for (int k = 0; k < C.n; k++) {
    int i = C.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    if (df(i) < 0 && !Cc->isBilateral()) {
      double s2 = Cc->computeFStep(a, da, f, df, i);
      if (s2 < s) {
	s = s2;
	j = i;
	if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[f]: j = %d, s = %g\n",
						j, s);
      }
    }
  }

  // for constraints in NC, compute step size that will make a(i) zero
  for (k = 0; k < NC.n; k++) {
    int i = NC.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    if (da(i) < 0 && !Cc->isBilateral()) {
      double s2 = Cc->computeAStep(a, da, f, df, i);
      if (s2 < s) {
	s = s2;
	j = i;
	if (verboseLevel >= SO_DEBUG) logPrintf("maxStep[a]: j = %d, s = %g\n",
						j, s);
      }
    }
  }

  // for constraints in Cf, compute step size that will make (fx, fy) greater
  // than muS*fn
  for (k = 0; k < Cf.n; k++) {
    int i = Cf.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    if (Cc == c) {
      // we're working on the 2nd component of c; ignore it here
      continue;
    }
    double s2 = Cc->computeFStep(a, da, f, df, i);
    if (s2 < s) {
      s = s2;
      j = i;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("maxStep[ff]: j = %d, s = %g\n", j, s);
      }
    }
  }

  // for constraints in NCf, compute step size that will make a(i) zero
  for (k = 0; k < NCf.n; k++) {
    int i = NCf.getInt(k);
    constraint *Cc = constraintFromIndex[i];
    double s2 = Cc->computeAStep(a, da, f, df, i);
    if (s2 < s) {
      s = s2;
      j = i;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("maxStep[af]: j = %d, s = %g\n", j, s);
      }
    }
  }

  if (j != d && c->isFrictional(d)) {
    // the constraint being driven is frictional but wasn't responsible
    // for the stepsize limit, so we need to clear c's atForceLimit
    // flag
    ((frictionContact *)c)->atForceLimit = 0;
  }

  return s;
}

int constraintSolver::driveToZero(constraint *c, int d, int &gaveUp) {
  int i, j, k, lastJ = -1;
  int timeout = n*10;
  double s = 1, lastStep;
  vector a2(n);
  ptrList *lastSet = NULL;
  int removeJ;
  int pass = 0;
  int xfirst = 1;
  gaveUp = 0;
  int driveForce = 0;
  int firstTime = 1;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("driveToZero(%s, %d)\n", c->className(), d);
  }

  // do some initialization if we're driving the force to zero first
  if (c->isFrictional(d) && (fabs(f(c->findex+1)) > CONSTRAINT_TOL || 
			     fabs(f(c->findex+2)) > CONSTRAINT_TOL)) {
    driveForce = 1;
    logPrintf("driving forces %d & %d to zero\n", c->findex+1, c->findex+2);
    firstTime = 0; // don't do acc initialization
    if (fabs(f(c->findex+2)) > fabs(f(c->findex+1))) {
      xfirst = 0;
      d = c->findex+2;
      logPrintf("doing %d first.\n", d);
    } 
    if (fabs(f(d)) < CONSTRAINT_TOL) {
      int nextD = xfirst ? c->findex+2 : c->findex+1;
      logPrintf("  f(%d) = %g; skipping to d = %d\n", d, f(d), nextD);
      d = nextD;
      pass = 1;
    }
  }
  
  for (int lim = 0; lim < timeout; lim++) {
    logPrintf("debug count: %d\n", ++constraintDebugCount);
    if (constraintDebugCount >= constraintBreakpoint) {
      logPrintf("at breakpoint\n");
    }

    if (driveForce && gaveUp) {
      // stop driving force to zero, since we're about to break a 
      // friction constraint or start toggling
      firstTime = 1;
      driveForce = 0;
      d = c->findex+1;
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("=== no longer driving force %d.\n", d);
      }
    }

    // if first time, do some initialization
    // (note that this may happen after driving force to zero, so it's
    // not necessarily the first time through the loop) 
    if (firstTime) {
      xfirst = 1;
      pass = 0;
      if (c->isFrictional(d)) {
	((frictionContact *)c)->atForceLimit = 0;
	if (fabs(a(c->findex+2)) > fabs(a(c->findex+1))) {
	  xfirst = 0;
	  d = c->findex+2;
	  logPrintf("doing %d first.\n", d);
	} 
	if (fabs(a(d)) < CONSTRAINT_TOL) {
	  int nextD = xfirst ? c->findex+2 : c->findex+1;
	  logPrintf("  a(%d) = %g; skipping to d = %d\n", d, a(d), nextD);
	  logPrintf(" %d -> Cf\n", d);
	  Cf.addInt(d);
	  d = nextD;
	  pass = 1;
	}
      }
      firstTime = 0;
      lastJ = -1;
      lastSet = NULL;
      removeJ = 0;
    }

    if (verboseLevel >= SO_DEBUG) {
      if (C.n > 0) {
	logPrintf("=== C: ");
	for (i = 0; i < C.n; i++) logPrintf("%d ", C.getInt(i));
      }
      if (NC.n > 0) {
	logPrintf("\n=== NC: ");
	for (i = 0; i < NC.n; i++) logPrintf("%d ", NC.getInt(i));
      }
      if (Cf.n > 0) {
	logPrintf("\n=== Cf: ");
	for (i = 0; i < Cf.n; i++) logPrintf("%d ", Cf.getInt(i));
      }
      if (NCf.n > 0) {
	logPrintf("\n=== NCf: ");
	for (i = 0; i < NCf.n; i++) logPrintf("%d ", NCf.getInt(i));
      }
      logPrintf("\n");
    }
    if (!computeFDirection(c, d, driveForce)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("constraintSolver::driveToZero");
	logPrintf("  computeFDirection(%s, %d) failed.\n",
		  c->className(), d);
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

    s = maxStep(c, d, j, driveForce);

    if (j == -1) {
      if (verboseLevel >= SO_WARNINGS) {
	logPrintf("maxStep(%s, %d, %d) - no step found\n",
		  c->className(), d, j);
      }
      // give up for now
      return 0;
    } 
    if (lastJ == j && fabs(lastStep) < 1e-9) {
      removeJ = 1;
    }
    f += s*df;
    a += s*da;
    a2 = A*f+b;

    for (k = 0; k < NCf.n; k++) {
      int idx = NCf.getInt(k);
      frictionContact *fc = 
	(frictionContact *)(constraintFromIndex[idx]);
      double fn = f(fc->findex);
      double fx = f(fc->findex+1);
      double fy = f(fc->findex+2);
      if (fabs(fx*fx + fy*fy - fc->muS*fc->muS*fn*fn) > CONSTRAINT_TOL) {
	logPrintf("Bad friction force found for constraint %d in NCf.\n", 
		  idx);
	logPrintf("fn: %g  fx: %g  fy: %g\n", fn, fx, fy);
	logPrintf("abs(ff): %g  mu*fn: %g\n", sqrt(fx*fx + fy*fy),
		  fc->muS*fn);
      }
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(f);
      PRINT_VECTOR(a);
      PRINT_VECTOR(a2);
    }

    if (j == d) { 
      if (driveForce) {
	if (verboseLevel >= SO_DEBUG) logPrintf("f[%d] = %g\n", d, f(d));
	// finished driving force; now drive acceleration

	if (pass == 0) {
	  if (xfirst) d++;
	  else d--;
	}

	if (fabs(f(d)) < CONSTRAINT_TOL) {
	  if (verboseLevel >= SO_DEBUG) logPrintf("=== f[%d] = %g; done\n", d,
						  f(d));
	  pass++;
	}
	if (pass >= 1) {
	  logPrintf("=== done driving force.\n");
	  driveForce = 0;
	  firstTime = 1;   // force some initialization
	  d = c->findex+1;
	}
	pass++;
	continue;
      }
      // j == d, so a(d) = 0; we're done
      if (c->isFrictional(d) == 0) {
	// c isn't frictional; add to C and return
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("=== %d ->C\n", j);
	  logPrintf("driveToZero: %d iterations for constraint %s, d = %d\n",
		    lim, c->className(), d);
	}
	C.addInt(j);
	return 1;
      }

      // c is frictional; if c's direction hasn't been initialized or
      // if the force limit has been reached then we need to keep
      // working on it
      frictionContact *fc = (frictionContact *)c;
      if (fc->atForceLimit) {
	// c has reached its force limit; add to NCf and return
	if (pass == 1) {
	  // c was in Cf; we have to remove it first
	  k = Cf.getIndex(fc->findex+1);
	  if (k >= 0) {
	    Cf.removePtr(k);
	    if (verboseLevel >= SO_DEBUG) logPrintf("=== %d removed from Cf\n", 
						    fc->findex+1);
	  } else if (verboseLevel >= SO_ERRORS) {
	    logPrintf("%d was not found in Cf!\n", fc->findex+1);
	  }
	}
	if (verboseLevel >= SO_DEBUG) logPrintf("=== %d ->NCf\n", 
						fc->findex+1);
	NCf.addInt(fc->findex+1);
	fc->computeDirection(f);
	return 1;
      } 
      if (pass == 0) {
	Cf.addInt(fc->findex+1);
	if (verboseLevel >= SO_DEBUG) logPrintf("=== %d ->Cf\n", fc->findex+1);
	if (xfirst) d++;    // move to next component of frictional force
	else d--;           // move to prev component 
	if (fc->satisfied(a, f, d)) {
	  logPrintf("=== %d is now satisified too.\n", d);
	  return 1;
	}
      } else {
	// c isn't at force limit and we've done the x and y components
	// of a, so acceleration must be zero; leave c in Cf
	if (verboseLevel >= SO_DEBUG) logPrintf("=== leaving %d  in Cf\n", 
						fc->findex+1);
	return 1;
      }
      pass++;
    } else if ((k = C.getIndex(j)) >= 0) {
      C.removePtr(k);
      if (lastSet == &NC && removeJ) {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== giving up on %d\n", j);
	gaveUp = 1;
	if (!driveForce) continue;
      }
      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d C->NC\n", j);
      lastSet = &C;
      NC.addInt(j);
    } else if ((k = NC.getIndex(j)) >= 0) {
      NC.removePtr(k);
      if (lastSet == &C && removeJ) {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== giving up on %d\n", j);
	gaveUp = 1;
	if (!driveForce) continue;
      }
      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NC->C\n", j);
      lastSet = &NC;
      C.addInt(j);
    } else if ((k = Cf.getIndex(j)) >= 0) {
      Cf.removePtr(k);
      if (lastSet == &NCf && removeJ) {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== giving up on %d\n", j);
	gaveUp = 1;
	if (!driveForce) continue;
      }
      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d Cf->NCf\n", j);
      lastSet = &Cf;
      NCf.addInt(j);
      frictionContact *fc = (frictionContact *)(constraintFromIndex[j]);
      fc->computeDirection(f);
    } else if ((k = NCf.getIndex(j)) >= 0) {
      NCf.removePtr(k);
      if (lastSet == &Cf && removeJ) {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== giving up on %d\n", j);
	gaveUp = 1;
	if (!driveForce) continue;
      }
      if ((f(j)*a(j) + f(j+1)*a(j+1)) > -CONSTRAINT_TOL &&
	  (a(j)*a(j) + a(j+1)*a(j+1) > CONSTRAINT_TOL)) {
	if (verboseLevel >= SO_DEBUG) logPrintf("=== f*a broken for %d\n", j);
	gaveUp = 1;
	continue;
      }
      if (verboseLevel >= SO_DEBUG) logPrintf("=== %d NCf->Cf\n", j);
      lastSet = &NCf;
      Cf.addInt(j);
    }
  }

  // failed; remove from sets
  C.removePtr((void *)d);
  Cf.removePtr((void *)d);
  NC.removePtr((void *)d);
  NCf.removePtr((void *)d);
  
  if (verboseLevel >= SO_ERRORS) {
    logError("constraintSolver::driveToZero");
    logPrintf("  reached timeout for constraint %s (findex = %d), d = %d\n",
	      c->className(), c->findex, d);
    logPrintf("last step: %g\n", s);
    logPrintf("timeout: %d\n", timeout);
    PRINT_VECTOR(f);
    PRINT_VECTOR(a);
    PRINT_VECTOR(df);
    PRINT_VECTOR(da);
    PRINT_MATRIX(A);
    logPrintf("C: ");
    int i;
    for (i = 0; i < C.n; i++) logPrintf("%d ", C.getInt(i));
    logPrintf("\nNC: ");
    for (i = 0; i < NC.n; i++) logPrintf("%d ", NC.getInt(i));
    logPrintf("\n");
    for (i = 0; i < Cf.n; i++) logPrintf("%d ", Cf.getInt(i));
    logPrintf("\nNC: ");
    for (i = 0; i < NCf.n; i++) logPrintf("%d ", NCf.getInt(i));
    logPrintf("\n");
  }

  return 0;
}

int constraintSolver::computeForces(ptrList *bconstraints, 
				    ptrList *uconstraints,
				    const vector &TmV,
				    int &appliedImpulse) {
  int i, j;
  int doCorrections = 0;
  vector dT(cfg->numDOFs);  // change to torque vector

  verboseLevel = constraintVerboseLevel;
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
    }
    return 0;
  }

  ///////////////////////////////////////////
  // determine which contacts need impulses
  ///////////////////////////////////////////
  appliedImpulse = 0;
  if (constraintApplyImpulses) {
    for (i = 0; i < constraints.n; i++) {
      constraint *c = getConstraint(i);
      for (j = 0; j < c->dim(); j++) {
	if (c->needsImpulse(j)) {
	  ignored[c->findex+j] = 0;
	  appliedImpulse = 1;
	} else ignored[c->findex+j] = 1;
      }
    }

    //////////////////////////////////////
    // compute the impulse and apply it
    //////////////////////////////////////
    if (appliedImpulse) appliedImpulse &= computeImpulse();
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
	  if (1 || ignored[c->findex+j]) {
	    // didn't apply an impulse, so add damping
	    // term	
	    cc(c->findex+j) -= kv*c->Cdot(j);
	  }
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

  if (constraintComputeForces) {
    ////////////////////////////////////////
    // compute constraint forces
    ////////////////////////////////////////
    int satisfied;
    int doFriction = 0;
    int normalSatisfied;
    int gaveUp;

    do {
      satisfied = 1;
      normalSatisfied = 1;

      for (i = 0; i < constraints.n; i++) {
	constraint *c = (constraint *)(constraints.list[i]);
	for (j = 0; j < c->dim(); j++) {
	  if (c->isFrictional(j+c->findex) && !doFriction) continue;
	  if (!c->satisfied(a, f, j)) {
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("constraint %d, dim %d (d = %d) not satisfied\n",
			i, j, j+c->findex);
	      logPrintf("a(%d) = %g\n", j+c->findex, a(j+c->findex));
	    }
	    if (driveToZero(c, j+c->findex, gaveUp)) {
	      normalSatisfied = 1;
	      if (gaveUp) satisfied = 0;
	    } else {
	      satisfied = 0;
	      if (!c->isFrictional(j+c->findex)) normalSatisfied = 0;
	    }
	    // only do 1st frictional component, as other is handled 
	    if (c->isFrictional(j+c->findex)) break; 
	  }
	}
      }
      if (normalSatisfied && !doFriction) {
	satisfied = 0;
	doFriction = 1;
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("normal conditions satisfied; adding friction\n");
	}
      }
    } while (!satisfied); 
  } else f = 0;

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

