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

DEFINE_CLASS_ID(constraint);
DEFINE_CLASS_ID(bconstraint); 
DEFINE_CLASS_ID(uconstraint);
DEFINE_CLASS_ID(limitConstraint);
DEFINE_CLASS_ID(contactConstraint);
DEFINE_CLASS_ID(rigidClosure);
DEFINE_CLASS_ID(frictionContact);


//////////////////////////////////////////////////////////////////////
//
// general constraint stuff
//
//////////////////////////////////////////////////////////////////////
int constraint::computeJacobian(void) { 
  if (jdirty) {
    for (int i = 0; i < dim(); i++) {
      Jc.setRow(i, getCoefficients(i)+1);
    }
  }
  jdirty = 0;
  return 1;
}


//////////////////////////////////////////////////////////////////////
//
// rigidClosure
//
//////////////////////////////////////////////////////////////////////
rigidClosure::rigidClosure(configuration *Cfg,
			   svTriple *VcDot1, svTriple *VcDot2,
			   svTriple *OmegaDot1, svTriple *OmegaDot2) {
  vDiff = omegaDiff = NULL;
  init(Cfg, VcDot1, VcDot2, OmegaDot1, OmegaDot2);
}

rigidClosure::rigidClosure(configuration *Cfg,
			   svTriple *VcDot1, 
			   svTriple *OmegaDot1) { 
  vDiff = omegaDiff = NULL;
  init(Cfg, VcDot1, NULL, OmegaDot1, NULL);
}

rigidClosure::~rigidClosure(void) {
  deleteConstraintEquations();

  vDiff->unref();
  omegaDiff->unref();
}

int rigidClosure::init(configuration *Cfg,
		       svTriple *VcDot1, svTriple *VcDot2,
		       svTriple *OmegaDot1, svTriple *OmegaDot2) {
  cfg = Cfg;
  vcDot1 = VcDot1;
  vcDot2 = VcDot2;
  omegaDot1 = OmegaDot1;
  omegaDot2 = OmegaDot2;
  
  findex = -1;
  resizeJacobian();

#if DO_CHECKS
  if (vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::init");
      logPrintf("svals have already been allocated.\n");
    }
    return 0;
  }
#endif

  vDiff = new svTripleResult(cfg->numDOFs+1);
  omegaDiff = new svTripleResult(cfg->numDOFs+1);

  vDiff->ref();
  omegaDiff->ref();

  vDiff->name = "vDiff";
  omegaDiff->name = "omegaDiff";
  
  return 1;
}

int rigidClosure::createConstraintEquations(void) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::createConstraintEquations");
      logPrintf("svals have not been allocated.\n");
    }
    return 0;
  }
#endif

  if (vcDot2) {
    *vDiff = *vcDot1 - *vcDot2;
  } else {
    *vDiff = *vcDot1;
  }
  
  if (omegaDot2) {
    *omegaDiff = *omegaDot1 - *omegaDot2;
  } else {
    *omegaDiff = *omegaDot1;
  }
  
  return 1;
}

int rigidClosure::deleteConstraintEquations(void) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::deleteConstraintEquations");
      logPrintf("no constraint equations to delete.\n");
    }
    return 0;
  }
#endif

  vDiff->removeAll();
  omegaDiff->removeAll();

  return 1;
}

void rigidClosure::print(int printVal) {
  logPrintf("%s: ", className());
  if (vDiff) vDiff->print(printVal);
  logPrintf("%s: ", className());
  if (omegaDiff) omegaDiff->print(printVal);
  if (cfg->accFCmd && vDiff) vDiff->printCollapsed(*cfg->accFCmd);
  if (cfg->accFCmd && omegaDiff) omegaDiff->printCollapsed(*cfg->accFCmd);
}

int rigidClosure::resize(int newSize) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::resize");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("resize: %d -> %d\n", vDiff->n, newSize);
  }

  newSize += 1;
  vDiff->resize(newSize); 
  omegaDiff->resize(newSize);
  resizeJacobian();

  return 1;
}

int rigidClosure::setDirtyFlags(void) { 
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::setDirtyFlags");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif

  vDiff->setDirtyFlag();
  omegaDiff->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int rigidClosure::updateFlags(void) {
  int retval = 1;
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::updateFlags");
      logPrintf("svals have not yet been allocated.\n");
    }
    return 0;
  }
#endif
  if (vDiff->dirty) retval &= vDiff->updateFlags();
  if (omegaDiff->dirty) retval &= omegaDiff->updateFlags();

  return retval;
}

int rigidClosure::eval(int onlyConst) {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::eval");
      logPrintf("svals have not been allocatd.\n");
    }
    return 0;
  }
#endif

  vDiff->eval(onlyConst);
  omegaDiff->eval(onlyConst);
  if (!onlyConst) computeJacobian();
  Cdot = Jc*(*cfg->vel);

  return 1;
}

const double *rigidClosure::getCoefficients(int whichDof) const {
#if DO_CHECKS
  if (!vDiff) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::eval");
      logPrintf("svals have not been allocatd.\n");
    }
    return 0;
  }
#endif

  if (whichDof >= 0 && whichDof < 3) {
    return vDiff->v[whichDof];
  } else if (whichDof >= 3 && whichDof < 6) {
    return omegaDiff->v[whichDof-3];
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("rigidClosure::getCoefficients");
      logPrintf("bad equation index %d (should be >= 0 and <= 5)\n",
		whichDof);
    }
    return NULL;
  }
}


//////////////////////////////////////////////////////////////////////
//
// limitConstraint
//
//////////////////////////////////////////////////////////////////////
limitConstraint::limitConstraint(configuration *Cfg,
				 serialChain *Ch, int jtIndex) {
  cfg = Cfg;
  c = Ch; 
  jindex = jtIndex; 
  gindex = c->offset+jindex;
  jt = c->getJoint(jindex);
  coef = new double [cfg->numDOFs+1];
  bzero(coef, (cfg->numDOFs+1)*sizeof(double));
  C.resize(1);
  Cdot.resize(1);
  resizeJacobian();
}

void limitConstraint::print(int printVal) {
  logPrintf("[chain %d joint %d]->val >= %g, <= %g\n",
	    c->index, jindex, jt->min, jt->max);
  logPrintf("	(active = %d, sense = %d)\n", active, sense);
}

int limitConstraint::eval(int onlyConst) {
  active = sense = 0;

  if (jt->val <= jt->min) {
    active = 1;
    sense = 1;
    C(0) = jt->val - jt->min;
    Cdot(0) = jt->dval;
  } else if (jt->val >= jt->max) {
    active = 1;
    sense = -1;
    C(0) = jt->max - jt->val;
    Cdot(0) = -jt->dval;
  } else {
    C(0) = Cdot(0) = 0;
  }
  if (active) { 
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("jt->val: %.8f (min = %.8f max = %.8f)\n",
		jt->val, jt->min, jt->max);
      logPrintf("----active: %d sense = %d----\n", active, sense);
    }
    coef[gindex+1] = sense;
  } else coef[gindex+1] = 0;

  return 1;
}

#if 0
int limitConstraint::computeJacobian(void) {
  if (jdirty) Jc(0, gindex) = sense;
  jdirty = 0;
  return 1;
}
#endif


//////////////////////////////////////////////////////////////////////
// contact constraint
//////////////////////////////////////////////////////////////////////
contactConstraint::contactConstraint(configuration *Cfg, serialChain *Ch, 
				     int LinkIndex, const triple &Xlink, 
				     const triple &Cworld, const triple &N) {
  cfg = Cfg;
  c = Ch;
  linkIndex = LinkIndex;
  l = c->getLink(linkIndex);
  xlink = Xlink;
  cworld = Cworld;
  n = N;

  n.normalize();
  tx = N ^ triple (1, 0, 0);
  if (abs(tx) < 1e-2) tx = N ^ triple(0, 1, 0);
  tx.normalize();
  ty = n ^ tx;
  ty.normalize();
  C.resize(1);
  Cdot.resize(1);

  accn = new svScalarResult(cfg->numDOFs + 1);
  accn->ref();
  resizeJacobian();
}

contactConstraint::~contactConstraint(void) {
  deleteConstraintEquations();
  accn->unref();
}

void contactConstraint::print(int printVal) {
  logPrintf("contactConstraint (findex = %d)\n", findex);
  logPrintf("  l = %d [%p], c = %d [%p]\n", linkIndex, l,
	    c->index, c);
  setDynamicValues();
  computeJacobian();
  PRINT_TRIPLE(cworld);
  PRINT_TRIPLE(n);
  PRINT_TRIPLE(xworld);
  PRINT_TRIPLE(xlink);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(crossProdN);
  if (accn) accn->print(printVal);
  PRINT_VECTOR(C);
  PRINT_VECTOR(Cdot);
  PRINT_MATRIX(JcFull);
  PRINT_MATRIX(Jc);
}

const double *contactConstraint::getCoefficients(int whichDof) const {
  return accn->v;
}

int contactConstraint::eval(int onlyConst) {
  accn->eval(onlyConst);
  computeJacobian();
  C(0) = (xworld-cworld)*n;
  Cdot = Jc*(*cfg->vel);
  if (C(0) <= 0) active = 1;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("contactConstraint %p: c = %g cdot = %g\n", this, C(0), Cdot(0));
    PRINT_TRIPLE(xworld);
    PRINT_TRIPLE(cworld);
    PRINT_TRIPLE(n);
  }
  return 1;
}

int contactConstraint::createConstraintEquations(void) {
  *accn = (*c->sv->vcDot[linkIndex] + (*c->sv->omegaDot[linkIndex] ^ pc)) * n
    /*+ crossProdN*/;
  return 1;
}

int contactConstraint::deleteConstraintEquations(void) {
  *accn = 0;
  return 1;
}

int contactConstraint::setDynamicValues(void) {
  xworld = l->T(xlink);
  if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(xworld);
  pc = xworld - l->x;
  crossProdN = (c->sv->omega[linkIndex] ^ (c->sv->omega[linkIndex] ^ pc))*n;
  jdirty = 1;
  return 1;
}

int contactConstraint::setDirtyFlags(void) {
  accn->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int contactConstraint::updateFlags(void) {
  int retval = 1;
  if (accn->dirty) retval = accn->updateFlags();
  return retval;
}

int contactConstraint::resize(int newSize) {
  accn->resize(newSize+1);
  return 1;
}

int contactConstraint::correctDrift(int i) const {
  return 1;
}


//////////////////////////////////////////////////////////////////////
//
// frictionContact
//
//////////////////////////////////////////////////////////////////////

frictionContact::frictionContact(void) : contactConstraint() {
  C.resize(3);
  Cdot.resize(3);
  acc = new svTripleResult(cfg->numDOFs + 1);
  accx = new svScalarResult(cfg->numDOFs + 1);
  accy = new svScalarResult(cfg->numDOFs + 1);

  acc->ref();
  accx->ref();
  accy->ref();
  dx = dy = 0;
  dirInitialized = 0;
  muS = muD = 0;
  resizeJacobian();
  atForceLimit = 0;
}

frictionContact::frictionContact(configuration *Cfg, serialChain *Ch, 
				 int LinkIndex, const triple &Xlink, 
				 const triple &Cworld, const triple &N) 
  :contactConstraint(Cfg, Ch, LinkIndex, Xlink, Cworld, N) {
  C.resize(3);
  Cdot.resize(3);
  acc = new svTripleResult(cfg->numDOFs + 1);
  accx = new svScalarResult(cfg->numDOFs + 1);
  accy = new svScalarResult(cfg->numDOFs + 1);

  acc->ref();
  accx->ref();
  accy->ref();
  dx = dy = 0;
  dirInitialized = 0;
  muS = muD = 0;
  resizeJacobian();
}

frictionContact::~frictionContact(void) {
  deleteConstraintEquations();
  acc->unref();
  accx->ref();
  accy->ref();
  // accn handled by ~contactConstraint()
}

void frictionContact::computeDirection(vector &f) {
  dx = f(findex+1);
  dy = f(findex+2);
  
  double len = sqrt(dx*dx + dy*dy);
  if (len > 1e-12) len = 1.0/len;
  dx *= len;
  dy *= len;
}

void frictionContact::print(int printVal) {
  logPrintf("frictionContact (findex = %d)\n", findex);
  logPrintf("  l = %d [%p], c = %d [%p]\n", linkIndex, l,
	    c->index, c);
  setDynamicValues();
  computeJacobian();
  PRINT_TRIPLE(cworld);
  PRINT_TRIPLE(n);
  PRINT_TRIPLE(xworld);
  PRINT_TRIPLE(xlink);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(crossProdN);
  if (accn) accn->print(printVal);
  PRINT_VECTOR(C);
  PRINT_VECTOR(Cdot);
  PRINT_MATRIX(JcFull);
  PRINT_MATRIX(Jc);
}

const double *frictionContact::getCoefficients(int whichDof) const {
  switch(whichDof) {
  case 0:
    return accn->v;
  case 1:
    return accx->v;
  case 2:
    return accy->v;
  }
  if (verboseLevel >= SO_ERRORS) {
    logError("frictionContact::getCoefficients");
    logPrintf("bad index %d (should be 0, 1, or 2)\n", whichDof);
  }
  return NULL;
}

int frictionContact::eval(int onlyConst) {
  accn->eval(onlyConst);
  accx->eval(onlyConst);
  accy->eval(onlyConst);
  computeJacobian();
  C(0) = (xworld-cworld)*n;
  C(1) = (xworld-cworld)*tx;
  C(2) = (xworld-cworld)*ty;
  Cdot = Jc*(*cfg->vel);
  if (C(0) <= 0) active = 1;
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("frictionContact %p: c = %g cdot = %g\n", this, C(0), Cdot(0));
    PRINT_TRIPLE(xworld);
    PRINT_TRIPLE(cworld);
    PRINT_TRIPLE(n);
  }
  return 1;
}

int frictionContact::createConstraintEquations(void) {
  *acc = *c->sv->vcDot[linkIndex] + (*c->sv->omegaDot[linkIndex] ^ pc) +
    crossProd;
  *accx = (*acc * tx);
  *accy = (*acc * ty);
  *accn = (*acc * n);
  return 1;
}

int frictionContact::deleteConstraintEquations(void) {
  acc->set(NULL);
  *accx = 0;
  *accy = 0;
  *accn = 0;
  return 1;
}

int frictionContact::setDynamicValues(void) {
  xworld = l->T(xlink);
  if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(xworld);
  pc = xworld - l->x;
  crossProd = c->sv->omega[linkIndex] ^ (c->sv->omega[linkIndex] ^ pc);
  jdirty = 1;
  return 1;
}

int frictionContact::setDirtyFlags(void) {
  accn->setDirtyFlag();
  accx->setDirtyFlag();
  accy->setDirtyFlag();
  jdirty = 1;
  return 1;
}

int frictionContact::updateFlags(void) {
  int retval = 1;
  if (accn->dirty) retval = accn->updateFlags();
  if (accx->dirty) retval = accx->updateFlags();
  if (accy->dirty) retval = accy->updateFlags();
  return retval;
}

int frictionContact::resize(int newSize) {
  acc->resize(newSize+1);
  accx->resize(newSize+1);
  accy->resize(newSize+1);
  accn->resize(newSize+1);
  return 1;
}

int frictionContact::satisfied(vector &a, vector &f, int j) {
  double ax, ay, fx, fy, fn;
  double muSS = muS*muS;

  if (j == 0) return a(findex) >= -CONSTRAINT_TOL; // normal condition
  else if (a(findex) < -CONSTRAINT_TOL) return 0;  // normal condition again
  // static friction conditions are automatically not satisfied
  // if normal condition isn't satisfied

  ax = a(findex+1);
  ay = a(findex+2);
  fn = f(findex);
  fx = f(findex+1);
  fy = f(findex+2);

  if (fx*ax + fy*ay > CONSTRAINT_TOL) return 0;
  double ff = sqrt(fx*fx + fy*fy);

  if (sqrt(ax*ax + ay*ay) <= CONSTRAINT_TOL) {
    if (ff < muS*fn+CONSTRAINT_TOL) {
      //tangential acceleration is zero and frictional forces are < limit
      return 1;
    }
    return 0;
  }

  // acceleration is nonzero
  if (fabs(ff-muS*fn) <= CONSTRAINT_TOL) {
    // frictional force is suitably opposed to acceleration, and
    // has magnitude equal to muS*fn
    return 1;
  }

  return 0;
}

// returns roots r1, r2 of ax^2 + bx + c = 0
// r1 = smallest nonnegative root, r2 = other root
static int solveQuadratic(double a, double b, double c,
			  double &r1, double &r2, 
			  int verboseLevel = SO_ERRORS) {

  double det = b*b - 4*a*c;
  if (det == 0) {
    r1 = r2 = -b/2*a;
  } else if (det > 0) {
    r1 = (-b + sqrt(det))/(2*a);
    r2 = (-b - sqrt(det))/(2*a);
    if (r1 < 0 || (r1 > r2 && r2 >= 0)) {
      // we want the smallest nonnegative root in r1
      double temp = r2;
      r2 = r1;
      r1 = temp;
    }
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("solveQuadratic");
      logPrintf("  complex roots found!\n");
    }
    r1 = r2 = 0;
    return 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  a: %g  b: %g  c: %g\n", a, b, c);
    logPrintf("  r1: %g  r2: %g\n", r1, r2);
  }

  return 1;
}

double frictionContact::computeMaxStep(vector &f, vector &df, int i) {
  double s = -1, s2 = -1;
  int in = findex;
  int ix = findex+1;
  int iy = findex+2;
  double muSS = muS*muS;
  int failed = 0;
  
  double a = sq(df(ix)) + sq(df(iy)) - muSS*sq(df(in));
  double b = 2*(f(ix)*df(ix) + f(iy)*df(iy) - muSS*f(in)*df(in));
  double c = sq(f(ix)) + sq(f(iy)) - muSS*sq(f(in));
  
  if (!solveQuadratic(a, b, c, s, s2, verboseLevel)) {
    failed = 1;
  }

  if (s < 0) {
    logError("frictionContact::computeAStep");
    logPrintf("  stepsize < 0 found: s = %g s2 = %g\n", s, s2);
    failed = 1;
  } 

  double fx = f(ix)+s*df(ix);
  double fy = f(iy)+s*df(iy);
  double fn = f(in)+s*df(in);
  if (sqrt(fx*fx + fy*fy) - muS*fn > 1e-5) {
    logPrintf("bad s found in computeMaxStep: %g\n", s);
    logPrintf("  ff: %g\n", sqrt(fx*fx + fy*fy));
    logPrintf("u*fn: %g\n", muS*fn);
    failed = 1;
  }

  if (failed) {
    logPrintf("  index %d  muS = %g\n", i, muS);
    logPrintf("  a: %g  b: %g  c: %g\n", a, b, c);
    logPrintf("  fx = %g dfx = %g\n", f(ix), df(ix));
    logPrintf("  fy = %g dfy = %g\n", f(iy), df(iy));
    logPrintf("  fn = %g dfn = %g\n", f(in), df(in));
  }

  return s; 
}

double frictionContact::computeAStep(vector &a, vector &da, 
				     vector &f, vector &df, int i) {
  double s = -a(i)/da(i);
  if (i == findex) return s;
  int ix = findex+1;
  int iy = findex+2;
  s = -a(ix)/da(ix);
  double s2 = -a(iy)/da(iy);

  if (fabs(a(iy) + s*da(iy)) < CONSTRAINT_TOL) return s;
  if (fabs(a(ix) + s2*da(ix)) < CONSTRAINT_TOL) return s2;

  double A = df(ix)*da(ix) + df(iy)*da(iy);
  double b = df(ix)*a(ix) + f(ix)*da(ix) + df(iy)*a(iy) + f(iy)*da(iy);
  double c = f(ix)*a(ix) + f(iy)*a(iy);

  if (!solveQuadratic(A, b, c, s, s2, verboseLevel) || s < 0) {
    if (verboseLevel >= SO_ERRORS) {
      logError("frictionContact::computeAStep");
      logPrintf("  couldn't compute stepsize: s = %g s2 = %g.\n",
		s, s2);
    }
    return HUGE_VAL;
  }

  double d = (f(ix)+s*df(ix))*(a(ix)+s*da(ix)) + 
    (f(iy)+s*df(iy))*(a(iy)+s*da(iy));

  if (fabs(d) > 1e-4) {
    logPrintf("bad step found in computeAStep\n");
    logPrintf("  a: %g  b: %g  c: %g\n", a, b, c);
    logPrintf("  fx = %g dfx = %g\n", f(ix), df(ix));
    logPrintf("  fy = %g dfy = %g\n", f(iy), df(iy));
    logPrintf("  ax = %g dax = %g\n", a(ix), da(ix));
    logPrintf("  ay = %g day = %g\n", a(iy), da(iy));
  }

  return s;
}
 
double frictionContact::computeFStep(vector &a, vector &da, 
				     vector &f, vector &df, int i) {
  double s = -f(i)/df(i);
  if (i == findex) return s;

  s = computeMaxStep(f, df, i);
  if (s < 0) s = 0;
  return s;
} 
