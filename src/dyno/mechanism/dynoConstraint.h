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

#ifndef INCconstraint_h
#define INCconstraint_h

//////////////////////////////////////////////////////////////////////
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//////////////////////////////////////////////////////////////////////


//////////////////////////////////////////////////////////////////////
//
// dynoConstraint.h - class definitions for dynamic constraint equations
//
// note: constraints must be constructed and then added to a mech's
// system of dynamic equations (via mechanism::addConstraint)
// *after* mechanism::initializeDynamics() has been called
//
//////////////////////////////////////////////////////////////////////

// magic numbers. these are mostly used in unit-independent ways,
// though just for the record I'm assuming mks units and if you're
// using something drastically different you may have to fudge these.
const double FRICTION_TOL = 1e-3;        
const double FRICTION_SLIDE_TOL = 1e-3;
const double CONSTRAINT_TOL = 1e-3;
const double BCONSTRAINT_TOL = 1e-6;
const double CDOT_TOL = 1e-4;
const double BCDOT_TOL = 1e-6;
const double M_CONSTRAINT_TOL = 1+CONSTRAINT_TOL;

class svTriple;
class svTripleResult;
class svScalarResult;
class svScalar;

//////////////////////////////////////////////////////////////////////
//
// constraint - base class for unilaterial and bilateral constraints
//
//////////////////////////////////////////////////////////////////////
class constraint : public synObject {
  friend constraintSolver;
  friend mechanism;
  friend dynamicSystem;
protected:
  constraint(void) { 
    mech = NULL; findex = fdindex = iindex = eindex = -1; cDotTol = CDOT_TOL; 
    _hasPosLimit = NULL;
    maxForce = NULL;
    minForce = NULL;
    active = 1;
    kv = 0;
    kp = 10;
    otherMechs = NULL;
    inSystem = 0;
  }
 
  //////////////////////////////////////////////////////////////////////
  // setIndex(int newIndex) - sets the position of the constraint
  //   equations in the system of dynamic equations
  //////////////////////////////////////////////////////////////////////
  virtual int setIndex(int newIndex)  { findex = newIndex; return 1; }
  inline void resizeJacobian(void);
  
  int findex;           // starting index in constraint force vector

public:
  mechanism *mech;      // mechanism owning the contraint
  ptrList *otherMechs;  // other mechanisms, if any (NULL if not)
  matrix Jc;            // Jacobian; converts joint-space to constraint-space
  double cDotTol;       // tolerance on constraint time derivative
  vector C;             // constraint value
  vector Cdot;          // constraint time derivative
  int jdirty;           // 0 = jacobian up-to-date, 1 = not
  int *_hasPosLimit;    // does dimension d have a +ve force limit?
  double *maxForce;     // maximum +ve force for dimension d
  double *minForce;     // NOTE: this should only be non-null for bconstraints
  vector prevF;         // previous constraint force
  int eindex;           // starting index in eq constraint (h) vector
  int iindex;           // starting index in ineq constraint (g) vector
  int fdindex;          // starting index in fd (donlp force vector)
  int active;           // indicates whether constraint is active
  int inSystem;         // indicates whether the constraint is in a system
  double kp;
  double kv;

  MAKE_ABSTRACT_COVER_FUNCTIONS(constraint);
  DECLARE_PARENT_CLASS(synObject);

  int index(void) const { return findex; }

  ~constraint(void) {
    if (inSystem) removeFromSystem();
    if (otherMechs) delete [] otherMechs;
    if (_hasPosLimit) delete [] _hasPosLimit; 
    if (maxForce) delete [] maxForce;
  }

  //////////////////////////////////////////////////////////////////////
  // int addToSystem(void) - adds the constraint to the appropriate
  //   dynamic system.  This function must be called in order to activate
  //   the constraint for the first time
  ////////////////////////////////////////////////////////////////////// 
  int addToSystem(void);

  //////////////////////////////////////////////////////////////////////
  // int removeFromSystem(void) - removes the constraint from the
  //   dynamicSystem.  this should be called before deleting the
  //   constraint
  //////////////////////////////////////////////////////////////////////
  int removeFromSystem(void);

  //////////////////////////////////////////////////////////////////////
  // int dim(void) - returns the dimensionality of the constraint
  //    (number of force components)
  //    (e.g. a rigid constraint has 6 dimensions (3R, 3T))
  //////////////////////////////////////////////////////////////////////
  virtual int dim(void) const = 0;
  
  //////////////////////////////////////////////////////////////////////
  // int ne(void) - returns the number of equality constraints
  //    (used w/ DONLP2-based solver)
  //////////////////////////////////////////////////////////////////////
  virtual int ne(void) const = 0;

  //////////////////////////////////////////////////////////////////////
  // int ni(void) - returns the number of inequality constraints
  //    (used w/ DONLP2-based solver)
  //////////////////////////////////////////////////////////////////////
  virtual int ni(void) const = 0;

  virtual int saveState(const vector &f) {
    prevF.resize(dim());
    prevF.set(&f.elem(findex));
    return 1;
  }

  //////////////////////////////////////////////////////////////////////
  // int correctDrift(int i) - return 1 if a corrective force
  //   should be computed and applied for dimension i
  //////////////////////////////////////////////////////////////////////
  virtual int correctDrift(int i) const = 0;

  //////////////////////////////////////////////////////////////////////
  // double correctDrift(int i) - return 1 if a corrective force
  //   should be computed and applied for dimension i
  //////////////////////////////////////////////////////////////////////
  virtual double computeCorrection(int i, int includeVel) {
    if (includeVel) return -kp*C(i) - kv*Cdot(i);
    return -kp*C(i);
  }

  //////////////////////////////////////////////////////////////////////
  // virtual int hasPosLimit(int i) const - returns 1 if the specified
  //   dimension has a positive force limit
  //////////////////////////////////////////////////////////////////////
  virtual int hasPosLimit(int i) const {
    return (_hasPosLimit != 0) && _hasPosLimit[i];
  }

  //////////////////////////////////////////////////////////////////////
  // virtual int hasNegLimit(int i) const - returns 1 if the specified
  //   dimension has a negative force limit. this is only true for
  //   bilateral constraints
  //////////////////////////////////////////////////////////////////////
  virtual int hasNegLimit(int i) const { return 0; }

  //////////////////////////////////////////////////////////////////////
  // virtual int hasForceLimit(int i) const - returns 1 if the constraint
  //   has any force limits (positive or negative).  NOTE: if a derived
  //   class has a negative force limit, or has a positive force limit
  //   but does not use _hasPosLimit, then this function should be
  //   supplied by the derived class!
  //////////////////////////////////////////////////////////////////////
  virtual int hasForceLimits(void) const { return _hasPosLimit != NULL; }

  //////////////////////////////////////////////////////////////////////
  // virtual void allocatePosLimits(void) - if the constraint will have
  //   any positive force limits, this function should be called to 	
  //   allocate the appropriate arrays.  NOTE: only call this function
  //   if the constraint will actually be using the force limits
  //////////////////////////////////////////////////////////////////////
  virtual void allocatePosLimits(void) {
    if (!_hasPosLimit) _hasPosLimit = new int[dim()];
    if (!maxForce) maxForce = new double[dim()];
    bzero(_hasPosLimit, dim()*sizeof(int));
    bzero(maxForce, dim()*sizeof(double));
  }

  //////////////////////////////////////////////////////////////////////
  // print(int printVal) - prints the sval, in symbolic form (if 
  //   printVal == 0) or numeric form (if printVal = 1)
  //////////////////////////////////////////////////////////////////////
  virtual void print(int printVal = 0) = 0;

  //////////////////////////////////////////////////////////////////////
  // createConstraintEquations(void) - adds constraint equations to
  //   the system of dynamic equations.  does not necessarily
  //   allocate the svals for the equations
  //////////////////////////////////////////////////////////////////////
  virtual int createConstraintEquations(void) = 0;

  //////////////////////////////////////////////////////////////////////
  // deleteConstraintEquations(void) - removes constraint equations
  //   from the system of dynamic equations.  does not necessarily
  //   delete the svals for the equations
  //////////////////////////////////////////////////////////////////////
  virtual int deleteConstraintEquations(void) = 0;

  //////////////////////////////////////////////////////////////////////
  // setDynamicValues - sets the values of any (non-sval) variables used
  //   in the constraint equations, e.g. the position of a link
  //////////////////////////////////////////////////////////////////////
  virtual int setDynamicValues(void) = 0;

  //////////////////////////////////////////////////////////////////////
  // const double *getCoefficients(int whichDof)
  //   returns a pointer to an array of the coefficients for the
  //   sval of the constraint equation indicated by whichDof.  
  //   this should be a pointer to the appropriate s-val's v[] array
  //////////////////////////////////////////////////////////////////////
  virtual const double *getCoefficients(int whichDof) const = 0;

  //////////////////////////////////////////////////////////////////////
  // double getConstraintConstant(int whichDof)
  //////////////////////////////////////////////////////////////////////
  virtual double getConstraintConstant(int whichDof) { return 0; }

  ///////////////////////////////////////////////////////////////
  // resize(int newSize) - resize svals for newSize variables
  //   NOTE: actual sval size becomes newSize+1; newSize
  //   is size of system of equations
  ///////////////////////////////////////////////////////////////
  virtual int resize(int newSize) = 0;

  ///////////////////////////////////////////////////////////////
  // int setDirtyFlags(void) - sets dirty flag for svals
  //   used in constraint equations
  ///////////////////////////////////////////////////////////////
  virtual int setDirtyFlags(void) = 0;

  ///////////////////////////////////////////////////////////////
  // int updateFlags(void) - updates flags for svals when
  //   dynamic equations change
  ///////////////////////////////////////////////////////////////
  virtual int updateFlags(void) = 0;

  //////////////////////////////////////////////////////////////////////
  // int isBilateral(void) - returns 1 if the constraint is bilateral
  //////////////////////////////////////////////////////////////////////
  virtual int isBilateral(void) const { return 0; }

  //////////////////////////////////////////////////////////////////////
  // int isFrictional(void) - returns 1 if constraint i is frictional
  //////////////////////////////////////////////////////////////////////
  virtual int isFrictional(int i) const { return 0; }

  //////////////////////////////////////////////////////////////////////
  // int eval(int onlyConst = 0) - evaluates s-val constraint equations
  //////////////////////////////////////////////////////////////////////
  virtual int eval(int onlyConst = 0) = 0;

  //////////////////////////////////////////////////////////////////////
  // virtual double computeStep(void) - computes step size that
  //   will satisfy force conditions
  //////////////////////////////////////////////////////////////////////
  virtual double computeFStep(vector &a, vector &da, 
			      vector &f, vector &df, int i) {
    return -f(i)/df(i);
  }

  //////////////////////////////////////////////////////////////////////
  // virtual double computeStep(void) - computes step size that
  //   will satisfy force conditions
  //////////////////////////////////////////////////////////////////////
  virtual double computeAStep(vector &a, vector &da, 
			      vector &f, vector &df, int i) {
    return -a(i)/da(i);
  }

  //////////////////////////////////////////////////////////////////////
  // virtual int satisfied(int j) - indicates whether the constraint's
  //   jth accleration conditions are satisfied.  
  //////////////////////////////////////////////////////////////////////
  virtual int satisfied(const vector &a, const vector &f, int j) = 0; 

  //////////////////////////////////////////////////////////////////////
  // needsImpulse(int i) - returns 1 if the ith dimension needs an
  //   impulse to satisfy the constraint.  assumes the constraint
  //   is active
  //////////////////////////////////////////////////////////////////////
  virtual int needsImpulse(int i) { 
    return (Cdot(i) < -cDotTol) && !hasPosLimit(i); 
  }

  //////////////////////////////////////////////////////////////////////
  // int computeJacobian(void) - computes mapping from constraint
  //     forces to joint torques.  
  //////////////////////////////////////////////////////////////////////
  int computeJacobian(void);

  //////////////////////////////////////////////////////////////////////
  // int violated(void)
  //   returns 1 if a constraint's positional 
  //   requirements are violated (e.g. significant interpenetration
  //   for a contact constraint, or an exceeded joint limit).
  //////////////////////////////////////////////////////////////////////
  virtual int violated(void) = 0;

  //////////////////////////////////////////////////////////////////////
  // double computeEqVal(vector &a, vector &f, int eidx)
  //   computes the value for the eidx'th equality constraint
  //   (0 <= eidx < ne)
  //////////////////////////////////////////////////////////////////////
  virtual double computeEqVal(vector &a, vector &f, int eidx) = 0;

  //////////////////////////////////////////////////////////////////////
  // double computeIneqVal(vector &a, vector &f, int iidx)
  //   computes the value for the iidx'th equality constraint
  //   (0 <= iidx < ni)
  //////////////////////////////////////////////////////////////////////
  virtual double computeIneqVal(vector &a, vector &f, int iidx) = 0;

  //////////////////////////////////////////////////////////////////////
  // void computeEqGrad(vector &a, vector &f, matrix &A,
  //                    int eidx, double *grad)
  //   computes the gradient of the eidx'th equality constraint
  //   (0 <= eidx < ne)
  //////////////////////////////////////////////////////////////////////
  virtual void computeEqGrad(vector &a, vector &f, matrix &A,
			     int iidx, double *grad) = 0;

  //////////////////////////////////////////////////////////////////////
  // void computeIneqGrad(vector &a, vector &f, matrix &A,
  //                      int iidx, double *grad)
  //   computes the gradient of the iidx'th inequality constraint
  //   (0 <= iidx < ni)
  //////////////////////////////////////////////////////////////////////
  virtual void computeIneqGrad(vector &a, vector &f, matrix &A,
			       int iidx, double *grad) = 0;

  //////////////////////////////////////////////////////////////////////
  // int eqAffine(int eidx)
  //   indicates whether the specified equality constraint is
  //   affine (i.e. has constant gradient)
  //////////////////////////////////////////////////////////////////////
  virtual int eqAffine(int eidx) { return 0; }

  //////////////////////////////////////////////////////////////////////
  // int ineqAffine(int iidx)
  //   indicates whether the specified inequality constraint is
  //   affine (i.e. has constant gradient)
  //////////////////////////////////////////////////////////////////////
  virtual int ineqAffine(int iidx) { return 0; }

};


//////////////////////////////////////////////////////////////////////'
// class uConstraint - unilateral constraint
//////////////////////////////////////////////////////////////////////'
class uconstraint : public constraint {
protected:
  uconstraint(void) {}

public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(uconstraint);
  DECLARE_PARENT_CLASS(constraint);

  //////////////////////////////////////////////////////////////////////
  // virtual int satisfied(int j) - indicates whether the constraint's
  //   jth accleration conditions are satisfied.  defaults to the
  //   normal force conditions w/ optional force limits
  //////////////////////////////////////////////////////////////////////
  virtual int satisfied(const vector &a, const vector &f, int j) { 
    if (a(j+findex) > CONSTRAINT_TOL) {
      // acc is >= 0, force == 0 --> satisfied
      return fabs(f(j+findex)) <= CONSTRAINT_TOL;
    } else if (a(j+findex) < -CONSTRAINT_TOL) {
      // acc is < 0, force == limit --> satisfied
      return hasPosLimit(j) && 
	fabs(1 - f(j+findex)/maxForce[j]) <= CONSTRAINT_TOL;
    } else {
      // acceleration is 0; force must be >=0
      return f(j+findex) >= -CONSTRAINT_TOL;
    }
  }
};

//////////////////////////////////////////////////////////////////////
// class bconstraint - abstract base class for constraints on dynamic
//   equations, e.g. for closed kinematic chains or contact
//////////////////////////////////////////////////////////////////////
class bconstraint : public constraint {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(bconstraint);
  DECLARE_PARENT_CLASS(constraint);

  int *_hasNegLimit;   // does the constraint have a negative force limit?

  bconstraint(void) { 
    cDotTol = BCDOT_TOL; 
    _hasNegLimit = NULL;
  }
  ~bconstraint(void) {
    if (_hasNegLimit) delete [] _hasNegLimit;
    if (minForce) delete [] minForce;
  }
  //////////////////////////////////////////////////////////////////////
  // virtual double computeStep(void) - computes step size that
  //   will satisfy force conditions
  //////////////////////////////////////////////////////////////////////
  double computeFStep(vector &a, vector &da, vector &f, vector &df, int i) { 
    return HUGE_VAL; 
  }

  //////////////////////////////////////////////////////////////////////
  // virtual int satisfied(int j) - indicates whether the constraint's
  //   jth accleration conditions are satisfied
  //////////////////////////////////////////////////////////////////////
  virtual int satisfied(const vector &a, const vector &f, int j) { 
    double aj = a(j+findex);
    double fj = f(j+findex);
    if (fabs(aj) <= BCONSTRAINT_TOL) {
      // a(j) == 0
      if (fj >= 0) {
	// no force limit, or less than max force -> satisfied
	return !hasPosLimit(j) || fj <= maxForce[j];
      }	else {
	// no force limit, or greater than min force -> satisfied
	return !hasNegLimit(j) || fj >= minForce[j];
      }
    } else if (aj > BCONSTRAINT_TOL) {
      // a(j) > 0; force better be at -ve limit
      return hasNegLimit(j) &&
	fabs(1 - fj/minForce[j]) <= CONSTRAINT_TOL;
    } else {
      // a(j) < 0; force better be at +ve limit
      return hasPosLimit(j) &&
	fabs(1 - fj/maxForce[j]) <= CONSTRAINT_TOL;
    }
  }

  //////////////////////////////////////////////////////////////////////
  // needsImpulse(int i) - returns 1 if the ith dimension needs an
  //   impulse to satisfy the constraint.  assumes the constraint
  //   is active
  //////////////////////////////////////////////////////////////////////
  virtual int needsImpulse(int i) { 
    return (Cdot(i) > cDotTol && !hasNegLimit(i)) ||
      (Cdot(i) < -cDotTol && !hasPosLimit(i));
  }

  virtual int isBilateral(void) const { return 1; }

  virtual int hasForceLimits(void) const { 
    return _hasPosLimit != NULL || _hasNegLimit != NULL; 
  }

  virtual int hasNegLimit(int i) const {
    return (_hasNegLimit != 0) && _hasNegLimit[i];
  }

  //////////////////////////////////////////////////////////////////////
  // virtual void allocateNegLimits(void) - if the constraint will have
  //   any positive force limits, this function should be called to 	
  //   allocate the appropriate arrays
  //////////////////////////////////////////////////////////////////////
  virtual void allocateNegLimits(void) {
    if (!minForce) minForce = new double[dim()];
    if (!_hasNegLimit) _hasNegLimit = new int[dim()];
    bzero(_hasNegLimit, dim()*sizeof(int));
    bzero(minForce, dim()*sizeof(double));
  }

  // the jth equality constraint is simply a(j+findex)
  virtual double computeEqVal(vector &a, vector &f, int j) { 
    return a(j+findex);
  }

  // there are no inequality constraints for bconstraints
  virtual double computeIneqVal(vector &a, vector &f, int iidx) {
    logError("bconstraint::computeIneqVal");
    logPrintf("  This method should not be called for %s!\n", className());
    return 0;
  }

  void computeEqGrad(vector &a, vector &f, matrix &A, 
		     int iidx, double *grad) {
    A.getRow(findex + iidx, grad);
  }

  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) {
    logError("bconstraint::computeIneqGrad");
    logPrintf("  This method should not be called for %s!\n", className());
  }

  int eqAffine(int eidx) { return 1; }
};


//////////////////////////////////////////////////////////////////////
// class rigidClosure - a rigid constraint between two different links
//   of a robot.  after activation, allows no further relative motion 
//   between the two links.  the constraint equations are:
// 
//   vDiff = vcDot1-vcDot2 = 0
//   omegaDiff = omegaDot1-omegaDot2 = 0
//   f1 += fc
//   f2 -= fc
//   n1 += nc
//   n2 -= nc
//
//   fc and nc are each triples representing the force-DOFs added to the
//   system of equations.
//   note that as far as enforcing the constraint is concerned, the point 
//   of application of fc does not matter; the point of application simply 
//   trades off between fc and nc
//////////////////////////////////////////////////////////////////////
class rigidClosure : public bconstraint {
  friend mechanism;
  friend dynamicSystem;

public:
  link *l1, *l2;
  triple pt1, pt2;
  triple worldPt1, worldPt2;
  triple vDotTerms1, vDotTerms2;
  svTripleResult *vDotDiff;         // sval eqn for linear acc difference
  svTripleResult *omegaDotDiff;     // sval eqn for angular acc difference
  svTripleResult *vDot1, *vDot2;        // references to bodies' acc svals
  svTripleResult *omegaDot1, *omegaDot2;  // same, for angular acc

  MAKE_COVER_FUNCTIONS(rigidClosure);
  DECLARE_PARENT_CLASS(bconstraint);
  
  rigidClosure(void) {
    vDot1 = vDot2 = omegaDot1 = omegaDot2 = NULL;
    vDotDiff = omegaDotDiff = NULL;
    mech = NULL;
  }

  rigidClosure::rigidClosure(link *L1, link *L2,
			     triple Pt1, triple Pt2);
  rigidClosure::rigidClosure(link *L1, triple Pt1);
  ~rigidClosure(void);

  // inherited methods
  int dim(void) const { return 6; }
  int ne(void) const { return 6; }
  int ni(void) const { return 0; }
  int correctDrift(int i) const { return 0; }
  
  void print(int printVal = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int resize(int newSize);
  int setDirtyFlags(void);
  int updateFlags(void);
  int eval(int onlyConst = 0);
  const double *getCoefficients(int whichDof) const;
  int violated(void);

  // non-virtual methods
private:  
  int init(void);
};

//////////////////////////////////////////////////////////////////////
// simpleJointConstraint - bilateral constraint that constrains
//   two joints to have equal or opposite acceleration
//////////////////////////////////////////////////////////////////////
class simpleJointConstraint : public bconstraint {
  friend mechanism;

public:
  svTripleResult *adiff;    // sval eqn for acc difference
  int sense;                // 1 = constraint to have same acc; -1 = opposite
  joint *j1, *j2;
  int jdim1, jdim2; 
  int gindex1, gindex2;
  vector coef;
  double a0;
  double tol;

  MAKE_COVER_FUNCTIONS(simpleJointConstraint);
  DECLARE_PARENT_CLASS(bconstraint);
  
  simpleJointConstraint(void) { 
    mech = 0; j1 = j2 = 0; tol = 1e-6;
    kp = 36;
    kv = 12;
  }
  simpleJointConstraint(joint *J1, joint *J2,
			int Jdim1, int Jdim2,
			int sense);

  // inherited methods
  int dim(void) const { return 1; }
  int ne(void) const { return 1; }
  int ni(void) const { return 0; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const { return coef.elem(); }
  int eval(int onlyConst = 0);

  // no svals for this constraint, so these methods are trivial
  int createConstraintEquations(void) { return 1; }
  int deleteConstraintEquations(void) { return 1; }
  int setDynamicValues(void) { return 1; }
  int setDirtyFlags(void) { jdirty = 1; return 1; }
  int updateFlags(void) { return 1; }
  int resize(int newSize) { coef.resize(newSize); return 1; }
  int correctDrift(int i) const { return 1; }
  int violated(void);
};


//////////////////////////////////////////////////////////////////////
// jointStictionConstraint - bilateral, limited constraint that 
//   models stiction
//////////////////////////////////////////////////////////////////////
class jointStictionConstraint : public bconstraint {
  friend mechanism;

public:
  svTripleResult *adiff;    // sval eqn for acc difference
  joint *jt;
  double fmax;
  int gindex;
  int jdim;
  vector coef;
  double vtol;
  double currentF;

  MAKE_COVER_FUNCTIONS(jointStictionConstraint);
  DECLARE_PARENT_CLASS(bconstraint);
  
  jointStictionConstraint(int Jdim = 0) { 
    mech = 0; jt = NULL; vtol = 1e-3; jdim = Jdim;
  }
  jointStictionConstraint(joint *jt, int fmax, int Jdim = 0);

  // inherited methods
  int dim(void) const { return 1; }
  int ne(void) const { return 1; }
  int ni(void) const { return 1; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const { return coef.elem(); }
  int eval(int onlyConst = 0);
  int satisfied(const vector &a, const vector &f, int j) {
    if (fabs(jt->vel(jdim)) > vtol) return 1;
    return bconstraint::satisfied(a, f, j);
  }

  // no svals for this constraint, so these methods are trivial
  int createConstraintEquations(void) { return 1; }
  int deleteConstraintEquations(void) { return 1; }
  int setDynamicValues(void) { return 1; }
  int setDirtyFlags(void) { jdirty = 1; return 1; }
  int updateFlags(void) { return 1; }
  int resize(int newSize) { coef.resize(newSize); return 1; }
  int correctDrift(int i) const { return 0; }
  int violated(void) { 
    return 0;
  }

  double computeEqVal(vector &a, vector &f, int eidx) {
    return (f(findex+eidx)-fmax)*(f(findex+eidx)+fmax)*a(findex+eidx);
  }
  double computeIneqVal(vector &a, vector &f, int iidx) {
    return a(findex+iidx)*f(findex+iidx);
  }
  void computeEqGrad(vector &a, vector &f, matrix &A, 
		     int iidx, double *grad) {
    logError("jointStictionConstraint::computeEqGrad");
    logPrintf("  not yet implemented! disable joint stiction\n");
    logPrintf("  when using donlp2\n");
  }
  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) {
    logError("jointStictionConstraint::computeEqGrad");
    logPrintf("  not yet implemented! disable joint stiction\n");
    logPrintf("  when using donlp2\n");
  }

  int ineqAffine(int iidx) { return 1; }
};


//////////////////////////////////////////////////////////////////////
// limitConstraint - unilateral constraint for joint limits
//////////////////////////////////////////////////////////////////////

class limitConstraint : public uconstraint {
protected:
  vector coef;
  
public:
  joint *jt;  // pointer to the actual joint
  int sense;  // 1 = f acts in direction of joint angle, -1 = against
  double tol;
  int jdim;
  int gindex; 

  MAKE_COVER_FUNCTIONS(limitConstraint);
  DECLARE_PARENT_CLASS(uconstraint);
  
  limitConstraint(void) { 
    jt = NULL;
    kp = 36;
    kv = 12;
  }
  limitConstraint(joint *jt, int Jdim = 0);

  // inherited methods
  int dim(void) const { return 1; }
  int ne(void) const { return 1; }
  int ni(void) const { return 1; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const { return coef.elem(); }
  int eval(int onlyConst = 0);

  // this constraint doesn't allocate any svals, so these methods
  // are all trivial.
  int createConstraintEquations(void) { return 1; }
  int deleteConstraintEquations(void) { return 1; }
  int setDynamicValues(void) { return 1; }
  int setDirtyFlags(void) { jdirty = 1; return 1; }
  int updateFlags(void) { return 1; }
  int resize(int newSize) { return 1; }
  int correctDrift(int i) const { return active; }
  int violated(void);

  double computeEqVal(vector &a, vector &f, int eidx) {
    return f(findex+eidx)*a(findex+eidx);
  }
  double computeIneqVal(vector &a, vector &f, int iidx) {
    return a(findex+iidx);
  }
  void computeEqGrad(vector &a, vector &f, matrix &A, 
		     int iidx, double *grad);
  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) {
    A.getRow(findex+iidx, grad);
  }

  int ineqAffine(int iidx) { return 1; }
};


//////////////////////////////////////////////////////////////////////
// tetherConstraint - unilateral constraint for stiff tethers
//////////////////////////////////////////////////////////////////////

class tetherConstraint : public uconstraint {
protected:
  vector coef;
  
public:
  link *l;
  triple bodyPt, worldPtDot;
  triple anchorPt, anchorPtDot;
  triple worldPt;
  triple centripetalAcc;
  double *len;                // len < 0 --> tether is deactivated
  double lenDot;
  svScalar *lenDotDot;
  double tol;
  triple v;               
  triple vDot;
  triple twoV;
  double vlDotTerms;
  triple pc;
  double d;
  double lSq;
  double twoL;
  double lSqInv;
  double myLen;
  svScalarResult *acc;
  svTripleResult *vDotDot;
  int useImpulses;

  MAKE_COVER_FUNCTIONS(tetherConstraint);
  DECLARE_PARENT_CLASS(uconstraint);
  
  tetherConstraint(void) { 
    mech = NULL; l = NULL;
    useImpulses = 0;
    kp = kv = 4;
  }
  tetherConstraint(link *l, const triple &bodyPt, const triple &anchorPt,
		   double *len = NULL, svScalar *lenDotDot = NULL);
  ~tetherConstraint(void);

  // inherited methods
  int dim(void) const { return 1; }
  int ne(void) const { return 1; }
  int ni(void) const { return 1; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const;
  int eval(int onlyConst = 0);

  // this constraint doesn't allocate any svals, so these methods
  // are all trivial.
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int updateFlags(void);
  int resize(int newSize);
  int correctDrift(int i) const { return active; }
  int violated(void);
  int needsImpulse(int i) { return useImpulses; }

  double computeEqVal(vector &a, vector &f, int eidx) {
    return f(findex+eidx)*a(findex+eidx);
  }
  double computeIneqVal(vector &a, vector &f, int iidx) {
    return a(findex+iidx);
  }
  void computeEqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) { }

  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) { }
  int ineqAffine(int iidx) { return 1; }
};


//////////////////////////////////////////////////////////////////////
// contactConstraint - unilateral constraint for contact
//////////////////////////////////////////////////////////////////////
class contactConstraint : public uconstraint {
public:
  link *l;                  // pointer to the link
  triple xlink, xworld;     // link and world coords of contact point
  triple cworld;            // contact point of external object
  triple n, tx, ty;         // coord basis at contact point
  triple pc;                // vector from com to contact point
  triple centripetalAcc;    // not used--for now
  svScalarResult *accn;     // s-val eqn for normal acceleration at contact
  double tol;

  MAKE_COVER_FUNCTIONS(contactConstraint);
  DECLARE_PARENT_CLASS(uconstraint);
  
  contactConstraint(void) { 
    mech = NULL; l = NULL; tol = 1e-3; 
    kp = 8; kv = 5;
  }
  contactConstraint(link *L,
		    const triple &xlink, const triple &cworld,
		    const triple &n,
		    double tol);
  ~contactConstraint(void);

  // inherited methods
  int dim(void) const { return 1; }
  int ne(void) const { return 1; }
  int ni(void) const { return 1; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const;
  int eval(int onlyConst = 0);

  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int updateFlags(void);
  int resize(int newSize);
  int correctDrift(int i) const;
  int violated(void);

  double computeEqVal(vector &a, vector &f, int eidx) {
    return a(findex+eidx)*f(findex+eidx);
  }
  double computeIneqVal(vector &a, vector &f, int iidx) {
    return a(findex+iidx);
  }
  void computeEqGrad(vector &a, vector &f, matrix &A, 
		     int eidx, double *grad);
  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad) {
    A.getRow(findex+iidx, grad);
  }

  int ineqAffine(int idx) { return idx == 0; }
};


//////////////////////////////////////////////////////////////////////
// frictionContact - unilateral constraint for contact with friction
//////////////////////////////////////////////////////////////////////
class frictionContact : public contactConstraint {
public:
  double muS, muD;             // static, dynamic coef. of friction
  double dx, dy;               // direction vector for frictional force
  int dirInitialized;          // 1 if dx, dy have been computed
  int atForceLimit;            // 1 if frictional force is at limit
  int sliding;                 // 1 if tangential velocity > thresh
  svScalarResult *accx;        // acceleration in tx direction
  svScalarResult *accy;        // acceleration in ty direction
  svTripleResult *acc;         // 3D acceleration

  MAKE_COVER_FUNCTIONS(frictionContact);
  DECLARE_PARENT_CLASS(contactConstraint);
  
  frictionContact(void);
  frictionContact(link *l,
		  const triple &xlink, const triple &cworld,
		  const triple &n, double tol);
  ~frictionContact(void);


  virtual int normalForceidx(int i) const { return findex; }

  // inherited methods
  int dim(void) const { return 3; }
  int ne(void) const { return sliding ? 1 : 3; }
  int ni(void) const { return sliding ? 1 : 3; }

  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const;
  int eval(int onlyConst = 0);
  virtual int isFrictional(int i) const { return (i != findex); }

  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int updateFlags(void);
  int resize(int newSize);
  int correctDrift(int i) const;
  int satisfied(const vector &a, const vector &f, int j);
  int needsImpulse(int i) { return (i == 0 && Cdot(i) < -cDotTol &&
				    !hasPosLimit(i)); }
  double computeAStep(vector &a, vector &da, vector &f, vector &df, int i); 
  double computeFStep(vector &a, vector &da, vector &f, vector &df, int i); 

  double computeEqVal(vector &a, vector &f, int eidx);
  double computeIneqVal(vector &a, vector &f, int iidx);
  void computeEqGrad(vector &a, vector &f, matrix &A, 
		     int iidx, double *grad);
  void computeIneqGrad(vector &a, vector &f, matrix &A, 
		       int iidx, double *grad);

  // new methods for this class
  void computeDirection(vector &f);
  double computeMaxStep(vector &f, vector &df, int i); 
};

//////////////////////////////////////////////////////////////////////
// rollingContact - unilateral constraint for rolling contact with friction
//   This contact just subtracts off the contact point's acceleration
//   due to the wheel's rotation
//////////////////////////////////////////////////////////////////////
class rollingContact : public frictionContact {
public:
  triple rotCenter;   
  triple rotOmega;

  MAKE_COVER_FUNCTIONS(rollingContact);
  DECLARE_PARENT_CLASS(frictionContact);
  
  rollingContact(void) : frictionContact() {};
  rollingContact(link *l, 
	       const triple &xlink, const triple &cworld,
	       const triple &n, 
	       const triple &rotCenter, const triple &rotOmega,
	       double tol);

  int setDynamicValues(void);
};

//////////////////////////////////////////////////////////////////////
// constraintSolver
//////////////////////////////////////////////////////////////////////
/*----------------------------------------------------------------------*/
/**
 * The constraintSolver class implements a modified version of
 * Baraff's algorithm [1], [2] for bilateral and unilateral constraints,
 * with and without static and dynamic friction.  Note that the names
 * and algorithms for most of the major functions correspond to those
 * found in [1], except for the modifcations as noted below and throughout
 * the code.  Also note that there's still a lot of leftover debugging
 * code--I guess I'm not complete convinced that it's bug-free yet.
 *
 * <u>Building constraint equations, matrices, and vectors</u>

 * While it is possible to build up your own constraint matrix A 
 * and vector b that relate contact forces to accelerations,
 * <pre>
    a = A*f + b,
 </pre>
 * this code builds up A and b from the jacobian Jc of each constraint
 * and the robot's dynamic equations <pre>
    T = M*acc + V
 </pre>
 * which are computing using s-vals (see svals.{cxx,h} and 
 * dynamics.cxx for the gory details).  If you don't need this stuff,
 * then you can probably ignore/rewrite composeMatrices and applyImpulse()
 *
 * Conveniently, acceleration constraints can be expressed with s-vals
 * and easily translated into the appropriate jacobian Jc.  If we want
 * a certain acceleration to be zero, we simply construct an s-val
 * equation that computes the acceleration.  If this accleration is
 * called a and has dimension d, then it has the form: <pre>
    a = Jc*acc
 </pre>
 * where a is a vector of dimension d, acc is a vector of joint-space
 * accelerations (dimension n, where n is the # of DOFs of the robot),
 * and Jc is the Jacobian for the constraint (d x n).  One might compute
 * Jc 'manually', but each row of Jc is simply the s-val coefficients for
 * an element of a.
 *
 * The constraint matrix A and vector b can thus be computed as follows:
 * <pre>  T = M*acc + V - JcT*f</pre><p>
 * (where JcT is the transpose of the jacobian composed of 
 * <em>all</em> constraint
 * jacobians stacked on top of each other and f is the constraint forces
 * to be applied)
 * <pre>
      Minv*(T-V) = acc - Minv*JcT*f    (multiplying by Minv and rearranging)
  ->  acc = Minv*JcT*f + Minv*(T-V)    (solving for acc)
      
      a = Jc*acc                       (from above) 
  ->  a = Jc*Minv*JcT*f + Jc*Minv*(T-V)   (substituting acc)
          -----------     -------------
      a =      A     *f +       b
 
  </pre>
 * Thus, once we solve for an f (using our fancy, incredibly complicated
 * yet theoretically unproven algorithm) we just do 
 * <pre>
     acc += Minv*JcT*f
   </pre>
 * since acc was originally computed with f = 0.
 *
 * <u>Computing impulses</u>
 *
 * Before we can compute contact forces, we must ensure that the 
 * relative approach velocity at each contact is zero.  This requires
 * computing an appropriate impluse, applying to the system, and updating
 * the vectors V (which depends on velocity), TmV, and b (which both
 * depend on V).  I fully admit that I pulled this method out of my...out
 * of thin air, and it may not do things "important" things like conserving 
 * momentum, but it seems to work--that is, the relative approach velocity 
 * is non-negative at each contact point.  Note that the coefficient of
 * restitution is assumed to be zero, though I think it should be trivial
 * to change (see computeImpulse() below).
 *
 * The Jacobian Jc mentioned above also maps joint-space velocity into
 * constraint-space velocity:
 * <pre>
    v = Jc*vel
  </pre>
 * 
 * We want v to be nonnegative.  For now, assume that every entry of v
 * is negative; thus, we want v to be zero.  We must solve for a 
 * contact-space impulse q such that v = 0 after applying the impulse, 
 * i.e. an impulse q such that
 * <pre>
    v = Jc*vel + Jc*Minv*JcT*q = 0
 </pre>
 * thus<pre>
    A*q = -Jc*vel
    </pre>
 * This contact-space impulse is then mapped to joint-space chance of
 * velocity by <pre>
    dvel = Minv*JcT*q
 </pre>
 * or (since M is symmetric and we have Jc*Minv handy) <pre>
    dvel = transpose(q)*Jc*Minv
 </pre>
 * and we update velocity simply as <pre>
    vel += dvel
 </pre>
 * 
 * We assumed above that all entries of v were negative and that 
 * we wanted to zero all of them (including, say, the tangential
 * components of a frictional contact's velocity).  When this isn't
 * true, we simply remove the rows and columns of the system <pre>
    A*q = -Jc*vel
 </pre>
 * when solving it.  If our solution impulse ends up making some other
 * approach velocities negative, we add them to the system (i.e. stop
 * ignoring them) and solve again.  This is almost definitely not the 
 * most efficient method, but it seems to work.  
 *
 * <u>Computing contact forces</u>
 * 
 * This algorithm is way too complicated for me to describe here, so
 * just browse the code and read comments within.  The general idea
 * for computing contact forces in the presence of static and dynamic
 * friction is outlined in [2], though I discovered that some important 
 * details are left out.  My implementation of [2] failed to provide
 * "correct" (i.e. physically observed) behavior for some simple cases
 * with static friction, such as a block resting on a plane near the edge 
 * of stability.  Basically, the direction of the frictional force
 * at each contact is constrained only by a*f <= 0, so you can end up 
 * with situations where the block *should* be at rest, but some 
 * friction forces are opposing each other (not just the pull of gravity)
 * and thus don't have sufficient components opposing gravity to keep
 * the block from accelerating.  My solution to this was to solving for 
 * multiple constraint forces simultaneously, rather than iteratively.
 * It seems to work fine, but in case there's some horrible fundamental
 * problem with it, the original iterative algorithm is also included
 * (computeForcesIter()).  The "missing piece" from [1] is how to get
 * physically realistic motion (that is, no motion at all in the above
 * example) given the supplied algorithm.
 *
 * Another missing piece is computing impulses to resolve inconsisent
 * mechanisms when an "unbounded ray" is encountered by the algorithm.
 * These mechanisms can occur when there is dynamic friction in the
 * system; see [1] for details.  In [1], when Lemke's algorithm finds an 
 * unbounded ray 'z' it is claimed that this ray represents an impulse 
 * such that
 *  (1) adding a positive multiple of z will convert at least one
 *      contact from sliding to non-sliding (e.g. tangential velocity
 *      will be zero after the impulse); and 
 *  (2) the relative approach velocity after applying z will be 
 *      non-positive at at least one contact point.
 *
 * While this is true for 2-D systems, it is certainly not always true
 * in 3-D systems.  Consider the case in which we have a single sliding
 * contact with tangential velocity of (-1, -1) and coefficient of 
 * friction mu = 0.7.  The frictional force must be directly opposed to
 * the velocity and must have magnitude equal to mu*fn (where fn is
 * the normal force).  If we are increasing fn by 1, we must thus
 * increase (fx, fy) by (0.5, 0.5).  If we find an unbounded ray z,
 * it will be 
 <pre>
    z = (1 0.5 0.5)
 </pre>
 * The problem is that when we map the impulse z into a change in velocity
 <pre>
    dv = A*z,
 </pre>
 * the tangential componets of dv will not necessarily be directly opposed 
 * to the tangential velocity because A is not diagonal.  In this case,
 * there is *no* multiple of z that will cause dv to cancel out the
 * tangential velocity and thus convert the contact from sliding to
 * non-sliding.  This fact is not mentioned at all in either [1] or [2].
 * Fortunately, it's not a show stopper--we can construct an impulse z
 * that satisfies conditions (1) and (2) above; see 
 * computeConsistencyImpulse() below.
 *
 * <u>Refernces:</u><p>
 * [1] D. Baraff, Fast Contact Force Computation for Nonpenetrating 
 *     Rigid Bodies. SIGGRAPH 94, pp. 23-34<p>
 * [2] D. Baraff, Issues in Computing Contact Forces for 
 *     Non-Penetrating Rigid Bodies.  Algorithmica (1993) 10: 292-352
 *
 *
 */
class constraintSolver : public synObject {
public:
  MAKE_COVER_FUNCTIONS(constraintSolver);
  DECLARE_PARENT_CLASS(synObject);

  mechanism *mech;
  // these are the index sets
  ptrList C,             // clamped contacts (acc = 0)
    Cf,                  // clamped friction contacts 
    NC,                  // unclamped contacts (acc > 0)
    NCf,                 // unclamped friction contacts (acc != 0, ff = max)
    S,                   // sliding contacts
    Lp,                  // contacts at positive force limit
    Ln;                  // contacts at negative force limit

  ptrList constraints;   // list of pointers to all constraints
  vector f,              // constraint force
    df,                  // change in constraint force
    a,                   // constraint acceleration
    da,                  // change in acceleration
    b,                   // constant vector in a = A*f + b
    bc,                  // temp variable
    v1,                  // likewise
    x,                   // ditto
    dvel,                // velocity change due to impulse
    tol;                 // contains the tolerance for each dimension

  matrix A,              // contact matrix; converts forces to accelerations
    JcT,                 // transpose of jacobian
    Jc,                  // Jacobian
    JcMinv,              // Jacobian times inverse of mech's mass matrix
    NS,                  // Nullspace of A
    PNS,                 // Projection onto nullspace
    Rf,                  // used by computeAf()
    Af;                  // used by computeAf()
  int n;                 // total number of constraint dimensions
  int *ignored;          // rows/columns to ignore
  int *driveForce;       // driveForce[i] = 1 -> driving f(i) to zero
  int *sign;             // direction of force; used in computeFDirection
  int nullspaceCurrent;  // 1 iff NS and PNS are up-to-date
  constraint **constraintFromIndex;  // maps index to constraint

  constraintSolver(void) { 
    mech = NULL; n = -1; 
    ignored = driveForce = sign = NULL; 
    constraintFromIndex = NULL;
  }
  constraintSolver(mechanism *Mech) {
    mech = Mech; n = -1; 
    ignored = driveForce = sign = NULL; 
    constraintFromIndex = NULL;
  }
  virtual ~constraintSolver(void);

  virtual int composeMatrices(const vector &TmV);  
  virtual void updateS(void);
  virtual int computeBilateralForces(void);
  virtual int computeImpulse(void);
  virtual int computeConsistencyImpulse(void);
  virtual double computeNullspaceFStep(ptrList &U);
  virtual int applyImpulse(void);
  virtual int computeForces(ptrList *bconstraints,
			    ptrList *uconstraints,
			    const vector &TmV,
			    int &appliedImpulse);
  virtual int computeForcesIter(ptrList *bconstraints,
			ptrList *uconstraints,
			const vector &TmV,
			int &appliedImpulse);
  virtual int verifyForces(void);
  virtual int driveToZero(ptrList &U, int &gaveUp);
  virtual void computeAf(ptrList &D);
  virtual int computeFDirection(ptrList &U);
  virtual double maxStep(ptrList &U, int &limitIndex, int &limited);

  virtual constraint *getConstraint(int i) {
    return (constraint *)(constraints.list[i]);
  }
  virtual int numConstraints(void) { return constraints.n; }
  
};

int addJointConstraints(mechanism *m, ptrList &jointConstraints);




void constraint::resizeJacobian(void) { 
  Jc.resize(dim(), mech->numDOFs);
}

#endif /* INCconstraint_h */
