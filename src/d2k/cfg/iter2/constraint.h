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

extern int constraintVerboseLevel;
extern int constraintUseCorrections;
extern int constraintApplyImpulses;
extern int constraintComputeForces;
extern int constraintBreakpoint;

const double CONSTRAINT_TOL = 1e-6;
const double BCONSTRAINT_TOL = 1e-6;
const double CDOT_TOL = 1e-4;
const double BCDOT_TOL = 1e-6;

class svTriple;
class svTripleResult;
class svScalarResult;

//////////////////////////////////////////////////////////////////////
//
// bdynoConstraint.h - class definitions for dynamic constraint equations
// 
// note: bconstraints must be constructed and then added to a cfg's
// system of dynamic equations (via configuration::addConstraint)
// *after* configuration::initializeDynamics() has been called
//
//////////////////////////////////////////////////////////////////////

class constraint : public synObject {
  friend constraintSolver;
  friend configuration;
  friend serialChain;
  friend module;
protected:
  constraint(void) { cfg = NULL; findex = -1; cDotTol = CDOT_TOL; }

  //////////////////////////////////////////////////////////////////////
  // setIndex(int newIndex) - sets the position of the constraint
  //   equations in the system of dynamic equations
  //////////////////////////////////////////////////////////////////////
  virtual int setIndex(int newIndex)  { findex = newIndex; return 1; }
  inline void resizeJacobian(void);

  int findex;  // index in constraint force vector

public:
  configuration *cfg;
  matrix Jc;
  double cDotTol;
  vector C, Cdot;
  int jdirty;

  MAKE_ABSTRACT_COVER_FUNCTIONS(constraint);
  DECLARE_PARENT_CLASS(synObject);

  int index(void) const { return findex; }

  //////////////////////////////////////////////////////////////////////
  // int dim(void) - returns the dimensionality of the constraint
  //    (e.g. a rigid constraint has 6 dimensions (3R, 3T))
  //////////////////////////////////////////////////////////////////////
  virtual int dim(void) const = 0;

  virtual int correctDrift(int i) const = 0;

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
  //   jth accleration conditions are satisfied
  //////////////////////////////////////////////////////////////////////
  virtual int satisfied(vector &a, vector &f, int j) { 
    return a(j+findex) >= -CONSTRAINT_TOL; 
  }

  //////////////////////////////////////////////////////////////////////
  // needsImpulse(int i) - returns 1 if the ith dimension needs an
  //   impulse to satisfy the constraint.  assumes the constraint
  //   is active
  //////////////////////////////////////////////////////////////////////
  virtual int needsImpulse(int i) { return Cdot(i) < -cDotTol; }

  //////////////////////////////////////////////////////////////////////
  // int computeJacobian(void) - computes mapping from constraint
  //     forces to joint torques.  
  //////////////////////////////////////////////////////////////////////
  int computeJacobian(void);
};



//////////////////////////////////////////////////////////////////////'
// class uConstraint - unilateral constraint
//////////////////////////////////////////////////////////////////////'
class uconstraint : public constraint {
protected:
  uconstraint(void) { active = 1; }

public:
  int active;

  MAKE_ABSTRACT_COVER_FUNCTIONS(uconstraint);
  DECLARE_PARENT_CLASS(constraint);
};

//////////////////////////////////////////////////////////////////////
// class bconstraint - abstract base class for constraints on dynamic
//   equations, e.g. for closed kinematic chains or contact
//////////////////////////////////////////////////////////////////////
class bconstraint : public constraint {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(bconstraint);
  DECLARE_PARENT_CLASS(constraint);
  

  bconstraint(void) { cDotTol = BCDOT_TOL; }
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
  virtual int satisfied(vector &a, vector &f, int j) { 
    return fabs(a(j+findex)) < BCONSTRAINT_TOL; 
  }

  //////////////////////////////////////////////////////////////////////
  // needsImpulse(int i) - returns 1 if the ith dimension needs an
  //   impulse to satisfy the constraint.  assumes the constraint
  //   is active
  //////////////////////////////////////////////////////////////////////
  virtual int needsImpulse(int i) { return fabs(Cdot(i)) > cDotTol; }

  virtual int isBilateral(void) const { return 1; }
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
  friend configuration;
  friend serialChain;

public:
  svTripleResult *vDiff, *omegaDiff;  // allocated by class
  svTriple *vcDot1, *vcDot2;          // references to existing objects
  svTriple *omegaDot1, *omegaDot2;    // ditto

  MAKE_COVER_FUNCTIONS(rigidClosure);
  
  rigidClosure(void) {
    vcDot1 = vcDot2 = omegaDot1 = omegaDot2 = NULL;
    vDiff = omegaDiff = NULL;
    cfg = NULL;
  }

  rigidClosure(configuration *cfg,
	       svTriple *VcDot1, svTriple *VcDot2,
	       svTriple *OmegaDot1, svTriple *Omegadot2);
  rigidClosure(configuration *cfg,
	       svTriple *VcDot1, svTriple *OmegaDot1); 
  ~rigidClosure(void);

  // inherited methods
  int dim(void) const { return 6; }
  int correctDrift(int i) const { return 0; }
  
  void print(int printVal = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void) { return 1; }
  int resize(int newSize);
  int setDirtyFlags(void);
  int updateFlags(void);
  int eval(int onlyConst = 0);
  const double *getCoefficients(int whichDof) const;

  // non-virtual methods
private:  
  int init(configuration *cfg,
	   svTriple *VcDot1, svTriple *VcDot2,
	   svTriple *OmegaDot1, svTriple *Omegadot2);
};


//////////////////////////////////////////////////////////////////////
// limitConstraint - unilateral constraint for joint limits
//////////////////////////////////////////////////////////////////////

class limitConstraint : public uconstraint {
protected:
  double *coef;
  
public:
  serialChain *c;
  int jindex; // index of joint within chain
  int gindex; // global index of joint within cfg
  joint *jt;
  int sense;  // 1 = f acts in direction of joint angle, -1 = against

  MAKE_COVER_FUNCTIONS(limitConstraint);
  DECLARE_PARENT_CLASS(uconstraint);
  
  limitConstraint(void) { cfg = NULL; c = NULL; jindex = -1; }
  limitConstraint(configuration *Cfg, serialChain *C, int jtIndex);

  // inherited methods
  int dim(void) const { return 1; }
  void print(int printVal = 0);
  const double *getCoefficients(int whichDof) const { return coef; }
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
};

//////////////////////////////////////////////////////////////////////
// contact - unilateral constraint for contact
//////////////////////////////////////////////////////////////////////

class contactConstraint : public uconstraint {
public:
  serialChain *c;
  link *l;
  int linkIndex;
  triple xlink, xworld;
  triple cworld, n, tx, ty;
  matrix JcFull;
  triple pc;
  double crossProdN;
  svScalarResult *accn;

  MAKE_COVER_FUNCTIONS(contactConstraint);
  DECLARE_PARENT_CLASS(uconstraint);
  
  contactConstraint(void) { cfg = NULL; c = NULL; linkIndex = -1; }
  contactConstraint(configuration *Cfg, serialChain *C, int linkIndex,
		    const triple &xlink, const triple &cworld,
		    const triple &n);
  ~contactConstraint(void);

  // inherited methods
  int dim(void) const { return 1; }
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
};

class frictionContact : public contactConstraint {
public:
  double muS, muD;
  triple crossProd;
  double dx, dy;
  int dirInitialized;
  int atForceLimit;
  svScalarResult *accx, *accy;
  svTripleResult *acc;

  MAKE_COVER_FUNCTIONS(frictionContact);
  DECLARE_PARENT_CLASS(contactConstraint);
  
  frictionContact(void);
  frictionContact(configuration *Cfg, serialChain *C, int linkIndex,
		  const triple &xlink, const triple &cworld,
		  const triple &n);
  ~frictionContact(void);


  virtual int normalForceIndex(int i) const { return findex; }

  // inherited methods
  int dim(void) const { return 3; }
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
  int correctDrift(int i) const { return (i == 0); }
  int satisfied(vector &a, vector &f, int j);
  int needsImpulse(int i) { return (i == 0 && Cdot(i) < -cDotTol); }
  double computeAStep(vector &a, vector &da, vector &f, vector &df, int i); 
  double computeFStep(vector &a, vector &da, vector &f, vector &df, int i); 

  // new methods for this class
  void computeDirection(vector &f);
  double computeMaxStep(vector &f, vector &df, int i); 
};

//////////////////////////////////////////////////////////////////////
// constraintSolver
//////////////////////////////////////////////////////////////////////

class constraintSolver : public synObject {
public:
  MAKE_COVER_FUNCTIONS(constraintSolver);
  DECLARE_PARENT_CLASS(synObject);

  configuration *cfg;
  ptrList C, Cf, NC, NCf;
  ptrList constraints;
  vector f, df, a, da, b, bc, v1, x, thetaDot;
  matrix A, JcT, Jc, JcMinv;
  int n;
  int *ignored;
  double kp, kv;
  constraint **constraintFromIndex;

  constraintSolver(void) { 
    cfg = NULL; n = -1; ignored = NULL; kp = 16.0; kv = 8.0;
    constraintFromIndex = NULL;
  }
  constraintSolver(configuration *Cfg) {
    cfg = Cfg; n = -1; ignored = NULL; kp = 16.0; kv = 8.0;
    constraintFromIndex = NULL;
  }

  int composeMatrices(const vector &TmV);
  int computeBilateralForces(void);
  int computeImpulse(void);
  int applyImpulse(void);
  int computeForces(ptrList *bconstraints,
		    ptrList *uconstraints,
		    const vector &TmV,
		    int &appliedImpulse);

  int driveToZero(constraint *c, int idx, int &gaveUp);
  int computeFDirection(constraint *c, int idx, int driveForce);
  double maxStep(constraint *c, int d, int &limitIndex, int driveForce);

  constraint *getConstraint(int i) {
    return (constraint *)(constraints.list[i]);
  }
  int numConstraints(void) { return constraints.n; }
  
};


void constraint::resizeJacobian(void) { 
  Jc.resize(dim(), cfg->numDOFs);
}

#endif /* INCconstraint_h */
