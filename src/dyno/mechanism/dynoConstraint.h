//######################################################################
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
//   $Id: dynoConstraint.h,v 1.52 2003/02/12 01:04:43 xrayjones Exp $
//
// Change history:
//   $Log: dynoConstraint.h,v $
//   Revision 1.52  2003/02/12 01:04:43  xrayjones
//   Added dependent include files
//
//   Revision 1.51  2002/03/20 16:49:33  xrayjones
//   Bug fixes
//
//   Revision 1.50  2002/03/19 05:32:43  xrayjones
//   misc changes
//
//   Revision 1.49  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.48  2002/03/02 21:53:09  xrayjones
//   Fixing more featherstone bugs
//
//   Revision 1.47  2002/02/28 15:33:36  xrayjones
//   Featherstone constraint stuff
//
//   Revision 1.46  2002/02/28 02:06:22  xrayjones
//   Featherstone fixes
//
//   Revision 1.45  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.44  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.43  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
//   Revision 1.42  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.41  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.40  2002/01/25 20:05:49  xrayjones
//   contact stuff
//
//   Revision 1.39  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCconstraint_h
#define INCconstraint_h

#ifdef D2K_INTERNAL
#include <dynoSvals.h>
#include <dyno.h>
#else
#include <darwin2k/dynoSvals.h>
#include <darwin2k/dyno.h>
#endif

//######################################################################
//
// Copyright 1998-2000 Chris Leger.
// All Rights Reserved
//
//######################################################################

//######################################################################
/** @name dynoConstraint.h
 * @memo Class definitions for dynamic constraints.
 * @doc dynoConstraint.h contains class definitions for dynamic constraints
 * and constraintSolver, a class that performs constraint satisfaction
 * for a system of mechanisms.
 */
//######################################################################

//@{

// magic numbers. these are mostly used in unit-independent ways,
// though just for the record I'm assuming mks units and if you're
// using something drastically different you may have to fudge these.
const double FRICTION_TOL = 1e-3;
const double FRICTION_SLIDE_TOL = 1e-3;
const double CONSTRAINT_TOL = 1e-3;
const double BCONSTRAINT_TOL = 1e-6;
const double CDOT_TOL = 1e-4;
const double BCDOT_TOL = 1e-6;
const double M_CONSTRAINT_TOL = 1 + CONSTRAINT_TOL;

class svTriple;
class svTripleResult;
class svScalarResult;
class svScalar;

//######################################################################
//
// constraint - base class for unilaterial and bilateral constraints
//
//######################################################################

// FINISH
/** base class for dynamic constraints.
 * The constraint class is used to create dynamic constraints on mechanisms.
 * Constraints restrict the motion of a mechanism by ensuring that the
 * first and second derivatives of a constraint equation are zero.  There
 * are two general classes of constraints: bilateral constraints
 * and unilateral constraints (represented by the classes bconstraint
 * and uconstraint, respectively).  The constraint equations for bilateral
 * constraints are of the form
 <pre>
 C(t) = 0
 </pre>
 * while unilateral constraints are of the form
 <pre>
 C(t) >= 0
 </pre>
 * An example of a bilateral constraint is a mechanism with a closed
 * kinematic chain, while a joint limit is a unilateral constraint.
 * Unilateral constraints are much trickier (and more computationally
 * expensive) to deal with than bilateral constraints.
 * <p>
 * From a usage point of view, you simply create a constraint and
 * then call dynamicSystem::addConstraint().  Note that the mechanism(s) which
 * are acted on by the constraint must already belong to a dynamicSystem
 * before you call addConstraint()--otherwise, the constraint
 * won't know what system to add itself to.  If you wish to delete a
 * constraint, use dynamicSystem::deleteConstraint.  If you only wish
 * to temporarily deactivate a constraint, set its 'active' member to 0.
 * Constraints are associated with mechanisms, and if you do not explicitly
 * remove and delete a constraint, the mechanism will do it automatically
 * when you delete the mechanism.  Note that you can only create constraints
 * with the new operator; you can't declare static, global, or automatic
 * constraints. (This is enforced by having a protected destructor.)
 * <p>
 * Creating new constraint classes is more involved, and unfortunately I
 * don't have time to write about it right now!  In the meantime, look
 * at the source for one of the derived classes to get you on your way.
 * <p>
 * Random notes:
 * <ul>
 * <li> Don't create any s-vals (or do anything else depending on mechanism
 * or joint offsets, indices, systemDOFs, or s-vals) in the constructor
 * since, at the time the constructor is called, mechanisms have not been
 * reparented to reflect the new constraint.  Instead, do these things in
 * createConstraintEquations().
 * </ul>
 */
class constraint : public dynoObject {
  friend class constraintSolver;
  friend class mechanism;
  friend class link;
  friend class dynamicSystem;

 public:
  virtual ~constraint(void);

 protected:
  constraint(void);

  //######################################################################
  // setIndex(int newIndex) - sets the position of the constraint
  //   equations in the system of dynamic equations
  //######################################################################
  inline virtual int setIndex(int newIndex) {
    findex = newIndex;
    return 1;
  }
  inline void resizeJacobian(void);
  int addToSystem(void);
  int removeFromSystem(void);

  int findex;  // starting index in constraint force vector

 public:
  /// mechanism owning the contraint
  mechanism *mech;

  /// The mechanism that solves the equations of 'mech': its parent, if it has
  /// one. The equations have a coefficient for each of its systemDOFs.
  const mechanism *rootMechanism() const {
    return mech->parent ? mech->parent : mech;
  }

  /// other mechanisms, if any (NULL if not)
  std::unique_ptr<std::vector<mechanism *>> otherMechs;

  /// list of links on which the constraint acts
  std::vector<link *> links;

  /// linked list of applied forces. Allocated and set by getForces
  linkForceRecord *frec;

  /// makes frec the first of a list of n records
  void allocateForceRecords(int n);
  std::vector<linkForceRecord> forceRecords;

  /// Jacobian; converts joint-space to constraint-space
  matrix Jc;

  /// tolerance on constraint time derivative
  double cDotTol;

  /// constraint value
  vector C;

  /// constraint time derivative
  vector Cdot;

  /// 0 = jacobian up-to-date, 1 = not
  int jdirty;

  /// does dimension d have a +ve force limit?
  std::vector<int> _hasPosLimit;

  /// maximum +ve force for dimension d
  std::vector<double> maxForce;

  /// NOTE: this should only be used by bconstraints
  std::vector<double> minForce;

  /// previous constraint force
  vector prevF;

  /// indicates whether the constraint is in a system
  int inSystem;

  /** Whether the constraint can stop a motion at once. Forces with a limit,
   * such as friction, can't. */
  virtual int transmitsImpulse(void) const { return 1; }

  /// position coefficient for computing corrective accelerations
  double kp;

  /// velocity coefficient for computing corrective accelerations
  double kv;

  MAKE_ABSTRACT_COVER_FUNCTIONS(constraint);
  DECLARE_PARENT_CLASS(dynoObject);

  /// returns the starting index of the constraint in the constraintSolver.
  inline int index(void) const { return findex; }

  //######################################################################
  // int dim(void) - returns the dimensionality of the constraint
  //    (number of force components)
  //    (e.g. a rigid constraint has 6 dimensions (3R, 3T))
  //######################################################################
  virtual int dim(void) const = 0;

  inline virtual int saveState(const vector &f) {
    prevF.resize(dim());
    if (findex >= 0) {
      prevF.set(f.addr(findex));
    }
    return 1;
  }

  /** Indicates whether a corrective force should be computed and applied
   * for dimension i.  Derived classes must override this method.
   */
  virtual int correctDrift(int i) const = 0;

  /** Computes a corrective acceleration for dimension i.  A
   * velocity-dependent term is included if includeVel is non-zero.
   */
  inline virtual double computeCorrection(int i, int includeVel) {
    if (includeVel) return -kp * C(i) - kv * Cdot(i);
    return -kp * C(i);
  }

  /** Returns 1 if the specified dimension has a positive force limit
   */
  inline virtual int hasPosLimit(int i) const {
    return !_hasPosLimit.empty() && _hasPosLimit[i];
  }

  /** returns 1 if the specified dimension has a negative force limit.
   * This should never be true for unilateral constraints. */
  inline virtual int hasNegLimit(int i) const { return 0; }

  /** Returns 1 if the constraint
   *   has any force limits (positive or negative).  NOTE: if a derived
   *   class has a negative force limit, or has a positive force limit
   *   but does not use _hasPosLimit, then this function should be
   *   supplied by the derived class!
   */
  inline virtual int hasForceLimits(void) const {
    return !_hasPosLimit.empty();
  }

  /** Allocates variables for constraints with positive force limits.
   *  If the constraint will have
   *   any positive force limits, this function should be called to
   *   allocate the appropriate arrays.  NOTE: only call this function
   *   if the constraint will actually be using the force limits
   */
  inline virtual void allocatePosLimits(void) {
    _hasPosLimit.assign(dim(), 0);
    maxForce.assign(dim(), 0);
  }

  /** Prints the sval, in symbolic form (if printVal == 0) or numeric form
   * (if printVal = 1).  Derived classes must override this method.
   */
  virtual void print(int printVal = 0) = 0;

  /** Creates the s-val constraint equations for the constraint.
   *  Derived classes must override this method.
   */
  virtual int createConstraintEquations(void) = 0;

  /** Removes constraint equations from the system of dynamic equations.
   * Does not necessarily delete the svals for the equations.
   *  Derived classes must override this method.
   */
  virtual int deleteConstraintEquations(void) = 0;

  /** Sets the constant terms for the constraint's s-val equations, and
   * compute values for C and Cdot.  This
   * method should also set or clear 'active', if the state is being changed.
   * Alternatively, another object can modify 'active' sometime before
   * setDynamicValues is called.
   * Derived classes must override this method.
   */
  virtual int setDynamicValues(void) = 0;

  /** returns an array of constraint coefficients.  Typically, this
   * is a pointer to the coefficients of the s-val for the 'whichDof'
   * constraint equation.  Derived classes must override this method.
   */
  virtual const double *getCoefficients(int whichDof) const = 0;

  /** resizes the s-val equations for a system with 'newSize' acceleration
   * variables.  NOTE: actual sval size becomes newSize+1; newSize
   * is size of system of equations, but s-vals have an additional
   * entry for constant terms.
   */
  virtual int resize(int newSize) = 0;

  /** sets the dirty flag for the constraint's s-val equations.  Derived
   * classes must override this method. */
  virtual int setDirtyFlags(void) = 0;

  /** updates flags for s-val equations when the dynamic equations have
   * changed.  Derived classes must override this method. */
  virtual int updateFlags(void) = 0;

  /// returns 1 if the constraint is bilateral and 0 otherwise
  inline virtual int isBilateral(void) const { return 0; }

  /** convencience function for determining if the i'th constraint
   * dimension is a frictional condition */
  inline virtual int isFrictional(int i) const { return 0; }

  /** evaluates the s-val constraint equations.  Derived classes must
   * override this method. */
  virtual int eval(int onlyConst = 0) = 0;

  /** computes the stepsize that will satisfy force conditions.  Most
   * derived classes do not need to override this method. */
  inline virtual double computeFStep(vector &a, vector &da, vector &f,
                                     vector &df, int i) {
    return -f(i) / df(i);
  }

  /** computes the stepsize that will satisfy acceleration conditions.  Most
   * derived classes do not need to override this method. */
  inline virtual double computeAStep(vector &a, vector &da, vector &f,
                                     vector &df, int i) {
    return -a(i) / da(i);
  }

  /** indicates whether the constraint's j'th acceleration condition
   * is satisfied */
  virtual int satisfied(const vector &a, const vector &f, int j) = 0;

  /** indicates whether the i'th constraint dimension needs an impulse
   * to satisfy its constraint.  This method assumes the constraint is
   * currently active. */
  inline virtual int needsImpulse(int i) {
    return (Cdot(i) < -cDotTol) && !hasPosLimit(i);
  }

  /// computes the mapping from constraint forces to joint torques.
  int computeJacobian(void);

  /** returns 1 if a constraint's positional conditions are violated (e.g
   * if a joint is past its min or max value */
  virtual int violated(void) = 0;

  /** this applies the constraint's force to the mechanism by using
   * mechanism::applyForce().  This is useful for re-computing joint
   * loads after constraints have been satisfied, thus enabling structural
   * analysis. This method uses constraint::getForces) to determine the
   * forces that should be applied; derived classes need not override it.
   */
  virtual int applyToMech(mechanism *m, int subtract = 0);

  /** returns the generalized force computed by the constraint.  For bilateral
   * constraints, this can come from mech->accF if there are no active
   * unilateral constraints; otherwise, it comes from mech->cs->f.
   */
  int getGeneralizedForce(vector &gf);

  /** computes the forces applied by the constraint (from either mech->cs->f
   * or mech->accF) and returns a linked list of linkForceRecords,
   * one for each force applied.  For example, if the constraint is between
   * two links, then there will be two records in the list--one for each
   * of the links to which a constraint force was applied.  Callers should
   * not delete the returned record, as it is reused by subsequent calls
   * and will be deleted by the constructor.  <p>
   * Note that derived classes must allocate an array (even if only size
   * 1) of linkForceRecords and assign it to frec in getForces(),
   * as that behavior is expected by applyToMech().
   */
  virtual const linkForceRecord *getForces(void) = 0;

  /** Computes the matrix that maps the constraint's forces to the force (rows
   * 0-2) and torque (rows 3-5) on l. Jt is (6 x dim).
   */
  virtual int computeLinkJacobianT(link *l, matrix6X &Jt);

  /** Computes the matrix that maps l's acceleration [omegaDot, vDot] to the
   * constraint's. J is (dim x 6). Used by Featherstone's algorithm.
   */
  virtual int computeLinkJacobian(link *l, matrixX6 &J) = 0;

  /** adds constant acceleration terms (those that don't depend on the
   * applied constraint force) to the elements of b, corresponding to
   * elements 0..(dim-1) of the acceleration constraint equation, i.e. those
   * that depend on the velocities.  Note that this method should
   * add to the elements of b, not replace them.
   */
  virtual int addConstantAccelerations(double *b) { return 1; }

  link *getLink(int i) { return links[i]; }
  int numLinks(void) { return isize(links); }
};

//######################################################################
//
// class uConstraint - unilateral constraint
//
//######################################################################

/// base class for unilateral constraints
class uconstraint : public constraint {
 protected:
  uconstraint(void) {}

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(uconstraint);
  DECLARE_PARENT_CLASS(constraint);

  //######################################################################
  // virtual int satisfied(int j) - indicates whether the constraint's
  // indicates whether the constraint's jth accleration conditions
  // are satisfied.  Derived classes can override this but will mostly
  // be able to use this implementation, which defaults to the normal
  // force conditions w/ optional force limits */
  //######################################################################
  inline virtual int satisfied(const vector &a, const vector &f, int j) {
    if (a(j + findex) > CONSTRAINT_TOL) {
      // acc is >= 0, force == 0 --> satisfied
      return fabs(f(j + findex)) <= CONSTRAINT_TOL;
    } else if (a(j + findex) < -CONSTRAINT_TOL) {
      // acc is < 0, force == limit --> satisfied
      return hasPosLimit(j) &&
             fabs(1 - f(j + findex) / maxForce[j]) <= CONSTRAINT_TOL;
    } else {
      // acceleration is 0; force must be >=0
      return f(j + findex) >= -CONSTRAINT_TOL;
    }
  }
};

//######################################################################
// class bconstraint - abstract base class for constraints on dynamic
//   equations, e.g. for closed kinematic chains or contact
//######################################################################

/// base class for bilateral constraints
class bconstraint : public constraint {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(bconstraint);
  DECLARE_PARENT_CLASS(constraint);

  // does the constraint have a negative force limit?
  std::vector<int> _hasNegLimit;

  inline bconstraint(void) { cDotTol = BCDOT_TOL; }
  //######################################################################
  // virtual double computeStep(void) - computes step size that
  //   will satisfy force conditions
  //######################################################################
  inline double computeFStep(vector &a, vector &da, vector &f, vector &df,
                             int i) {
    return HUGE_VAL;
  }

  //######################################################################
  // virtual int satisfied(int j) - indicates whether the constraint's
  //   jth accleration conditions are satisfied
  //######################################################################
  virtual int satisfied(const vector &a, const vector &f, int j) {
    double aj = a(j + findex);
    double fj = f(j + findex);
    if (fabs(aj) <= BCONSTRAINT_TOL) {
      // a(j) == 0
      if (fj >= 0) {
        // no force limit, or less than max force -> satisfied
        return !hasPosLimit(j) || fj <= maxForce[j];
      } else {
        // no force limit, or greater than min force -> satisfied
        return !hasNegLimit(j) || fj >= minForce[j];
      }
    } else if (aj > BCONSTRAINT_TOL) {
      // a(j) > 0; force better be at -ve limit
      return hasNegLimit(j) && fabs(1 - fj / minForce[j]) <= CONSTRAINT_TOL;
    } else {
      // a(j) < 0; force better be at +ve limit
      return hasPosLimit(j) && fabs(1 - fj / maxForce[j]) <= CONSTRAINT_TOL;
    }
  }

  //######################################################################
  // needsImpulse(int i) - returns 1 if the ith dimension needs an
  //   impulse to satisfy the constraint.  assumes the constraint
  //   is active
  //######################################################################
  inline virtual int needsImpulse(int i) {
    return (Cdot(i) > cDotTol && !hasNegLimit(i)) ||
           (Cdot(i) < -cDotTol && !hasPosLimit(i));
  }

  virtual int isBilateral(void) const { return 1; }

  inline virtual int hasForceLimits(void) const {
    return !_hasPosLimit.empty() || !_hasNegLimit.empty();
  }

  inline virtual int hasNegLimit(int i) const {
    return !_hasNegLimit.empty() && _hasNegLimit[i];
  }

  //######################################################################
  // virtual void allocateNegLimits(void) - if the constraint will have
  //   any positive force limits, this function should be called to
  //   allocate the appropriate arrays
  //######################################################################
  inline virtual void allocateNegLimits(void) {
    _hasNegLimit.assign(dim(), 0);
    minForce.assign(dim(), 0);
  }
};

//######################################################################
//
// rigidClosure
//
//######################################################################
/** A bilateral constraint that prevents one link from moving relative to
 * the world coordinate system, or prevents two links from moving relative
 * to each other.  After activation, a rigidClosure allows no further
 * relative motion between the two links.
 * The constraint equations for a two-link rigidClosure are:
 <pre>

    *vDiff = *l1->vcDotS + (*l1->omegaDotS ^ v1)
           - *l2->vcDotS - (*l2->omegaDotS ^ v2) + vDotTerms = 0
    *omegaDotDiff = *l1->omegaDotS - *l2->omegaDotS = 0

 </pre>
 * A one-link rigidClosure has a simpler form:
 <pre>

    *vDiff = *l1->vcDotS = 0;
    *omegaDiff = *l1->omegaDotS = 0;

 </pre>
 *
 * Users can change the value of 'distTol' if they see significant constraint
 * violations.  Selecting a smaller timestep and/or error threshold (tol)
 * in the dynoSolver can also help with this.
 *
 */
class rigidClosure : public bconstraint {
  friend class mechanism;
  friend class dynamicSystem;

 public:
  ~rigidClosure(void);

 public:
  /// one of the links being constrained
  link *l1;

  /// the other link being constrained
  link *l2;
  part *p1;
  part *p2;
  svTripleResult *vDotDiff;      // sval eqn for linear acc difference
  svTripleResult *omegaDotDiff;  // sval eqn for angular acc difference

  /** the point that both links share, in the coordinates of each link: the
   * center of mass of the lighter link.  With one link, bodyPt1 is the fixed
   * position of its center of mass in the world. */
  triple bodyPt1, bodyPt2;

  /** the orientation of l1 relative to l2, or relative to the world if there
   * is only one link */
  quaternion q1;

  // the vectors from each center of mass to the point
  triple vDotTerms, v1, v2;

  /** the tolerance on relative motion before the constraint is considered
   * to be violated.  Smaller values will lead to less violation, but
   * may slow down the simulation. */
  double distTol;

  MAKE_COVER_FUNCTIONS(rigidClosure);
  DECLARE_PARENT_CLASS(bconstraint);

  /// constructor
  rigidClosure(void) {
    vDotDiff = omegaDotDiff = NULL;
    mech = NULL;
  }

  /// constructor
  rigidClosure(link *L1, link *L2, part *p1 = NULL, part *p2 = NULL);

  /// constructor
  rigidClosure(link *L1, part *p = NULL);

  // inherited methods
  inline int dim(void) const { return 6; }
  inline int correctDrift(int i) const { return 1; }

  int setDynamicValues(void);
  void print(int printVal = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int resize(int newSize);
  int setDirtyFlags(void);
  int updateFlags(void);
  int eval(int onlyConst = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);

  const double *getCoefficients(int whichDof) const;
  int violated(void);
  const linkForceRecord *getForces(void);

  // non-virtual methods
 private:
  int init(void);
};

//######################################################################
//
// ballJointConstraint
//
//######################################################################
/** A bilateral constraint for ball joints.
 * The ballJointConstraint keeps body points on two different links
 * coincident, or keeps a body point on one link at the same world-space
 * location.
 */
class ballJointConstraint : public bconstraint {
  friend class mechanism;
  friend class dynamicSystem;

 public:
  ~ballJointConstraint(void);

 public:
  link *l1, *l2;
  part *p1, *p2;
  triple bodyPt1, bodyPt2;
  svTripleResult *vDotDiff;
  triple vDotTerms, v1, v2;

  MAKE_COVER_FUNCTIONS(ballJointConstraint);
  DECLARE_PARENT_CLASS(bconstraint);

  /** creates an initialized ballJointConstraint */
  ballJointConstraint(void) {
    mech = NULL;
    l1 = l2 = NULL;
    p1 = p2 = NULL;
    vDotDiff = NULL;
  }

  /** creates a ball joint constraint between two specified body points
   * on two links.  parts may be specified, if desired, for later computation
   * of connector forces via link::computeConnectionForces */
  ballJointConstraint(link *L1, const triple &bodyPt1, link *L2,
                      const triple &bodyPt2, part *p1 = NULL, part *p2 = NULL);

  /** creates a ball joint constraint between a body point and a fixed world
   * point.  A part may be specified, if desired, for later computation
   * of connector forces via link::computeConnectionForces */
  ballJointConstraint(link *L1, const triple &bodyPt1, const triple &worldPt,
                      part *P = NULL);

  // inherited methods
  inline int dim(void) const { return 3; }
  inline int correctDrift(int i) const { return 1; }

  int setDynamicValues(void);
  void print(int printVal = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int resize(int newSize);
  int setDirtyFlags(void);
  int updateFlags(void);
  int eval(int onlyConst = 0);
  const double *getCoefficients(int whichDof) const;
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  int violated(void);

  const linkForceRecord *getForces(void);

  // non-virtual methods
 private:
  int init(void);
};

//######################################################################
//
// planarPinConstraint
//
//######################################################################
/** A bilateral constraint for pin joints.
 * The planarPinConstraint keeps points on two links in the same world-space
 * location when projected onto a plane.
 */
class planarPinConstraint : public bconstraint {
  friend class mechanism;
  friend class dynamicSystem;

 public:
  ~planarPinConstraint(void);

 public:
  link *l1, *l2;
  part *p1, *p2;
  triple bodyPt1, bodyPt2;
  svTripleResult *vDotDiff;
  svScalarResult *vDotDiffPx;
  svScalarResult *vDotDiffPy;
  triple vDotTerms, v1, v2;
  triple n;
  triple px;
  triple py;
  triple pxWorld;
  triple pyWorld;

  MAKE_COVER_FUNCTIONS(planarPinConstraint);
  DECLARE_PARENT_CLASS(bconstraint);

  /// creates an uninitalized pin constraint
  planarPinConstraint(void) {
    mech = NULL;
    l1 = l2 = NULL;
    vDotDiff = NULL;
    p1 = p2 = NULL;
  }

  planarPinConstraint(link *L1, const triple &bodyPt1, link *L2,
                      const triple &bodyPt2, const triple &nBody1,
                      part *p1 = NULL, part *p2 = NULL);
  planarPinConstraint(link *L1, const triple &bodyPt1, const triple &worldPt,
                      const triple &nBody1, part *P = NULL);

  // inherited methods
  inline int dim(void) const { return 2; }

  inline int correctDrift(int i) const { return 1; }

  int setDynamicValues(void);
  void print(int printVal = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int resize(int newSize);
  int setDirtyFlags(void);
  int updateFlags(void);
  int eval(int onlyConst = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  const double *getCoefficients(int whichDof) const;
  int violated(void);
  int needsImpulse(int i);

  const linkForceRecord *getForces(void);

  // non-virtual methods
 private:
  int init(void);
};

//######################################################################
//
// simpleJointConstraint
//
//######################################################################

/** A bilateral constraint that constrains two joints to have equal or
 * opposite acceleration.  One use of this constraint is to simulate
 * the differential used in rocker-bogie suspensions. */
class simpleJointConstraint : public bconstraint {
  friend class mechanism;

 public:
  svTripleResult *adiff;  // sval eqn for acc difference
  int sense;              // 1 = constraint to have same acc; -1 = opposite
  joint *j1, *j2;
  int jdim1, jdim2;
  vector coef;
  double a0;
  double tol;
  part *p11, *p12;
  part *p21, *p22;

  MAKE_COVER_FUNCTIONS(simpleJointConstraint);
  DECLARE_PARENT_CLASS(bconstraint);

  simpleJointConstraint(void) {
    mech = 0;
    j1 = j2 = 0;
    tol = 1e-6;
    kp = 36;
    kv = 12;
  }
  /** constructor.  Jdim1 of joint J1 is constrained to have
   * the same (if sense = 1) or opposite (if sense = -1) acceleration
   * as Jdim2 of joint J2. */
  simpleJointConstraint(joint *J1, joint *J2, int Jdim1, int Jdim2, int sense);

  // inherited methods
  inline int dim(void) const { return 1; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  inline const double *getCoefficients(int whichDof) const {
    return coef.elem();
  }
  int eval(int onlyConst = 0);
  int createConstraintEquations(void);

  // no svals for this constraint, so these methods are trivial
  inline int deleteConstraintEquations(void) { return 1; }
  int setDynamicValues(void);
  inline int setDirtyFlags(void) {
    jdirty = 1;
    return 1;
  }
  inline int updateFlags(void) { return 1; }
  int resize(int newSize);
  inline int correctDrift(int i) const { return 1; }
  int violated(void);
  const linkForceRecord *getForces(void);
};

//######################################################################
// jointStictionConstraint - holds a joint that (almost) doesn't move, as long
//   as that needs no more than its dry friction.  The constraintSolver
//   doesn't know the limit: mechanism::computeAccelerationFromTorque()
//   releases the joints that need more, and applies their friction.
//   A joint that moves faster than vtol has friction by itself; see
//   joint::setDynamicValues().
//######################################################################
class jointStictionConstraint : public bconstraint {
  friend class mechanism;

 public:
  svTripleResult *adiff;  // sval eqn for acc difference
  joint *jt;
  double fmax;  // < 0: use the joint's dryFriction
  int jdim;
  vector coef;
  double vtol;
  int slip;  // the direction of the friction of a released joint, or 0
  part *p1, *p2;

  MAKE_COVER_FUNCTIONS(jointStictionConstraint);
  DECLARE_PARENT_CLASS(bconstraint);

  jointStictionConstraint(int Jdim = 0) {
    mech = 0;
    jt = NULL;
    vtol = 1e-3;
    jdim = Jdim;
    fmax = -1;
    slip = 0;
  }
  jointStictionConstraint(joint *jt, double fmax = -1, int Jdim = 0);

  double maxFriction(void) const {
    return fmax < 0 ? jt->dryFriction(jdim) : fmax;
  }
  int transmitsImpulse(void) const { return 0; }
  int needsImpulse(int i) { return 0; }

  // inherited methods
  inline int dim(void) const { return 1; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  inline const double *getCoefficients(int whichDof) const {
    return coef.elem();
  }
  inline int eval(int onlyConst = 0) {
    coef = 0;
    coef(jt->offset + jdim + 1) = 1;
    return 1;
  }

  int createConstraintEquations(void);

  // no svals for this constraint, so these methods are trivial
  inline int deleteConstraintEquations(void) { return 1; }
  inline int setDynamicValues(void);
  inline int setDirtyFlags(void) {
    jdirty = 1;
    return 1;
  }
  inline int updateFlags(void) { return 1; }
  int resize(int newSize);
  // it stops the joint where it is
  inline int correctDrift(int i) const { return 1; }
  double computeCorrection(int i, int includeVel) { return -kv * Cdot(i); }
  inline int violated(void) { return 0; }

  const linkForceRecord *getForces(void);
};

//######################################################################
//
// limitConstraint - unilateral constraint for joint limits
//
//######################################################################

/** A unilateral constraint for joint limits.  */
class limitConstraint : public uconstraint {
 protected:
  vector coef;

 public:
  joint *jt;  // pointer to the actual joint
  int sense;  // 1 = f acts in direction of joint angle, -1 = against
  double tol;
  int jdim;
  part *p1, *p2;

  MAKE_COVER_FUNCTIONS(limitConstraint);
  DECLARE_PARENT_CLASS(uconstraint);

  limitConstraint(void) {
    jt = NULL;
    kp = 36;
    kv = 12;
  }

  /** constructor.  jt is the joint being limited, and jdim specifies
   * which dimension of the joint is being limited. */
  limitConstraint(joint *jt, int Jdim = 0);

  // inherited methods
  inline int dim(void) const { return 1; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  inline const double *getCoefficients(int whichDof) const {
    return coef.elem();
  }
  int eval(int onlyConst = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void) { return 1; }

  // this constraint doesn't allocate any svals, so these methods
  // are all trivial.
  inline int setDynamicValues(void);
  inline int setDirtyFlags(void) {
    jdirty = 1;
    return 1;
  }
  inline int updateFlags(void) { return 1; }
  int resize(int newSize);
  inline int correctDrift(int i) const { return active; }
  int violated(void);
  const linkForceRecord *getForces(void);
};

//######################################################################
//
// tetherConstraint
//
//######################################################################
/** A unilateral constraint that keeps a point of a link within the length of a
 * tether from an anchor point that is fixed in the world.  The length can
 * depend on the angle of a reel.  The constraint equations are <pre>
  1.  a = lengthDotDot - distanceDotDot >= 0
  2.  f >= 0            (the tether can only pull)
  3.  f*a = 0
 </pre>
 * The constraint is active only while the tether is taut.
 */
class tetherConstraint : public uconstraint {
 public:
  link *l;
  part *p;

  /// where the tether is attached, in link coordinates and in the world
  triple bodyPt, worldPt;
  triple anchorPt;

  /// the joint that spools the tether, or NULL
  joint *reel;

  /// the length per radian of the reel
  double radius;

  /// the length when the reel's position is 0
  double length0;

  /// 0 if the tether is loose at one end
  int attached;

  /// the tolerance on the length
  double tol;

  /** if 0, no impulse stops the link when the tether becomes taut, but it is
   * slowed down as if the tether were a little elastic */
  int useImpulses;

  MAKE_COVER_FUNCTIONS(tetherConstraint);
  DECLARE_PARENT_CLASS(uconstraint);

  tetherConstraint(void);

  /** constructor.  bodyPt is the location of the attachment in the coordinates
   * of link l, and anchorPt that of the anchor in the world.  At first, the
   * tether is just taut. */
  tetherConstraint(link *l, const triple &bodyPt, const triple &anchorPt,
                   joint *reel = NULL, double radius = 0, part *p = NULL);

  /// attaches the tether to a new point, and makes it just taut
  void setAnchor(const triple &pt);

  /// the current length of the tether
  double length(void) const;

  /// makes the tether this long; negative values detach it
  void setLength(double length);

  // inherited methods
  inline int dim(void) const { return 1; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  const double *getCoefficients(int whichDof) const;
  int eval(int onlyConst = 0);
  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int updateFlags(void);
  int resize(int newSize);
  int correctDrift(int i) const { return active; }
  /// always includes the velocity, or a taut tether would bounce like a spring
  double computeCorrection(int i, int includeVel) {
    return uconstraint::computeCorrection(i, 1);
  }
  int needsImpulse(int i) {
    // while there is a little slack, computeCorrection() lets the link move
    return useImpulses && C(i) <= 0 && uconstraint::needsImpulse(i);
  }
  int violated(void);
  const linkForceRecord *getForces(void);

 private:
  triple n;   // direction from worldPt to the anchor
  triple pc;  // vector from the center of mass to worldPt
  triple centripetalAcc;
  double velocityTerm;  // the part of the acceleration due to rotation of n
  svTripleResult *pointAcc;
  svScalarResult *acc;
};

//######################################################################
//
// contactConstraint - unilateral constraint for contact
//
//######################################################################
/** A unilateral constraint for frictionless contact between a link and
 * a fixed surface.  The constraint equations for a frictionless contact
 * are: <pre>
  1.  an >= 0       (normal acceleration must be non-negative)
  2.  fn >= 0       (normal force must be non-negative)
  3.  fn*an >= 0    (normal force and/or normal acceleration must
 </pre>
 */
class contactConstraint : public uconstraint {
 public:
  ~contactConstraint(void);

 public:
  link *l;
  link *l2;
  part *p;
  part *p2;
  triple xlink;
  triple xworld;   // link and world coords of contact point
  triple xworld2;  // link and world coords of contact point, link 2

  // contact point of external object.  also used as xlink2
  triple cworld;
  triple n, tx, ty;        // coord basis at contact point
  triple pc;               // vector from com to contact point
  triple pc2;              // vector from com to contact point, link 2
  triple centripetalAcc;   // not used--for now
  triple centripetalAcc2;  // not used--for now
  svTripleResult *acc;     // 3D acceleration
  svScalarResult *accn;    // s-val eqn for normal acceleration at contact
  double tol;

  MAKE_COVER_FUNCTIONS(contactConstraint);
  DECLARE_PARENT_CLASS(uconstraint);

  /// constructor
  contactConstraint(void) {
    mech = NULL;
    l = l2 = NULL;
    tol = 1e-3;
    p = p2 = NULL;
    acc = NULL;
    accn = NULL;
    kp = 8;
    kv = 5;
  }

  /** constructor.  l is the link acted on by the contact.  xlink is
   * the world-space location of contact point on the link and cworld
   * is the world-space location of the contact point on the fixed
   * surface.  n is the surface normal at cworld and points outward
   * from the fixed surface.  tol is the tolerance on interpenetration
   * for the contact.  Ideally xlink and cworld are the same; however, since
   * there is a depth tolerance involved, some interpenetration always
   * occurs.  cworld is thus used to compute the amount of constraint
   * violation and corrective acceleration. */
  contactConstraint(link *L, const triple &xlink, const triple &cworld,
                    const triple &n, double tol, part *P = NULL);

  /** constructor.  l is the first link acted on by the contact, l2 is
   * the second.  xlink is the world-space location of contact point on
   * link l and xlink2 is the world-space location of the contact point on
   * link l2.  n is the surface normal at cworld and points outward from
   * l2 towards l1.  tol is the tolerance on interpenetration
   * for the contact.  Ideally xlink and xlink2 are the same; however, since
   * there is a depth tolerance involved, some interpenetration always
   * occurs.  The difference is used to compute the amount of constraint
   * violation and corrective acceleration. */
  contactConstraint(link *L, link *L2, const triple &xlink1,
                    const triple &xlink2, const triple &n, double tol,
                    part *P = NULL, part *P2 = NULL);

  /** updates constants used in the constraint equations.  This should
   * be called when using persistent contacts to update the constraint
   * for changing conditions. In the case of two-link contact, cworld
   * should be the world-space location of the contact point on the
   * second link. */
  virtual int updateConstants(const triple &xlink, const triple &cworld,
                              const triple &n, double tol);

  const linkForceRecord *getForces(void);

  // inherited methods
  inline int dim(void) const { return 1; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  /// position of the link's contact point relative to the other one
  triple relativePosition(void) const;
  /// velocity of the link's contact point relative to the other one
  triple relativeVelocity(void) const;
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
};

//######################################################################
//
// frictionContact - unilateral constraint for contact with friction
//
//######################################################################

/** A unilateral constraint for a frictional contact between a link
 * and a fixed surface.  Friction constraints are fairly complex in
 * relation to other constraint types.  For static friction (i.e. when
 * the tangential velocity is zero), the constraint equations are:
 * <pre>
 1.  an >= 0                        (normal acceleration must be non-negative)
 2.  fn >= 0                        (normal force must be non-negative)
 3.  fn*an >= 0                     (normal force and/or normal acceleration
                                     must be zero)
 4.  sqrt(fx*fx + fy*fy) <= muS*fn  (magnitude of the frictional force
                                     must be less than muS*magnitude
                                     of normal force)
 5.  ax*fx + ay*fy <= 0             (frictional force must be at least
                                     partially opposed to the tangential
                                     acceleration)
 </pre>
 * For dynamic friction, the last two conditions above are replaced by:
 * <pre>
 4.  fx = -fn*muD*vx/sqrt(vx+vy)
` 5.  fy = -fn*muD*vy/sqrt(vx+vy)
 </pre>
 * These two conditions ensure that the frictional force has magnitude
 * muD*fn and is directly opposed to the tangential velocity.
 *<p>
 * Note that contact between multiple movable links is
 * not yet implemented (it shouldn't be hard, but I haven't needed it yet.)
 *<p>
 */
class frictionContact : public contactConstraint {
 public:
  ~frictionContact(void);

 public:
  double muS, muD;       // static, dynamic coef. of friction
  double dx, dy;         // direction vector for frictional force
  int dirInitialized;    // 1 if dx, dy have been computed
  int atForceLimit;      // 1 if frictional force is at limit
  int sliding;           // 1 if tangential velocity > thresh
  svScalarResult *accx;  // acceleration in tx direction
  svScalarResult *accy;  // acceleration in ty direction

  MAKE_COVER_FUNCTIONS(frictionContact);
  DECLARE_PARENT_CLASS(contactConstraint);

  /// constructor
  frictionContact(void);

  /** constructor.  l is the link acted on by the contact.  xlink is
   * the world-space location of contact point on the link and cworld
   * is the world-space location of the contact point on the fixed
   * surface.  n is the surface normal at cworld and points outward
   * from the fixed surface.  tol is the tolerance on interpenetration
   * for the contact.  Ideally xlink and cworld are the same; however, since
   * there is a depth tolerance involved, some interpenetration always
   * occurs.  cworld is thus used to compute the amount of constraint
   * violation and corrective acceleration. */
  frictionContact(link *l, const triple &xlink, const triple &cworld,
                  const triple &n, double tol, part *p = NULL);

  // FINISH
  /** constructor.  l is the link acted on by the contact.  xlink is
   * the world-space location of contact point on the link and cworld
   * is the world-space location of the contact point on the fixed
   * surface.  n is the surface normal at cworld and points outward
   * from the fixed surface.  tol is the tolerance on interpenetration
   * for the contact.  Ideally xlink and cworld are the same; however, since
   * there is a depth tolerance involved, some interpenetration always
   * occurs.  cworld is thus used to compute the amount of constraint
   * violation and corrective acceleration. */
  frictionContact(link *l, link *l2, const triple &xlink, const triple &xlink2,
                  const triple &n, double tol, part *p = NULL, part *p2 = NULL);

  inline virtual int normalForceidx(int i) const { return findex; }

  /// the dimension of the constraint (3 for frictionContacts)
  inline int dim(void) const { return 3; }

  void print(int printVal = 0);
  int computeLinkJacobian(link *l, matrixX6 &J);
  int addConstantAccelerations(double *b);
  void updateSliding(void);
  const double *getCoefficients(int whichDof) const;
  int eval(int onlyConst = 0);
  inline virtual int isFrictional(int i) const { return (i != findex); }

  const linkForceRecord *getForces(void);

  int createConstraintEquations(void);
  int deleteConstraintEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int updateFlags(void);
  int resize(int newSize);
  int correctDrift(int i) const;
  int satisfied(const vector &a, const vector &f, int j);
  inline int needsImpulse(int i) {
    return (i == 0 && Cdot(i) < -cDotTol && !hasPosLimit(i));
  }
  double computeAStep(vector &a, vector &da, vector &f, vector &df, int i);
  double computeFStep(vector &a, vector &da, vector &f, vector &df, int i);

  // new methods for this class
  void computeDirection(vector &f);
  double computeMaxStep(vector &f, vector &df, int i);
};

//######################################################################
//
// rollingContact
//
//######################################################################

/** unilateral constraint for rolling contact with friction.
 * This contact is like a frictionContact except that it subtracts off
 * the contact point's acceleration due to the wheel's rotation about
 * the wheel axis. This simulates a rolling contact for spherical or
 * cylindrical surfaces.
 */
class rollingContact : public frictionContact {
 public:
  /// the axis of rotation for the wheel
  triple rotCenter;
  /// angular velocity of the wheel <em>due to rotation about the axle</em>
  triple rotOmega;

  MAKE_COVER_FUNCTIONS(rollingContact);
  DECLARE_PARENT_CLASS(frictionContact);

  /// constructor
  rollingContact(void) : frictionContact() { cDotTol = 1e-3; };

  /** constructor.  arguments are the same as those for the frictionContact
   * constructor with the addition of rotCenter and rotOmega, the
   * world-space rotation center and wheel angular velocity vector */
  rollingContact(link *l, const triple &xlink, const triple &cworld,
                 const triple &n, const triple &rotCenter,
                 const triple &rotOmega, double tol, part *P = NULL);

  /** constructor.  arguments are the same as those for the frictionContact
   * constructor with the addition of rotCenter and rotOmega, the
   * world-space rotation center and wheel angular velocity vector */
  rollingContact(link *l, link *l2, const triple &xlink, const triple &xlink2,
                 const triple &n, const triple &rotCenter,
                 const triple &rotOmega, double tol, part *P = NULL,
                 part *P2 = NULL);

  /** updates constants used in the constraint equations.  This should
   * be called when using persistent contacts to update the constraint
   * for changing conditions.  Note that this method is different from
   * contactConstraint::updateConstants, as it has extra arguments
   * specific for rolling contacts.  It does call
   * contactConstraint::updateContacts, though. */
  virtual int updateConstants(const triple &xlink, const triple &cworld,
                              const triple &n, const triple &rotCenter,
                              const triple &rotOmega, double tol);
  int setDynamicValues(void);
};

//######################################################################
// constraintSolver
//######################################################################
/*----------------------------------------------------------------------*/
/**
 * The constraintSolver class implements a modified version of
 * Baraff's algorithm [1], [2] for bilateral and unilateral constraints,
 * with and without static and dynamic friction.  Note that the names
 * and algorithms for most of the major functions correspond to those
 * found in [1], except for the modifcations as noted below and throughout
 * the code.  Users will not normally need to create a constraintSolver
 * or use it directly; this documentation is intended to give an overview
 * of the constraint satisfaction algorithm.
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
  std::vector<int> C,  // clamped contacts (acc = 0)
      Cf,              // clamped friction contacts
      NC,              // unclamped contacts (acc > 0)
      NCf,             // unclamped friction contacts (acc != 0, ff = max)
      S,               // sliding contacts
      Lp,              // contacts at positive force limit
      Ln;              // contacts at negative force limit

  std::vector<constraint *> constraints;  // list of pointers to all constraints
  vector f,                               // constraint force
      df,                                 // change in constraint force
      a,                                  // constraint acceleration
      da,                                 // change in acceleration
      b,                                  // constant vector in a = A*f + b
      cc,                                 // corrective accelerations, in b
      bc,                                 // temp variable
      v1,                                 // likewise
      x,                                  // ditto
      dvel,                               // velocity change due to impulse
      tol;  // contains the tolerance for each dimension

  matrix A,                  // contact matrix; converts forces to accelerations
      JcT,                   // transpose of jacobian
      Jc,                    // Jacobian
      JcMinv,                // Jacobian times inverse of mech's mass matrix
      NS,                    // Nullspace of A
      PNS,                   // Projection onto nullspace
      Rf,                    // used by computeAf()
      Af;                    // used by computeAf()
  int n;                     // total number of constraint dimensions
  std::vector<int> ignored;  // rows/columns to ignore
  std::vector<int> dropCorrection;  // don't correct errors of these rows
  std::vector<int> unreachable;     // these rows can't be satisfied
  std::vector<int> driveForce;      // driveForce[i] = 1 -> driving f(i) to zero
  std::vector<int> sign;  // direction of force; used in computeFDirection
  int nullspaceCurrent;   // 1 iff NS and PNS are up-to-date
  int bilateralOnly;      // 1 iff there are only bilateral constraints
  int failedCount;        // # times driveToZero has failed
  int useLUD;             // indicates whether LUD or SVD is used
  std::vector<constraint *> constraintFromIndex;  // maps index to constraint

  constraintSolver(void) {
    useLUD = 1;
    mech = NULL;
    n = -1;
    failedCount = 0;
  }
  constraintSolver(mechanism *Mech) {
    useLUD = 1;
    mech = Mech;
    n = -1;
    failedCount = 0;
  }
  virtual ~constraintSolver(void) = default;

  virtual int composeMatricesCommon(void);
  virtual int composeB(void);
  virtual int composeMatrices(const vector &TmV);
  virtual int composeMatricesFeatherstone(void);
  virtual void updateS(void);
  virtual int computeBilateralForces(void);
  virtual void computeImpulseVector(vector &bi);
  virtual int computeImpulse(void);
  virtual int computeConsistencyImpulse(void);
  virtual double computeNullspaceFStep(std::vector<int> &U);
  virtual int applyImpulse(void);
  virtual int computeForces(std::vector<constraint *> *bconstraints,
                            std::vector<constraint *> *uconstraints,
                            const vector &TmV, int &appliedImpulse);
  /*
  virtual int computeForcesIter(std::vector<constraint *> *bconstraints,
                        std::vector<constraint *> *uconstraints,
                        const vector &TmV,
                        int &appliedImpulse);
  */
  virtual int verifyForces(void);
  virtual int driveToZero(std::vector<int> &U, int &gaveUp);
  bool dropCorrections(void);
  bool ignoreUnreachable(const std::vector<int> &U);
  bool isSatisfied(constraint *c, int j);
  void resetSets(void);
  virtual void computeAf(std::vector<int> &D);
  virtual int computeFDirection(std::vector<int> &U);
  virtual double maxStep(std::vector<int> &U, int &limitIndex, int &limited);

  inline constraint *getConstraint(int i) { return constraints[i]; }
  inline int numConstraints(void) { return isize(constraints); }
  int solveSystem(const matrix &A, vector &x, const vector &b,
                  const std::vector<int> &ignored);
};

/** adds a jointStictionConstraint for each joint of m that has dry friction and
 * one degree of freedom.  m must already be in a dynamicSystem. */
int addJointStiction(mechanism *m);

/** adds limitConstraints to m for the joint DOFs that have limits.
 * if jointConstraints is non-NULL, any limitConstraints created
 * by the system are added to jointConstraints.
 */
int addJointConstraints(
    mechanism *m, std::vector<limitConstraint *> *jointConstraints = NULL);

inline void constraint::resizeJacobian(void) {
  Jc.resize(dim(), mech->numDOFs);
}

inline int limitConstraint::setDynamicValues(void) {
  if (jt->pos(jdim) <= jt->min(jdim) + tol) {
    // need +ve constraint force
    active = 1;
    sense = 1;
    C(0) = jt->pos(jdim) - jt->min(jdim);
    Cdot(0) = jt->vel(jdim);
  } else if (jt->pos(jdim) >= jt->max(jdim) - tol) {
    // need -ve constraint force
    active = 1;
    sense = -1;
    C(0) = jt->max(jdim) - jt->pos(jdim);
    Cdot(0) = -jt->vel(jdim);
  } else {
    active = sense = 0;
    C(0) = Cdot(0) = 0;
  }
  return 1;
}

inline int jointStictionConstraint::setDynamicValues(void) {
  Cdot(0) = jt->vel(jdim);
  active =
      !slip && fabs(Cdot(0)) < vtol && maxFriction() > 0 && !jt->isLocked(jdim);
  return 1;
}

//@}

#endif /* INCconstraint_h */
