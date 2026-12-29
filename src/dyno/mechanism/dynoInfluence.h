//######################################################################
//
// Dyno - dynamic simulation for rigid bodies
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
//   $Id: dynoInfluence.h,v 1.24 2003/07/10 00:31:50 xrayjones Exp $
//
// Change history:
//   $Log: dynoInfluence.h,v $
//   Revision 1.24  2003/07/10 00:31:50  xrayjones
//   Updating
//
//   Revision 1.23  2003/07/08 05:54:31  xrayjones
//   Adding influence types
//
//   Revision 1.22  2003/07/07 19:42:09  xrayjones
//   Added jointInfluence
//
//   Revision 1.21  2003/02/12 01:04:44  xrayjones
//   Added dependent include files
//
//   Revision 1.20  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.19  2002/01/25 20:05:49  xrayjones
//   contact stuff
//
//   Revision 1.18  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCdynoInfluence_h
#define INCdynoInfluence_h

#ifdef D2K_INTERNAL
#include <dyno.h>
#else
#include <darwin2k/dyno.h>
#endif

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/** @name dynoInfluence.h
 * @memo Header file for influence and dynoLimiter classes.
 * @doc This header contains definitions for the following classes:
 * <ul>
 * <li> dynoInfluence
 * <li> dofInfluence
 * <li> uniformField
 * <li> dampedSpring
 * <li> dofDampedSpring
 * <li> jointInfluence
 * <li> dynoLimiter
 * <li> dynoConstantLimiter
 * </ul>
 */

//@{

//######################################################################
// dynoInfluence
//######################################################################

/**
 * An abstract base class for objects that apply forces/torques
 * to mechanisms at each simulation time step, e.g. a spring or gravity
 * field.  Influences can apply their forces through link::applyForce(),
 * by adding or subtracting to mech->T, or by directly modifying
 * link::Fext and link::Next.  dynoInfluence::update is a virtual function
 * that should be supplied by derived classes, and is called by
 * dynamicSystem::computeAccelerationFromTorque each time step, after
 * the force accumulators (i.e. mech->T and link::Fext/Next) have been
 * zeroed. <p>
 * A dynamicSystem must be supplied to the constructor, and the influence
 * will be automatically deleted by the dynamicSystem when the dynamicSystem
 * is deleted.  To enforce this, the destructor is a protected method, so
 * influences cannot be created except by the new operator.
 */
class dynoInfluence : public dynoObject {
  friend class dynamicSystem;

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoInfluence);
  DECLARE_PARENT_CLASS(dynoObject);

  /// applies forces/torques to mechanism(s); should be supplied by subclasses
  virtual int apply(void) = 0;

  dynoInfluence(void) { objType = dynamicSystem::INFLUENCE; }
};

//######################################################################
//
// dofInfluence
//
//######################################################################
/**
 * Adds forces/torques to a mechanism's T vector
 * The dofInfluence acts on a mechanism in joint space, rather than
 * cartesian space.  a pointer to a vector Tcmd tells the dofInfluence
 * where to get the forces to apply.  This vector must have the same
 * size as the mechanism's T vector, i.e. the # DOFs of the mechanism.
 * This class, along with the dynoTimer, provide convenient hooks for
 * controller classes in user libraries.
 */
class dofInfluence : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS(dofInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// the mechanism
  mechanism *mech;

  /// a pointer to the vector containing the current torque command
  vector *Tcmd;

  /// constructor.  mech and Tcmd must be set later
  dofInfluence(void) {
    mech = NULL;
    Tcmd = NULL;
  }

  /// constructor
  dofInfluence(mechanism *M, vector *tcmd) {
    mech = M;
    Tcmd = tcmd;
  }

  /// adds *Tcmd to mech->T
  int apply(void);
};

//######################################################################
//
// jointInfluence
//
//######################################################################
class jointInfluence;

/// callback function for jointInfluence
typedef double (*jointInfluenceFunc)(jointInfluence *inf, void *userData);

class jointInfluence : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(jointInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// constructor
  jointInfluence(joint *Jt, jointInfluenceFunc Func, void *UserData,
                 int Jdim = 0) {
    jt = Jt;
    func = Func;
    userData = UserData;
    jdim = Jdim;
  }

  /// the joint acted on by the influence
  joint *jt;

  int jdim;

  /// function that computes the force to apply at each time step
  jointInfluenceFunc func;

  /// client data passed to the joint influence function
  void *userData;

  /// adds computed force/torque to appropriate entry in mech->T
  int apply(void);
};

//######################################################################
//
// genericInfluence
//
//######################################################################

class genericInfluence;
typedef int (*genericInfluenceFunc)(genericInfluence *inf, void *userData);

class genericInfluence : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(genericInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// constructor
  genericInfluence(genericInfluenceFunc Func, void *UserData) {
    func = Func;
    userData = UserData;
  }

  /// function that computes the force to apply at each time step
  genericInfluenceFunc func;

  /// client data passed to the influence function
  void *userData;

  /// adds computed force/torque to appropriate entry in mech->T
  int apply(void);
};

//######################################################################
//
// uniformField
//
//######################################################################
/**
 * Applies a force proportional to mass to every link.
 * The uniformField class provides an easy way to add gravity (or
 * gravity-like forces) to all links in a dynamicSystem.  The force
 * for each link is computed as acc*link::mass, where acc is a triple
 * indicating direction and magnitude.  For example, acc = (0, 0, -9.8)
 * would correspond to a gravitational acceleration of 9.8m/s^2 acting
 * in the -z direction.
 */
class uniformField : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS(uniformField);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// the direction and magnitude of the acceleration felt by each link
  triple acc;

  /// constructor
  uniformField(void) { acc = 0; }

  /// constructor
  uniformField(const triple &Acc) { acc = Acc; }

  /// applies a force of acc*link::mass to each link in the system
  int apply(void);
};

//######################################################################
//
// dampedSpring
//
//######################################################################

/**
 * A spring and dash-pot influence.
 * force = kp*(dist-restLength) - kv*vel
 */
class dampedSpring : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS(dampedSpring);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// position gain
  double kp;

  /// velocity gain
  double kv;

  /// resting length of spring
  double restLength;

  /// the first link acted on by the spring
  link *l1;

  /// the second link acted on by the spring (can be NULL)
  link *l2;

  /// the part on the first link to which the force is applied (optional)
  part *p1;

  /// the part on the second link to which the force is applied (optional)
  part *p2;

  /** the body point on l1 at which the spring force is applied.
   */
  triple bodyPt1;

  /* the body point on l2 at which the spring force is applied, or
   * the world-space location of one end of the spring if l2 is NULL.
   */
  triple bodyPt2;

  /// the last force applied by the spring; used when in a singular case.
  triple lastForce;

  /// constructor.
  dampedSpring(void) { active = 0; }

  /// constructor for a spring between a link and fixed world point
  dampedSpring(link *L1, const triple &bodyPoint, const triple &worldPt,
               double restLength = -1, part *P = NULL);

  /// constructor for a spring between points on two links
  dampedSpring(link *L1, const triple &bodyPoint1, link *L2,
               const triple &bodyPoint2, double restLength = -1,
               part *P1 = NULL, part *P2 = NULL);

  /// applies the spring force
  int apply(void);
};

//######################################################################
//
// dofDampedSpring
//
//######################################################################

/**
 * An influence that acts on a DOF as a damped spring.
 */
class dofDampedSpring : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(dofDampedSpring);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// the joint on which the influence acts
  joint *jt;

  /// the dof of the joint on which the influence acts
  int jdim;

  /// spring constant
  double ks;

  /// damping coefficient
  double kd;

  /// rest length of the spring
  double setPoint;

  dofDampedSpring(joint *Jt, double Ks, double Kd, int Jdim = 0) {
    jt = Jt;
    jdim = Jdim;
    ks = Ks;
    kd = Kd;
  }

  /// applies the spring force
  int apply(void);
};

//######################################################################
//
// compliantContactForce
//
//######################################################################

/** an influence that simulates frictionless contact forces as a damped
 * spring */
class compliantContactForce : public dynoInfluence {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(compliantContactForce);
  DECLARE_PARENT_CLASS(dynoInfluence);

  /// the link acted on by the influence
  link *l;

  /// the second link acted on by the influence (or null)
  link *l2;

  /// the part on the link to which the force is applied
  part *p;

  /// stiffness
  double kp;

  /// damping
  double kv;

  /// static friction
  double muS;

  /// dynamic friction
  double muD;

  /// velocity at which friction switches between static & dynamic
  double vtol;

  /// the body-space location of the original point of contact of the link
  triple bodyPt;

  /// the world location of the point of contact
  triple worldPt;

  /// surface normal of the fixed object at the point of contact
  triple n;

  /// constructor
  compliantContactForce(link *L, link *L2, const triple &bodyPoint,
                        const triple &WorldPt, const triple &Nworld, double Kp,
                        double Kv, part *P = NULL) {
    l = L;
    l2 = L2;
    bodyPt = bodyPoint;
    worldPt = WorldPt, n = Nworld;
    kp = Kp;
    kv = Kv;
    muS = muD = 1.0;
    vtol = 1e-4;
    p = P;
  }

  int updateContact(link *L, link *L2, const triple &bodyPoint,
                    const triple &WorldPt, const triple &Nworld, double Kp,
                    double Kv) {
    l = L;
    l2 = L2;
    bodyPt = bodyPoint;
    worldPt = WorldPt, n = Nworld;
    kp = Kp;
    kv = Kv;
    return 1;
  }

  int apply(void);
};

//######################################################################
//
// dynoLimiter
//
//######################################################################

/** Abstract base class for objects that limit the forces applied by
 * influences.  The dynamicSystem has a list of limiters, and calls
 * the limitForces() method for each limiter after applying all
 * influences.  This provides a hook for limiting actuator torques
 * in specialized manners. */
class dynoLimiter : public dynoObject {
 protected:
  dynoLimiter(void) {
    ds = NULL;
    active = 1;
    objType = dynamicSystem::LIMITER;
  }

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoLimiter);
  DECLARE_PARENT_CLASS(dynoObject);

  /// destructor
  ~dynoLimiter(void) {
    if (ds) ds->deleteLimiter(this);
    ds = NULL;
  }

  /// limits joint forces
  virtual int limitForces(void) = 0;
};

//######################################################################
//
// dynoConstantLimiter
//
//######################################################################

/** Limits joint forces/torques based on a vector of fixed limits.
 */
class dynoConstantLimiter : public dynoLimiter {
 public:
  /// vector of maximum positive forces for each DOF
  vector maxPosForce;

  /// vector of maximum negative forces for each DOF
  vector maxNegForce;

  /// the mechanism whose DOF forces are being limited
  mechanism *mech;

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoConstantLimiter);
  DECLARE_PARENT_CLASS(dynoLimiter);

  /// Constructor
  dynoConstantLimiter(mechanism *Mech) {
    mech = Mech;
    maxPosForce.resize(mech->numDOFs);
    maxNegForce.resize(mech->numDOFs);
    maxPosForce = 0;
    maxNegForce = 0;
  }

  /// limits DOF forces
  int limitForces(void);
};

//@}

#endif /* INCdynoInfluence_h */
