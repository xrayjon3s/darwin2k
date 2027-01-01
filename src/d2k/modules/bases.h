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
//   $Id: bases.h,v 1.19 2003/02/12 19:11:07 xrayjones Exp $
//
// Change history:
//   $Log: bases.h,v $
//   Revision 1.19  2003/02/12 19:11:07  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.18  2003/01/16 19:07:19  xrayjones
//   Fixed bug in fixedBase, and re-enabled printLimits()
//
//   Revision 1.17  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

#ifndef INCbases_h
#define INCbases_h

#ifdef D2K_INTERNAL
#include <configuration.h>
#else
#include <darwin2k/configuration.h>
#endif

/** @name bases.h
 * @memo Robot base modules
 */

//@{

/// abstract base class for base modules that don't use components
class nonComponentBase : public baseModule {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(nonComponentBaseModule);
  DECLARE_PARENT_CLASS(baseModule);
  virtual int requiresContext(void) const { return 0; }
};

/** a fixed base for manipulators.  The base is a box with the center
 * of its lower base at a specified location, and having a specified
 * x, y, and z size. Parameters: <ul>
 * <li> 0 - base X location
 * <li> 1 - base Y location
 * <li> 2 - base Z location
 * <li> 3 - not used
 * <li> 4 - not used
 * <li> 5 - not used
 * <li> 6 - base X size
 * <li> 7 - base Y size
 * <li> 8 - base Z size
 * </ul>
 */
class fixedBase : public nonComponentBase {
 public:
  enum { BASE_X, BASE_Y, BASE_Z, ROT_X, ROT_Y, ROT_Z, X_SIZE, Y_SIZE, Z_SIZE };
  MAKE_COVER_FUNCTIONS(fixedBase);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int numParams(void) const { return 9; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int stateSize(void) const { return 0; }
  virtual int numDOF(void) const { return 0; }

  virtual int createGeometry(handedness which);
};

/** a free-flying base with 2 connectors.  The base's geometry is a
 * box with connectors on the +/-Z faces. Parameters:<ul>
 * <li> X size
 * <li> Y size
 * <li> Z size
 * </ul>
 */
class testBase : public nonComponentBase {
 public:
  MAKE_COVER_FUNCTIONS(testBase);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int numParams(void) const { return 3; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int computeCommands(void);

  virtual int createGeometry(handedness which);

  virtual int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
                              int includeRotations = 1);

  virtual void followVelocity(triple &v, triple &omega);
  virtual void planPath(triple &p1, triple &p2, quaternion &q1, quaternion &q2);
  virtual int update(void);
  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

/** a free-flying base for robots without specialized bases.  This
 * module does not have any geometry apart from two coincident connectors,
 * and it allows configuration geometry to be build entirely from
 * non-base modules. Parameters: </ul>
 * <li> 0 - indicates the endpoint that should be treated as the
 * configuration's root link
 * </ul>
 */
class virtualBase : public nonComponentBase {
 public:
  MAKE_COVER_FUNCTIONS(virtualBase);
  DECLARE_PARENT_CLASS(nonComponentBase);

  /// the index of the end effector link to use as the mechanism root link
  int whichEndPoint;

  /// the desired root link
  link *desiredRoot;

  virtual link *getDesiredRootLink(void);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int createGeometry(handedness which);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
};

/** Generic four-wheeled base module for kinematic simulation.
 * Parameters: <ul>
 *<li> 0 - chassis length
 *<li> 1 - chassis width
 *<li> 2 - chassis height
 *<li> 3 - front-to-back location of connector
 *<li> 4 - wheel radius
 */
class offroadChassis : public nonComponentBase {
 public:
  triple refPt;      // center of front axle
  double wheelbase;  // distance between axles
  double wheelSep;   // distance between left & right wheels
  double wheelRadius;
  MAKE_COVER_FUNCTIONS(offroadChassis);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int stateSize(void) const { return 6; }

  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int isHolonomic(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual double maneuverRadius(void) const { return wheelbase; }
  virtual int computeCommands(void);

  virtual int createGeometry(handedness which);

  virtual int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
                              int includeRotations = 1);

  virtual int integrateCommand(double *cmd, double *state, double *newState);

 protected:
  void moveReferencePoint(const double *state, double dx, double dy,
                          double *newState) const;
};

/** 4-wheel offroad chassis with 4-wheel drive and steering for kinematic
 * simulation.
 */
class offroadChassis4WS : public offroadChassis {
 public:
  MAKE_COVER_FUNCTIONS(offroadChassis4WS);
  DECLARE_PARENT_CLASS(offroadChassis);

  virtual int stateSize(void) const { return 6; }

  virtual int numParams(void) const { return 5; }
  virtual int isHolonomic(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual double maneuverRadius(void) const { return wheelbase / 2.0; }
  virtual int computeCommands(void);

  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

/** 4-wheel kinematic base with Mecanum omnidirectional, holonomic wheels
 */
class mechanumBase : public offroadChassis {
 public:
  MAKE_COVER_FUNCTIONS(mechanumBase);
  DECLARE_PARENT_CLASS(offroadChassis);

  virtual int stateSize(void) const { return 6; }

  virtual int numParams(void) const { return 5; }
  virtual int isHolonomic(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual double maneuverRadius(void) const { return 0; }
  virtual int computeCommands(void);

  virtual int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
                              int includeRotations = 1);
  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

#if 0
//######################################################################
//
// simpleRoverBase
//
//######################################################################
/** simple base for rovers.
 * parameters: <ul>
 *
 * <li> 0 - length
 * <li> 1 - width
 * <li> 2 - height
 * <li> 3 - thickness
 * <li> 4 - connector location (0 = corners, 1 = center of sides)
 * </ul>
 */
class simpleRoverBase : public baseModule {
public:
  MAKE_COVER_FUNCTIONS(simpleRoverBase);
  DECLARE_PARENT_CLASS(baseModule);

  // methods from module 
  virtual int numParams(void) const { return 5; } 
  virtual paramSpec * getParamSpec(void) const;
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 4; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);
  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);
  virtual int enforceConstraints(void);

  virtual double power(joint *jt, int dof) const { return 0; }
  virtual double maxVel(joint *jt, int dof) const { return 1e6; }
  virtual double maxTorque(joint *jt, int jdim, int isBraking) const { return 0; }
  virtual double contTorque(joint *jt, int jdim) const { return 0; }

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
};
#endif

class simpleJointConstraint;

//######################################################################
//
// rockerBase
//
//######################################################################
/** mobile base module with differential rocker mechanism.
 * parameters: <ul>
 *
 * <li> 0 - length
 * <li> 1 - width
 * <li> 2 - height
 * <li> 3 - thickness
 * <li> 4 - front-to-back rocker location (relative to length)
 * <li> 5 - top-to-bottom rocker location (relative to height)
 * <li> 6 - rocker tube diameter
 * <li> 7 - rocker tube thickness
 * <li> 8 - rocker tube length
 * </ul>
 */
class rockerBase : public baseModule {
 public:
  MAKE_COVER_FUNCTIONS(rockerBase);
  DECLARE_PARENT_CLASS(baseModule);
  part *leftTubePart;
  part *rightTubePart;
  link *leftTubeLink;
  link *rightTubeLink;
  simpleJointConstraint *jc;

  // methods from module
  virtual int numParams(void) const { return 9; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 4; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);
  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);
  virtual int enforceConstraints(void);

  virtual double power(joint *jt, int dof) const { return 0; }
  virtual double maxVel(joint *jt, int dof) const { return 1e6; }
  virtual double maxTorque(joint *jt, int jdim, int isBraking) const {
    return 0;
  }
  virtual double contTorque(joint *jt, int jdim) const { return 0; }

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
};

//@}

#endif /* INCbases_h */
