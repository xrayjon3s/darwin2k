#ifndef INCcomponentJoints_h
#define INCcomponentJoints_h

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
//   $Id: componentJoints.h,v 1.20 2003/07/08 05:54:02 xrayjones Exp $
//
// Change history:
//   $Log: componentJoints.h,v $
//   Revision 1.20  2003/07/08 05:54:02  xrayjones
//   foo
//
//   Revision 1.19  2003/02/12 19:11:08  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.18  2003/01/16 18:55:47  xrayjones
//   Added joint modules w/ 2-stage gearheads
//
//   Revision 1.17  2002/01/25 01:53:51  xrayjones
//   Fixed doc error for offsetElbow
//
//   Revision 1.16  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

#ifdef D2K_INTERNAL
#include <dyno.h>
#include <configuration.h>
#include <components.h>
#else
#include <darwin2k/dyno.h>
#include <darwin2k/configuration.h>
#include <darwin2k/components.h>
#endif

/** @name componentJoints.h
 * @memo Darwin2k modules that use components
 * @see components.h
 * @see joints.h
 */

//@{

//@Include: tether.h

/** base class for joint modules using components.
 * Derived classes should include the DECLARE_COMPONENT_MEMBERS macro,
 * declared in components.h. */
class componentJoint : public jointModule {
 public:
  /// material for the joint
  material mat;

  /// the joint's motor
  rotaryActuator act;

  /// the joint's gearhead
  gearBox gbx;

  /// joint position, velocity, and torque limits computed from the components
  componentLimits lim;

  MAKE_ABSTRACT_COVER_FUNCTIONS(componentJoint);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_LIMIT_MEMBERS(lim);

  virtual int numDOF(void) const { return 1; }
  virtual int isPassive(joint *jt, int jdim) const { return 0; }
};

//######################################################################
//
// elbowJoint2
//
//######################################################################
/** simple revolute elbow joint.
 * parameters: <ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - material selection (integer)
 * <li> 3 - joint angle offset (in degrees)
 * </ul>
 */
class elbowJoint2 : public componentJoint {
 public:
  MAKE_COVER_FUNCTIONS(elbowJoint2);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual const connectorSpec *getConnectorSpec(void) const;
};

//######################################################################
//
// offsetElbow
//
//######################################################################
/** an elbow joint with an offset mounting bracket.
 * parameters: </ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - material selection (integer)
 * <li> 3 - initial joint angle (in radians)
 * <li> 4 - wall thickness
 * <li> 5 - offset distance
 * </ul>
 */
class offsetElbow : public componentJoint {
 public:
  MAKE_COVER_FUNCTIONS(offsetElbow);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual int postInstantiationInit(void);
};

//######################################################################
//
// offsetElbow2
//
//######################################################################
/** an elbow joint with a two-stage gearbox
 * parameters: </ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - aux gearbox selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - initial joint angle (in radians)
 * <li> 5 - wall thickness
 * <li> 6 - offset distance
 * <li> 7 - use additional aux gearbox? (integer)
 * </ul>
 */
class offsetElbow2 : public offsetElbow {
 public:
  gearBox auxGbx;

  MAKE_COVER_FUNCTIONS(offsetElbow2);
  DECLARE_PARENT_CLASS(offsetElbow);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 8; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int postInstantiationInit(void);
};

//######################################################################
//
// rightAngleJoint
//
//######################################################################
/** a joint module with one connector at a right-angle to the joint axis.
 * parameters: <ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - material selection (integer)
 * <li> 3 - outer diameter
 * <li> 4 - wall thickness
 * <li> 5 - overall length
 * </ul>
 */
class rightAngleJoint : public componentJoint {
 public:
  double I, J, A;     // moments used for computing deflections
  double I2, J2, A2;  // moments used for computing deflections

  MAKE_COVER_FUNCTIONS(rightAngleJoint);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

//######################################################################
//
// rightAngleJoint2
//
//######################################################################
/** a joint module with one connector at a right-angle to the joint axis
 * and a two-stage gearhead.
 * parameters: <ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - aux gearbox selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - outer diameter
 * <li> 5 - wall thickness
 * <li> 6 - overall length
 * <li> 7 - use additional aux gearbox? (integer)
 * </ul>
 */
class rightAngleJoint2 : public rightAngleJoint {
 public:
  gearBox auxGbx;

  MAKE_COVER_FUNCTIONS(rightAngleJoint2);
  DECLARE_PARENT_CLASS(rightAngleJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 8; }
  virtual paramSpec *getParamSpec(void) const;
};

//######################################################################
//
// inlineRevolute2
//
//######################################################################

/** a joint module with two connectors aligned with the joint axis.
 * parameters: <ul>
 *
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - material selection (integer)
 * <li> 3 - outer diameter
 * <li> 4 - wall thickness
 * <li> 5 - overall length
 * </ul>
 * note: inner diameter & length are lower-bounded by motor & gearbox
 *       dimensions
 */
class inlineRevolute2 : public componentJoint {
 public:
  double I, J, A;     // moments used for computing deflections
  double I2, J2, A2;  // moments used for computing deflections

  MAKE_COVER_FUNCTIONS(inlineRevolute2);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

//######################################################################
//
// inlineRevolute3
//
//######################################################################

/** a joint module with two connectors aligned with the joint axis, and
 * a two-stage gearhead.
 * parameters: <ul>
 *
 * <li> 0 - motor selection (integer)
 * <li> 1 - 1st stage gearbox selection (integer)
 * <li> 2 - 2nd (aux) stage gearbox selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - outer diameter
 * <li> 5 - wall thickness
 * <li> 6 - overall length
 * <li> 7 - use additional aux gearbox? (integer)
 * </ul>
 * note: inner diameter & length are lower-bounded by motor & gearbox
 *       dimensions
 */
class inlineRevolute3 : public inlineRevolute2 {
 public:
  gearBox auxGbx;

  MAKE_COVER_FUNCTIONS(inlineRevolute3);
  DECLARE_PARENT_CLASS(inlineRevolute2);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 8; }
  virtual paramSpec *getParamSpec(void) const;
};

//######################################################################
//
// prismaticBeam2M
//
//######################################################################
/** a two-segment telescoping joint module.
 * parameters: <ul>
 *
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - leadScrew selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - outer width
 * <li> 5 - wall thickness
 * <li> 6 - overall length
 * </ul>
 */
class prismaticBeam2M : public componentJoint {
 public:
  leadScrew screw;
  double I1, J1, A1;
  double I2, J2, A2;
  double A12;
  int reversed;
  part *p1, *p2;

  virtual int createGeometry(handedness which);
  MAKE_COVER_FUNCTIONS(prismaticBeam2M);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 7; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

//######################################################################
//
// prismaticBeam3M
//
//######################################################################
/** a three-section telescoping joint module.
 * parameters: <ul>
 *
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - leadScrew selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - outer width
 * <li> 5 - wall thickness
 * <li> 6 - overall length
 * </ul>
 */
class prismaticBeam3M : public componentJoint {
 public:
  leadScrew screw;
  double I1, J1, A1;
  double I2, J2, A2;
  double I3, J3, A3;
  double A12, A23, A123;
  part *p1, *p2, *p3;
  int reversed;

  MAKE_COVER_FUNCTIONS(prismaticBeam3M)
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 7; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual int addAdditionalIgnoredCDPairs(void);
};

//######################################################################
//
// prismaticTube
//
//######################################################################
/** a three-section telescoping joint module.
 * parameters: <ul>
 * <li> 0 - motor selection (integer)
 * <li> 1 - gearbox selection (integer)
 * <li> 2 - leadScrew selection (integer)
 * <li> 3 - material selection (integer)
 * <li> 4 - outer diameter
 * <li> 5 - wall thickness
 * <li> 6 - overall length
 * </ul>
 */
class prismaticTube : public componentJoint {
 public:
  leadScrew screw;
  double I1, J1, A1;
  double I2, J2, A2;
  double I3, J3, A3;
  double A12, A23, A123;
  part *p1, *p2, *p3;
  int reversed;

  MAKE_COVER_FUNCTIONS(prismaticTube);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 7; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual int addAdditionalIgnoredCDPairs(void);
};

//######################################################################
//
// scaraElbow
//
//######################################################################
/** a SCARA joint module with three joints.
 * parameters: <ul>
 *
 * <li> 0 - motor selection (joint 0)
 * <li> 1 - gearbox selection (joint 0)
 * <li> 2 - motor selection (joint 1)
 * <li> 3 - gearbox selection (joint 1)
 * <li> 4 - motor selection (joint 2)
 * <li> 5 - gearbox selection (joint 2)
 * <li> 6 - material selection (integer)
 * <li> 7 - joint-to-joint length
 * <li> 8 - link 0 OD
 * <li> 9 - link 0 wall thickness
 * <li> 10 - link 1 OD
 * <li> 11 - link 1 wall thickness
 * <li> 12 - inverted final joint? (only least significant bit used)
 * </ul>
 */
class scaraElbow : public jointModule {
 public:
  material mat;
  rotaryActuator act[3];
  gearBox gbx[3];
  componentLimits lim[3];
  double I[2], J[2], A[2];
  part *tube[2];
  int reversed;

  MAKE_COVER_FUNCTIONS(scaraElbow);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_COMPONENT_MEMBERS(1);

  DECLARE_LIMIT_MEMBERS(lim[jt->ownerIdx + dof]);

  virtual int numDOF(void) const { return 3; }
  virtual int numParams(void) const { return 13; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 4; }
  virtual const connectorSpec *getConnectorSpec(void) const;

  virtual int isPassive(joint *jt, int jdim) const { return 0; }

  virtual int postInstantiationInit(void);
  virtual int createGeometry(handedness which);
  int createScaraGeometry(double angleOffset1, double angleOffset2,
                          double angleOffset3);
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

//######################################################################
//
// scaraElbow2
//
//######################################################################
/** Identical to scaraElbow, with the exception of 3 additional
 *  parameters indicating joint intervals.
 * parameters: <ul>
 * <li> 0 - motor selection (joint 0)
 * <li> 1 - gearbox selection (joint 0)
 * <li> 2 - motor selection (joint 1)
 * <li> 3 - gearbox selection (joint 1)
 * <li> 4 - motor selection (joint 2)
 * <li> 5 - gearbox selection (joint 2)
 * <li> 6 - material selection (integer)
 * <li> 7 - joint-to-joint length
 * <li> 8 - link 0 OD
 * <li> 9 - link 0 wall thickness
 * <li> 10 - link 1 OD
 * <li> 11 - link 1 wall thickness
 * <li> 12 - inverted final joint? (only least significant bit used)
 * <li> 13 - joint angle offset (joint 0)
 * <li> 14 - joint angle offset (joint 1)
 * <li> 15 - joint angle offset (joint 2)
 * </ul>
 */
class scaraElbow2 : public scaraElbow {
 public:
  MAKE_COVER_FUNCTIONS(scaraElbow2);
  DECLARE_PARENT_CLASS(scaraElbow);
  // inherit component-related stuff from scaraElbow

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 16; }
  virtual paramSpec *getParamSpec(void) const;
};

//######################################################################
//
// driveMotor
//
//######################################################################

/// same as inlineRevolute2, but without joint limits.
class driveMotor : public inlineRevolute2 {
 public:
  MAKE_COVER_FUNCTIONS(driveMotor);
  DECLARE_PARENT_CLASS(inlineRevolute2);
  virtual int createGeometry(handedness which);
};

/**
 * a componentJoint that reads its geometry from a file.
 * Parameters:
 * <ul>
 * <li>0 - selection component for part 1 fileGeometry
 * <li>1 - selection component for part 2 fileGeometry
 * <li>2 - selection component for rotaryActuator
 * <li>3 - selection component for gearhead 1
 * <li>4 - selection component for gearhead 2
 * <li>5 - selection component for material
 * <li>6 - joint mode: 0 = passive, 1-stage, 2 = 2-stage
 * <li>7 - frame from part 1 to use for joint connection
 * <li>8 - frame from part 2 to use for joint connection
 * <li>9 - joint limit min  (use min > max to disable limits)
 * <li>10 - joint limit max (use min > max to disable limits)
 * </ul>
 */
class genericJoint : public componentJoint {
  int _numConnectors;

 public:
  fileGeometry geo[2];
  material mat2;
  gearBox auxGbx;
  int useAuxGbx;
  double amin, amax;
  std::vector<connectorSpec> specs;
  std::vector<std::string> specNames;
  int passive;

  MAKE_COVER_FUNCTIONS(genericJoint);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  genericJoint(void);
  ~genericJoint(void);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 11; }
  virtual paramSpec *getParamSpec(void) const;
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int numConnectors(void) const { return _numConnectors; }
  virtual int isPassive(joint *jt, int jdim) const { return passive; }
};

//@}

#endif /* INCcomponentJoints_h */
