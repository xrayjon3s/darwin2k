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
//   $Id: joints.h,v 1.13 2003/02/12 19:11:09 xrayjones Exp $
//
// Change history:
//   $Log: joints.h,v $
//   Revision 1.13  2003/02/12 19:11:09  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.12  2002/05/21 21:59:59  underdog
//   (elbowJoint):
//   added paramSpec and connectorSpec
//
//   Revision 1.11  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//   Revision 1.10  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//######################################################################

#ifndef INCjoints_h
#define INCjoints_h

#ifdef D2K_INTERNAL
#include <dyno.h>
#include <components.h>
#include <configuration.h>
#else
#include <darwin2k/dyno.h>
#include <darwin2k/components.h>
#include <darwin2k/configuration.h>
#endif

/** @name joints.h
 * @memo Darwin2k modules for joints without component properties.
 * @see componentJoints.h
 */

//@{

/// Base class for joints that don't have components for actuators or materials
class nonComponentJoint : public jointModule {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(jointModule);
  DECLARE_PARENT_CLASS(jointModule);

  virtual int requiresContext(void) const { return 0; }
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual double maxVel(joint *, int) const { return 1e6; }
  virtual double maxTorque(joint *, int, int) const { return 1e6; }
  virtual double contTorque(joint *, int) const { return 1e6; }
  virtual double power(joint *jt, int dof) const {
    return jt->pos(dof) * jt->vel(dof);
  }
  virtual int isPassive(joint *jt, int dof) const { return 0; }
};

/// Not yet finished
class elbowJoint : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(elbowJoint);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }

  virtual paramSpec *getParamSpec(void) const;
  virtual const connectorSpec *getConnectorSpec(void) const;
};

/// Not yet finished
class offsetRevolute : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(offsetRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

/// Revolute joint having connectors in-line with joint axis
class inlineRevolute : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(inlineRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual paramSpec *getParamSpec(void) const;
  virtual const connectorSpec *getConnectorSpec(void) const;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

/// Not yet finished
class dualArmBase : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(dualArmBase);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual int numDOF(void) const { return 2; }
};

/// Two-piece prismatic joint with rectangular cross-section
class prismaticBeam2 : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(prismaticBeam2);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

/// Three-piece prismatic joint with rectangular cross-section
class prismaticBeam3 : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(prismaticBeam3)
  DECLARE_PARENT_CLASS(nonComponentJoint);
  part *p1, *p3;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int addAdditionalIgnoredCDPairs(void);
};

/// Not yet finished
class bushJoint : public nonComponentJoint {
 public:
  MAKE_COVER_FUNCTIONS(bushJoint)
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numDOF(void) const { return 2; }
  virtual int numConnectors(void) const { return 3; }
};

//@}

#endif /* INCjoints_h */
