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

#ifndef INCcomponentJoints_h
#define INCcomponentJoints_h

#include <components.h>

extern int lowDetailTubeNumSides; // used for low-detail model (links too)

class componentJoint : public jointModule {
public:
  material mat;
  rotaryActuator act;
  gearBox gbx;
  componentLimits lim;

  MAKE_ABSTRACT_COVER_FUNCTIONS(componentJoint);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_LIMIT_MEMBERS(lim);  // see components.h for this handy macro
  // derived classes should include the DECLARE_COMPONENT_MEMBERS macro

  virtual int numDOF(void) const { return 1; }
};

//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - material selection (integer)
//             3 - joint angle offset (in degrees)
//             
//////////////////////////////////////////////////////////////////////
class elbowJoint2 : public componentJoint {
public:
  MAKE_COVER_FUNCTIONS(elbowJoint2);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual int numConnectors(void) const { return 3; }
};


//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - material selection (integer)
//             3 - joint angle offset (in degrees)
//             4 - wall thickness
//             5 - offset distance
//             
//////////////////////////////////////////////////////////////////////
class offsetElbow : public componentJoint {
public:
  MAKE_COVER_FUNCTIONS(offsetElbow);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
  virtual int postInstantiationInit(void);
};


//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - material selection (integer)
//             3 - outer diameter
//             4 - wall thickness
//             5 - overall length
//             
//////////////////////////////////////////////////////////////////////
class rightAngleJoint : public componentJoint {
public:
  double I, J, A;    // moments used for computing deflections
  double I2, J2, A2;    // moments used for computing deflections

  MAKE_COVER_FUNCTIONS(rightAngleJoint);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
};



//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - material selection (integer)
//             3 - outer diameter
//             4 - wall thickness
//             5 - overall length
//
// note: inner diameter & length are lower-bounded by motor & gearbox
//       dimensions
//              
//////////////////////////////////////////////////////////////////////
class inlineRevolute2 : public componentJoint {
public:
  double I, J, A;    // moments used for computing deflections
  double I2, J2, A2;    // moments used for computing deflections

  MAKE_COVER_FUNCTIONS(inlineRevolute2);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
};



//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - leadScrew selection (integer)
//             3 - material selection (integer)
//             4 - outer width
//             5 - wall thickness
//             6 - overall length
//              
//////////////////////////////////////////////////////////////////////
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
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
};


//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - leadScrew selection (integer)
//             3 - material selection (integer)
//             4 - outer width
//             5 - wall thickness
//             6 - overall length
//              
//////////////////////////////////////////////////////////////////////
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
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
  virtual int addAdditionalIgnoredCDPairs(void);
};

//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (integer)
//             1 - gearbox selection (integer)
//             2 - leadScrew selection (integer)
//             3 - material selection (integer)
//             4 - outer diameter
//             5 - wall thickness
//             6 - overall length
//              
//////////////////////////////////////////////////////////////////////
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
  virtual int numConnectors(void) const { return 2; }
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
  virtual int addAdditionalIgnoredCDPairs(void);
};

//////////////////////////////////////////////////////////////////////
//
// parameters: 0 - motor selection (joint 0)
//             1 - gearbox selection (joint 0)
//             2 - motor selection (joint 1)
//             3 - gearbox selection (joint 1)
//             4 - motor selection (joint 2)
//             5 - gearbox selection (joint 2)
//             6 - material selection (integer)
//             7 - joint-to-joint length
//             8 - link 0 OD
//             9 - link 0 wall thickness
//            10 - link 1 OD
//            11 - link 1 wall thickness
//            12 - inverted final joint? (only least significant bit used)
//             
//////////////////////////////////////////////////////////////////////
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

  DECLARE_LIMIT_MEMBERS(lim[dof]);

  virtual int numDOF(void) const { return 3; }
  virtual int numParams(void) const { return 13; }
  virtual int numConnectors(void) const { return 4; }

  virtual int postInstantiationInit(void); 
  virtual int createGeometry(handedness which);
  int createScaraGeometry(double angleOffset1, double angleOffset2, 
			  double angleOffset3);
  virtual int computeDeflections(moduleSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
};

//////////////////////////////////////////////////////////////////////
// scaraElbow2 - identical to scaraElbow, with the exception of 3 additional
//               parameters indicating joint intervals
//
// parameters: 0 - motor selection (joint 0)
//             1 - gearbox selection (joint 0)
//             2 - motor selection (joint 1)
//             3 - gearbox selection (joint 1)
//             4 - motor selection (joint 2)
//             5 - gearbox selection (joint 2)
//             6 - material selection (integer)
//             7 - joint-to-joint length
//             8 - link 0 OD
//             9 - link 0 wall thickness
//            10 - link 1 OD
//            11 - link 1 wall thickness
//            12 - inverted final joint? (only least significant bit used)
//            13 - joint angle offset (joint 0)
//            14 - joint angle offset (joint 1)
//            15 - joint angle offset (joint 2)
//             
//////////////////////////////////////////////////////////////////////
class scaraElbow2 : public scaraElbow {
public:
  MAKE_COVER_FUNCTIONS(scaraElbow2);
  DECLARE_PARENT_CLASS(scaraElbow);
  // inherit component-related stuff from scaraElbow

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 16; }
};

//////////////////////////////////////////////////////////////////////
// driveMotor - same as inlineRevolute2, but without joint limits
//////////////////////////////////////////////////////////////////////
class driveMotor : public inlineRevolute2 {
public:
  MAKE_COVER_FUNCTIONS(driveMotor);
  DECLARE_PARENT_CLASS(inlineRevolute2);
  virtual int createGeometry(handedness which);
};

#endif /* INCcomponentJoints_h */
