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

#ifndef INCjoints_h
#define INCjoints_h

#ifdef D2K_INTERNAL
# include <components.h>
#else
# include <darwin2k/components.h>
#endif

class nonComponentJoint : public jointModule {
public:

  MAKE_ABSTRACT_COVER_FUNCTIONS(jointModule);
  DECLARE_PARENT_CLASS(jointModule);

  virtual int requiresContext(void) const { return 0; }
  virtual double maxVel(int) const { return 1e6; }
  virtual double maxTorque(int) const { return 1e6; }
  virtual double maxTorque(int, double) const { return 1e6; }
  virtual double contTorque(int) const { return 1e6; }
  virtual double actuatorInertia(int) const { return 0; }
};

class elbowJoint : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(elbowJoint);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

class offsetRevolute : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(offsetRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class inlineRevolute : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(inlineRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class dualArmBase : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(dualArmBase);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 3; }
  virtual int numDOF(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

class prismaticBeam2 : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(prismaticBeam2);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class prismaticBeam3 : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(prismaticBeam3)
  DECLARE_PARENT_CLASS(nonComponentJoint);
  part *p1, *p3;

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int addAdditionalIgnoredCDPairs(void);
  virtual int requiresContext(void) const { return 0; }
};


class bushJoint : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(bushJoint)
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 1; }
  virtual int numDOF(void) const { return 2; }
  virtual int numConnectors(void) const { return 3; }
  virtual int requiresContext(void) const { return 0; }
};






#endif /* INCjoints_h */
