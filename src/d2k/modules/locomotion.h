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

#ifndef INClocomotion_h
#define INClocomotion_h

class contactPatch;

class locomotorModule : public toolModule {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(locomotorModule);
  DECLARE_PARENT_CLASS(toolModule);
  ptrList patches;  // list of contact patches

  contactPatch *getPatch(int i) { return (contactPatch *)(patches.list[i]); }
};

//////////////////////////////////////////////////////////////////////
// wheelModule - base class for wheels.  some properties:
//   - wheel coordinates are defined with the origin at the
//     center of the wheel's disc, along the 'inner' edge of
//     the wheel, with z axis aligned w/ rotation axis and pointing
//     towards the outer edge 
//   - worldToWheel and wheelToWorld convert between world and
//     wheel coordinates.  they are computed by computeWheelTransforms()
//////////////////////////////////////////////////////////////////////
class wheelModule : public locomotorModule {
protected:
  joint *jt;
  wheelModule(void) { jt = NULL; radius = -1; width = -1; compliance = 0; }
public:
  double radius, width, compliance;
  tmatrix worldToWheel, wheelToWorld;

  MAKE_ABSTRACT_COVER_FUNCTIONS(wheelModule);
  DECLARE_PARENT_CLASS(locomotorModule);

  virtual joint *getJoint(void) { return jt; }
  virtual const joint *getJoint(void) const { return jt; }
  virtual triple axis(void) const { return jt->axis; }
  virtual double velocity(void) const { return jt->dval; }
  virtual triple center(void) const { return jt->pos; }
  virtual triple omega(void) const { return jt->axis*jt->dval; }
  virtual int postInstantiationInit(void);
  virtual void computeWheelTransforms(void) = 0;
};

class footModule : public locomotorModule {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(footModule);
  DECLARE_PARENT_CLASS(locomotorModule);
};

class simpleWheel : public wheelModule {
public:
  MAKE_COVER_FUNCTIONS(simpleWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
  virtual void computeWheelTransforms(void);
};

class sphericalWheel : public wheelModule {
public:
  MAKE_COVER_FUNCTIONS(sphericalWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
  virtual void computeWheelTransforms(void);
};

//
// parameters:
//   0 - length
//   1 - tube diameter
//   2 - tube wall thickness
//
class simpleFoot : public footModule {
public:
  MAKE_COVER_FUNCTIONS(simpleFoot);
  DECLARE_PARENT_CLASS(footModule);

  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
};

//
// parameters: 
// 0 - overall length 
// 1 - height
// 2 - width
// 3 - thickness
//
class hexapodBase : public baseModule {
public:
  MAKE_COVER_FUNCTIONS(hexapodBase);
  DECLARE_PARENT_CLASS(baseModule);

  connector *legConnectors[6];
  endPointRec *endPoints[6];
  serialChain *chains[6];

  // methods from module 
  virtual double maxTorque(int dof, double vel) const { return 0; }
  virtual double contTorque(int dof) const { return 0; }
  virtual double maxVel(int dof) const { return 1e6; }
  virtual double actuatorInertia(int dof) const { return 0; }
  virtual int numParams(void) const { return 4; } 
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 9; }
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual void getInertialProperties(matrix &I, double &m, triple &com);
};

#endif /* INClocomotion_h */
