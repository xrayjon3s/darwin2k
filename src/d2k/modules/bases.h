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

#ifndef INCbases_h
#define INCbases_h

class module;
class baseModule;

class nonComponentBase : public baseModule {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(nonComponentBaseModule);
  DECLARE_PARENT_CLASS(baseModule);
  virtual int requiresContext(void) const { return 0; }
  virtual double maxVel(int) const { return 1e6; }
  virtual double maxTorque(int, double) const { return 1e6; }
  virtual double contTorque(int) const { return 1e6; }
  virtual double power(int dof, double vel, double force) const {
    return vel * force;
  }
  virtual double actuatorInertia(int) const { return 0; }
};

class fixedBase : public nonComponentBase {
public:
  enum { BASE_X, BASE_Y, BASE_Z, ROT_X, ROT_Y, ROT_Z, X_SIZE, Y_SIZE, Z_SIZE };
  MAKE_COVER_FUNCTIONS(fixedBase);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int isFixed(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int numParams(void) const { return 9; }
  virtual int stateSize(void) const { return 0; }

  virtual int createGeometry(handedness which);
};

class testBase : public nonComponentBase {
public:
  MAKE_COVER_FUNCTIONS(testBase);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int isFixed(void) const { return fixed; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numParams(void) const { return 3; }
  virtual int computeCommands(void);

  virtual int createGeometry(handedness which);

  virtual int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
			      int includeRotations = 1); 
  virtual int differentialMove(vector &v, double dt, int offset = 0);

  virtual void followVelocity(triple &v, triple &omega);
  virtual void planPath(triple &p1, triple &p2, 
			quaternion &q1, quaternion &q2);
  virtual int update(void);
  virtual int integrateCommand(double *cmd, double *state, double *newState);
  virtual void getInertialProperties(matrix &I, double &m, triple &com);
};

class virtualBase : public nonComponentBase {
public:
  MAKE_COVER_FUNCTIONS(virtualBase);
  DECLARE_PARENT_CLASS(nonComponentBase);
  int whichEndPoint;
  link *desiredRoot;

  virtual link *getDesiredRootLink(void);
  virtual int numParams(void) const { return 1; }
  virtual int createGeometry(handedness which);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual int numConnectors(void) const { return 2; }
};

// Parameters:
//    0 - chassis length
//    1 - chassis width
//    2 - chassis height
//    3 - front-to-back location of connector
//    4 - wheel radius
class offroadChassis : public nonComponentBase {
public:
  triple refPt;         // center of front axle
  double wheelbase;     // distance between axles
  double wheelSep;      // distance between left & right wheels
  double wheelRadius;   
  MAKE_COVER_FUNCTIONS(offroadChassis);
  DECLARE_PARENT_CLASS(nonComponentBase);

  virtual int stateSize(void) const { return 6; }

  virtual int isFixed(void) const { return fixed; }
  virtual int numParams(void) const { return 5; }
  virtual int isPlanar(void) const { return 1; }
  virtual int isHolonomic(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int isFreeFlying(void) const { return 0; }
  virtual double maneuverRadius(void) const { return wheelbase; }
  virtual int computeCommands(void);

  virtual int createGeometry(handedness which);

  virtual int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
			      int includeRotations = 1); 
  virtual int differentialMove(vector &v, double dt, int offset = 0);

  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

class offroadChassis4WS : public offroadChassis {
public:
  MAKE_COVER_FUNCTIONS(offroadChassis4WS);
  DECLARE_PARENT_CLASS(offroadChassis);

  virtual int stateSize(void) const { return 6; }

  virtual int isFixed(void) const { return fixed; }
  virtual int numParams(void) const { return 5; }
  virtual int isPlanar(void) const { return 1; }
  virtual int isHolonomic(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int isFreeFlying(void) const { return 0; }
  virtual double maneuverRadius(void) const { return wheelbase/2.0; }
  virtual int computeCommands(void);


  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

class mechanumBase : public offroadChassis {
public:
  MAKE_COVER_FUNCTIONS(mechanumBase);
  DECLARE_PARENT_CLASS(offroadChassis);

  virtual int stateSize(void) const { return 6; }

  virtual int isFixed(void) const { return fixed; }
  virtual int numParams(void) const { return 5; }
  virtual int isPlanar(void) const { return 1; }
  virtual int isHolonomic(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual double maneuverRadius(void) const { return 0; }
  virtual int computeCommands(void);

  virtual int differentialMove(vector &v, double dt, int offset = 0) {
    return baseModule::differentialMove(v, dt, offset);
  }
  virtual int integrateCommand(double *cmd, double *state, double *newState);
};

class simpleJointConstraint;

//////////////////////////////////////////////////////////////////////
// rockerBase - base module w/ differential rocker mechanism
// params
// 0 - length
// 1 - width
// 2 - height
// 3 - thickness
// 4 - front-to-back rocker location
// 5 - rocker tube diameter
// 6 - rocker tube thickness
// 7 - rocker tube length
//////////////////////////////////////////////////////////////////////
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
  virtual int numParams(void) const { return 8; } 
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 4; }
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);
  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);
  virtual int enforceConstraints(void);

  virtual double maxTorque(int dof, double vel) const { return 1e6; }
  virtual double contTorque(int dof) const { return 1e6; }
  virtual double maxVel(int dof) const { return 1e6; }
  virtual double actuatorInertia(int dof) const { return 1e-3; }
  virtual double dynamicFriction(int idx, double vel);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual void getInertialProperties(matrix &I, double &m, triple &com);
};





#endif /* INCbases_h */
