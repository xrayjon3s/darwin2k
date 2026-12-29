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
// CVS ID:
//   $Id: templateModules.h,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: templateModules.h,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCtemplateModules_h
#define INCtemplateModules_h

class templateBase : public baseModule {
 public:
  MAKE_COVER_FUNCTIONS(templateBase);
  DECLARE_PARENT_CLASS(baseModule);

  // methods from module
  virtual double maxTorque(int dof) const;
  virtual double contTorque(int dof) const;
  virtual double efficiency(int dof) const;
  virtual double maxVel(int dof) const;
  virtual double actuatorInertia(int dof) const;
  virtual int numDOF(void) const;
  virtual int requiresContext(void) const;
  virtual int createGeometry(handedness which);

  // methods from baseModule
  // new methods for baseModule
  virtual int isHolonomic(void) const;
  virtual int update(void);

  // these must be defined for bases with > 0 DOFs
  virtual int updateFromCfgVars(void);
  virtual int updateCfgVarsFromBase(void) const;
  virtual int getState(double *state, double *stateDot);
  virtual int setState(const double *state, const double *stateDot);
  virtual int integrateStateDot(double *state, double *dstate);

  ////////////////////////////////////////////////
  // motion planning
  ////////////////////////////////////////////////

  // class-specific interface functions used for motion planning.
  // these are only needed if planar motion planning is used.
  virtual double maneuverRadius(void) const { return 0; }
  virtual int getKinematicState(double *state) const;
  virtual int setKinematicState(const double *state);
  virtual int integrateCommand(double *cmd, double *state, double *newState);
  virtual int executeCommand(int i);
  virtual int executeCommand(double *cmd);

  //////////////////////////////
  // dynamics
  //////////////////////////////
  virtual int buildDynamicEqns(int totalJoints);
  int buildForceEqns(void);
  int buildVelocityEqns(void);
  virtual int setDynamicValues(const triple &baseOmega);
  virtual void freeDynamicEqns(void);

  // I, com are in world-space
  virtual void getInertialProperties(matrix &I, double &m, triple &com);
};

class templateJoint : public jointModule {
 public:
  material mat;
  rotaryActuator act;
  gearBox gbx;
  double _maxTorque;
  double _contTorque;
  double _efficiency;
  double _maxVel;
  double _actI;

  MAKE_COVER_FUNCTIONS(templateJoint);
  DECLARE_PARENT_CLASS(jointModule);

  virtual double maxTorque(int dof) const { return _maxTorque; }
  virtual double contTorque(int dof) const { return _contTorque; }
  virtual double efficiency(int dof) const { return _efficiency; }
  virtual double maxVel(int dof) const { return _maxVel; }
  virtual double actuatorInertia(int dof) const { return _actI; }
  virtual int numDOF(void) const;
  virtual int requiresContext(void) const;
  virtual int createGeometry(handedness which) = 0;
};

class templateLink : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(templateLink);
  DECLARE_PARENT_CLASS(linkModule);
  material mat;
  double I, J, A;  // moments used for computing deflections

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const;
  virtual int numConnectors(void) const;
  virtual int requiresContext(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

class templateTool : public toolModule {
  MAKE_COVER_FUNCTIONS(templateLink);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const;
  virtual int numConnectors(void) const;
  virtual int requiresContext(void) const;
};

#endif /* INCtemplateModules_h */
