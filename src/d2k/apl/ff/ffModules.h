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

#ifndef INCffModules_h
#define INCffModules_h

#ifdef D2K_INTERNAL
# include <configuration.h>
# include <components.h>
#else
# include <darwin2k/configuration.h>
# include <darwin2k/components.h>
#endif

class ffBase : public baseModule {
public:
  MAKE_COVER_FUNCTIONS(ffBase);
  DECLARE_PARENT_CLASS(baseModule);

  // methods from module 
  virtual double maxTorque(int dof, double vel) const;
  virtual double contTorque(int dof) const { return maxTorque(dof, 0); }
  virtual double maxVel(int dof) const { return 1e6; }
  virtual double actuatorInertia(int dof) const { return 0; }
  virtual int numParams(void) const { return 1; }
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(handedness which);
  virtual int numConnectors(void) const { return 2; }

  // methods from baseModule
  // new methods for baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }

  void getInertialProperties(matrix &I, double &m, triple &com);
};

class MEETool: public toolModule {
public:
  MAKE_COVER_FUNCTIONS(MEETool);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};


#endif /* INCffModules_h */
