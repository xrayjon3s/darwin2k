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
//   $Id: stackModules.h,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: stackModules.h,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCstackModules_h
#define INCstackModules_h

#include <components.h>

const double stackerBinWidth = 0.45;
const double stackerBinHeight = 0.45;
const double stackerBinDepth = 0.45;
const double stackerBaseHeight = 0.45;
const double gantryCogRadius = 0.02;

// Parameters:
//   param 0 - # bins (ival)
//   param 1 - # bins in z direction (up)
//   param 2 - x location of connector
//   param 3 - y location of connector ([0->1], multiplied by ny+2)
//   param 4 - x location of entry
//   param 5 - y location of entry     ([0->1], multiplied by ny+2)
class stackerBase : public baseModule {
public:
  int ny, nz, totalBins;
  double xc, yc;
  double xgoal, ygoal;

  MAKE_COVER_FUNCTIONS(stackerBase);

  virtual int stateSize(void) const { return 0; }
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
  virtual int isFixed(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }

  virtual int createGeometry(handedness which);

  void getBinGoalPosition(int y, int z, triple &pos, quaternion &q);
  void getBinApproachPosition(int y, int z, triple &pos, quaternion &q);
  void getGoalPosition(triple &pos, quaternion &q);
};

// parameters:
//   0 - y motor 
//   1 - y gbx (depends on 0)
//   2 - z motor 
//   3 - z gbx (depends on 1);
//   4 - extra width
//   5 - extra height
//   6 - approach point horizontal offset
class stackerGantry : public jointModule {
public:
  double len, height, hoffset;
  stackerBase *base;
  rotaryActuator act[2];
  gearBox gbx[2];
  componentLimits lim[2];
  part *shuttlePart;

  MAKE_COVER_FUNCTIONS(stackerGantry);
  DECLARE_COMPONENT_MEMBERS(1);
  DECLARE_LIMIT_MEMBERS(lim[dof]);  // see components.h for this handy macro

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 7; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 2; }
};

// parameters:
// 0 - motor
// 1 - gearbox (depends on 0)
// 2 - extra width
class stackerTranslator : public jointModule {
public:
  double len;
  stackerBase *base;
  rotaryActuator act;
  gearBox gbx;
  componentLimits lim;

  MAKE_COVER_FUNCTIONS(stackerTranslator);
  DECLARE_COMPONENT_MEMBERS(1);
  DECLARE_LIMIT_MEMBERS(lim);  // see components.h for this handy macro

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

// parameters:
// 0 - motor
// 1 - gearbox (depends on 0)
// 3 - extra height
class stackerVTranslator : public jointModule {
public:
  double height;
  stackerBase *base;
  rotaryActuator act;
  gearBox gbx;
  componentLimits lim;

  MAKE_COVER_FUNCTIONS(stackerVTranslator);
  DECLARE_COMPONENT_MEMBERS(1);
  DECLARE_LIMIT_MEMBERS(lim);  // see components.h for this handy macro

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

// parameters:
// 0 - additional length to connector 
class stackerGripper : public toolModule {
public:
  MAKE_COVER_FUNCTIONS(stackerGripper);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

#endif /* INCstackModules_h */
