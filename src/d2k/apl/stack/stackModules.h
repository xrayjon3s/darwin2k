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

#ifdef D2K_INTERNAL
#include <components.h>
#include <configuration.h>
#include <dyno.h>
#else
#include <darwin2k/components.h>
#include <darwin2k/configuration.h>
#endif

const double stackerBinWidth = 0.45;
const double stackerBinHeight = 0.45;
const double stackerBinDepth = 0.45;
const double stackerBaseHeight = 0.45;
const double gantryCogRadius = 0.02;

/** The task's environment, and the place of the robot in it: a rack of ny*nz
 * bins at x < 0, and a platform where the robot gets or puts the carriers that
 * the bins contain. Connector 0 is on the floor, and connector 1 on the
 * ceiling. */
class stackerBase : public baseModule {
 public:
  enum { NUM_BINS, NUM_ROWS, ROBOT_X, ROBOT_Y, GOAL_X, GOAL_Y };

  int ny, nz, totalBins;
  double xc, yc;
  double xgoal, ygoal;

  MAKE_COVER_FUNCTIONS(stackerBase);
  DECLARE_PARENT_CLASS(baseModule);

  virtual int stateSize(void) const { return 0; }
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 0; }
  virtual int requiresContext(void) const { return 0; }

  virtual int createGeometry(handedness which);

  /** computes the size of a rack with at least the given number of bins.
   * @param rows the preferred number of rows */
  static void computeRack(int bins, int rows, int &ny, int &nz);

  /// where a carrier is in the bin in column y of row z
  void getBinGoalPosition(int y, int z, triple &pos, quaternion &q) const;
  /// a carrier in front of a bin
  void getBinApproachPosition(int y, int z, triple &pos, quaternion &q) const;
  /// a carrier on the platform
  void getGoalPosition(triple &pos, quaternion &q) const;
};

/** Two horizontal beams along the rack with a vertical one between them that
 * moves along the rack, and a shuttle that moves up and down on it. Belongs on
 * connector 0 of a stackerBase. The supports stand stackerBaseHeight below the
 * floor, so that the robot can reach the lowest bins. */
class stackerGantry : public jointModule {
 public:
  double len, height;
  rotaryActuator act[2];
  gearBox gbx[2];
  componentLimits lim[2];

  MAKE_COVER_FUNCTIONS(stackerGantry);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_COMPONENT_MEMBERS(1);
  // see components.h for this handy macro
  DECLARE_LIMIT_MEMBERS(lim[jt->ownerIdx + dof]);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 2; }
  virtual int isPassive(joint *jt, int dof) const { return 0; }
};

/** A horizontal beam along the rack with a shuttle. Belongs on one of the
 * connectors of a stackerBase. */
class stackerTranslator : public jointModule {
 public:
  double len;
  rotaryActuator act;
  gearBox gbx;
  componentLimits lim;

  MAKE_COVER_FUNCTIONS(stackerTranslator);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_COMPONENT_MEMBERS(1);
  DECLARE_LIMIT_MEMBERS(lim);  // see components.h for this handy macro

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 4; }
  virtual int numDOF(void) const { return 1; }
  virtual int isPassive(joint *jt, int dof) const { return 0; }
};

/// A vertical beam with a shuttle, as high as the rack
class stackerVTranslator : public jointModule {
 public:
  double height;
  rotaryActuator act;
  gearBox gbx;
  componentLimits lim;

  MAKE_COVER_FUNCTIONS(stackerVTranslator);
  DECLARE_PARENT_CLASS(jointModule);
  DECLARE_COMPONENT_MEMBERS(1);
  DECLARE_LIMIT_MEMBERS(lim);  // see components.h for this handy macro

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int isPassive(joint *jt, int dof) const { return 0; }
};

/// A blade with two hooks that lifts a carrier by its handle
class stackerGripper : public toolModule {
 public:
  MAKE_COVER_FUNCTIONS(stackerGripper);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

/// adds the modules to the synDatabase
void addStackerModules(void);

#endif /* INCstackModules_h */
