#ifndef INCtether_h
#define INCtether_h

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

class svScalarResult;
class tetherConstraint;

class tetherModule;

#ifdef D2K_INTERNAL
# include <componentJoints.h>
#else
# include <darwin2k/componentJoints.h>
#endif

//////////////////////////////////////////////////////////////////////
//
// tetherModule - a module for a spoolable tether
//
// params:
//   0 - spool motor
//   1 - spool gearhead
//   2 - material
//   3 - reel diameter
//   4 - reel width
//   5 - plate thickness
//
//////////////////////////////////////////////////////////////////////
class tetherModule : public componentJoint {
 public:
  MAKE_COVER_FUNCTIONS(tetherModule);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  double r;
  double d;
  double w;

  double l0;
  double len;         
  double lDot;
  svScalarResult *lDotDot;

  triple anchorPt;
  triple bodyPt;
  triple partPt;

  joint *reel;
  serialChain *c;
  int reelIndex;
  part *reelBase;

  tetherConstraint *tc;

  virtual int numDOF(void) const { return 1; }
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 1; }

  virtual int postInstantiationInit(void); 
  virtual int createGeometry(handedness which);

  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);

  virtual int updateConstraintDynamicValues(void);
  virtual int activate(double l);
  virtual int deactivate(void);
  virtual int setAnchor(const triple &pt, int setLength = 1);

  triple getBodyPt(void) { return reelBase->l->T(bodyPt); }
  triple getTetherDirection(void) {
    return normalize(anchorPt-getBodyPt());
  }

};

#endif /* INCtether_h */

