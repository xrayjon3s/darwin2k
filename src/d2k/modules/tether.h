#ifndef INCtether_h
#define INCtether_h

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
//   $Id: tether.h,v 1.11 2001/12/12 22:49:27 xrayjones Exp $
//
// Change history:
//   $Log: tether.h,v $
//   Revision 1.11  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

//######################################################################

class svScalarResult;
class tetherConstraint;

class tetherModule;

#ifdef D2K_INTERNAL
# include <componentJoints.h>
#else
# include <darwin2k/componentJoints.h>
#endif

//######################################################################
//
// tetherModule - a module for a spoolable tether
//
//######################################################################
/** a module representing a spoolable tether.  This module creates
 * a tetherConstraint whose acceleration is tied to the acceleration
 * of the module's single revolute DOF; the scale factor is determined
 * by the reel diameter.  Controllers can thus control the tether
 * by controlling the joint's angle, velocity, and acceleration.
 * Parameters:<ul>
 *<li> 0 - spool motor
 *<li> 1 - spool gearhead
 *<li> 2 - material
 *<li> 3 - reel diameter
 *<li> 4 - reel width
 *<li> 5 - plate thickness
 *</ul>
 */
class tetherModule : public componentJoint {
 public:
  MAKE_COVER_FUNCTIONS(tetherModule);
  DECLARE_PARENT_CLASS(componentJoint);
  DECLARE_COMPONENT_MEMBERS(1);

  /** the tether radius.  This is the maximum of parameter 3 and
   * the motor and gearhead diameters.
   */
  double r;

  double d;
  double w;

  /// the initial length of the tether
  double l0;

  /// the current length of the tether
  double len;         

  /// the current velocity of the tether
  double lDot;

  /// an sval for the tether's acceleration
  svScalarResult *lDotDot;

  /// the world-space anchor point for the tether
  triple anchorPt;

  /// the link-space location of the tether's exit location from the reel
  triple bodyPt;

  /// the part-space location of the tether's exit location from the reel
  triple partPt;

  /// the joint to which the tether is slaved
  joint *reel;
  
  /// the part for the base of the reel
  part *reelBase;

  /// the tetherConstraint created by the module
  tetherConstraint *tc;

  virtual int numDOF(void) const { return 1; }
  virtual int numParams(void) const { return 6; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;

  virtual int postInstantiationInit(void); 
  virtual int createGeometry(handedness which);

  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);

  virtual int updateConstraintDynamicValues(void);

  /// activates the tether constraint with the specified initial length
  virtual int activate(double l);

  /// deactivates the tether constraint
  virtual int deactivate(void);

  /// sets the anchor point (and tether length if setLength is 1)
  virtual int setAnchor(const triple &pt, int setLength = 1);

  /** returns the world-space location of the tether's exit location from the
   * reel */
  triple getBodyPt(void) { return reelBase->l->T(bodyPt); }

  /** returns a unit vector pointing in the direction of the tether, away
   * from the reel */
  triple getTetherDirection(void) {
    return normalize(anchorPt-getBodyPt());
  }

};

#endif /* INCtether_h */

