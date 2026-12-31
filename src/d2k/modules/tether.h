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
// CVS ID:
//   $Id: tether.h,v 1.12 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: tether.h,v $
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//   Revision 1.11  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

#ifdef D2K_INTERNAL
#include <componentJoints.h>
#include <d2kComponent.h>
#else
#include <darwin2k/componentJoints.h>
#include <darwin2k/d2kComponent.h>
#endif

class tetherConstraint;

//######################################################################
//
// tetherModule - a module for a spoolable tether
//
//######################################################################
/** a module representing a spoolable tether.  This module creates
 * a tetherConstraint, whose length depends on the angle of the module's
 * revolute joint and the radius of the reel.  Controllers can thus control the
 * tether by controlling the joint's angle, velocity, and acceleration.  The
 * tether isn't attached to anything until setAnchor() is called, e.g. by a
 * tetherAnchor.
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

  /** the reel's radius.  This is half of the maximum of parameter 3 and
   * the motor and gearhead diameters.
   */
  double r;

  /// the link-space location of the tether's exit location from the reel
  triple bodyPt;

  /// the part-space location of the tether's exit location from the reel
  triple partPt;

  /// the joint that spools the tether
  joint *reel;

  /// the part for the base of the reel
  part *reelBase;

  /// the tetherConstraint created by the module; belongs to the dynamicSystem
  tetherConstraint *tc;

  virtual int numDOF(void) const { return 1; }
  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;

  virtual int postInstantiationInit(void);
  virtual int createGeometry(handedness which);

  virtual int hasDynamicConstraints(void) { return 1; }
  virtual int addDynamicConstraints(void);

  /// sets the length of the tether
  void setLength(double l);

  /// the current length of the tether
  double getLength(void) const;

  /// detaches the tether from its anchor point
  void detach(void);

  /** attaches the tether to a point in the world; makes the tether just taut
   * if setLength is 1 */
  void setAnchor(const triple &pt, int setLength = 1);

  /** returns the world-space location of the tether's exit location from the
   * reel */
  triple getBodyPt(void) const { return reelBase->l->T(bodyPt); }

  /** returns a unit vector pointing in the direction of the tether, away
   * from the reel */
  triple getTetherDirection(void) const;
};

//######################################################################
//
// tetherAnchor
//
//######################################################################
/** Attaches a robot to a point in the world when a simulation starts: with its
 * tetherModule, or if it doesn't have one, with a tether of constant length.
 * Parameters:<ul>
 *<li> anchorPt_m - the location of the anchor
 *<li> length_m - optional; without it, the tether is just taut at first
 *<li> useImpulses - optional; 0 lets the tether stretch a little instead of
 *     stopping the robot at once when it becomes taut
 *<li> bodyPt_m, chainIndex, and linkIndex - where a tether of constant length
 *     is attached to the robot; a negative linkIndex counts from the end of the
 *     chain
 *</ul>
 */
class tetherAnchor : public d2kComponent {
 public:
  triple anchorPt, bodyPt;
  double length;
  int useImpulses;
  int chainIndex, linkIndex;

  /// set by init(); belongs to the dynamicSystem
  tetherConstraint *tc;

  tetherAnchor(void);

  MAKE_COVER_FUNCTIONS(tetherAnchor);
  DECLARE_PARENT_CLASS(d2kComponent);

  virtual int minCfgs(void) const { return 1; }
  virtual int maxCfgs(void) const { return 1; }
  virtual int readParams(paramParser *p);
  virtual int init(std::vector<configuration *> *Cfgs);
};

#endif /* INCtether_h */
