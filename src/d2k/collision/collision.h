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
//   $Id: collision.h,v 1.11 2002/01/27 17:02:20 xrayjones Exp $
//
// Change history:
//   $Log: collision.h,v $
//   Revision 1.11  2002/01/27 17:02:20  xrayjones
//   Fixed collisionDetector bug
//
//   Revision 1.10  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.9  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCcollision_h
#define INCcollision_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <d2kComponent.h>
# include <dynoCollision.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/d2kComponent.h>
# include <darwin2k/dynoCollision.h>
#endif

class Shape;
class configuration;

//////////////////////////////////////////////////////////////////////
//
// collision detection stuff
//
//////////////////////////////////////////////////////////////////////

/** Provides high-level wrapper for collision detection and contact 
 * calculations for configurations.  The dynamicSystem's dynoContactor
 * is used for the actual contact/collision computations.
 */
class collisionDetector : public d2kComponent {
public:
  dynoContactor *dc;

  /// the number of collisions found in the last call to checkCollisions()
  int numCollisions;

  /** indicates whether or not all cfg links should be added to the
   * dynoContactor.  If false, it is assumed that a d2kSimulator or
   * d2kComponent will add specific links to the contactor as
   * desired. */
  int addCfgLinks;

  /** If non-zero, any violations of joint limits are counted as collisions.  
   * This should not be used if joint limit constraints are also used (which
   * are enabled/disabled by the global variable addJointLimitConstraints).
   */
  int checkJointLimits;

  /** If non-zero, checkCollisions will return after finding the first
   * collision instead of finding all collisions.  This does not affect
   * contact computations.
   */
  int onlyFirst;

  /** the <a href="dynoCollisionOperation.html"> dynoCollisionOperation value
   * to use for links without attached tools.
   */
  int linkMode;

  /** the <a href="dynoCollisionOperation.html"> dynoCollisionOperation value
   * to use for links with attached tools.
   */
  int toolMode;

  /** Default value for static coefficient of friction for links other
   * than tools.  Only used when computing contacts.  The actual
   * coefficient of friction between a link and an obstacle is the
   * product of the two object's coefficients. A value of 1.0 for defaultMuS
   * is reasonable, since obstacles typically have a non-unity coefficient. */
  double defaultMuS;
  
  /** Default value for dynamic coefficient of friction for links other
   * than tools.  Only used when computing contacts. The actual
   * coefficient of friction between a link and an obstacle is the
   * product of the two object's coefficients.  A value of 1.0 for defaultMuD
   * is reasonable, since obstacles typicall have a non-unity coefficient. */
  double defaultMuD;

  /** The name of the file containing the obstacles, if obstacles should be
   * read from a file (or NULL if no file).
   */
  const char *obstacleFilename;

  ptrList obstacles;

  MAKE_COVER_FUNCTIONS(collisionDetector);
  DECLARE_PARENT_CLASS(d2kComponent);

  collisionDetector(void);
  ~collisionDetector(void);

  ////////////////////////////////////////
  // from d2kComponent
  ////////////////////////////////////////
  int readParams(paramParser *p);
  int init(ptrList *Cfgs);
  int minCfgs(void) const { return 0; }
  int maxCfgs(void) const { return -1; }
  int cleanup(void);

  ////////////////////////////////////////
  // new methods for collisionDetector
  ////////////////////////////////////////
  int checkCollisions(void);
#if 0
  ptrList *computeIntersections(void);
#endif
};

#endif /* INCcollision_h */
