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
//   $Id: antennaPath.h,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: antennaPath.h,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCantennaPath_h
#define INCantennaPath_h

#ifdef D2K_INTERNAL
#include <path.h>
#else
#include <darwin2k/path.h>
#endif

/** Points the z axis of a tool at a target that is infinitely far away. The
 * position of the tool, and its rotation around the z axis, don't matter; the
 * path only commands rotations that the joints can make.
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li> int endPtNum, pathNum: see genericPath
 * <li> double az = 0: the angle of the target's direction around the z axis
 * <li> double el = 0: its angle above the horizon
 * <li> double omega = 4*pi
 * <li> double angleTol = 0.5 degrees
 * </ul>
 */
class antennaPath : public path {
 public:
  double az, el;

  MAKE_COVER_FUNCTIONS(antennaPath);
  DECLARE_PARENT_CLASS(path);

  antennaPath(void);

  virtual int readParams(paramParser *p);
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL);
  /// this isn't about waypoints
  virtual double completion(void) { return reachedEnd ? 1 : 0; }

  /// makes the path point at the target given by az and el
  void updateTarget(void);

  /// the tool's direction that corresponds to an orientation
  static triple direction(const quaternion &q);

  /** computes a rotation that moves the direction z1 to z2.
   * @param axes projects vectors onto the space of possible rotation axes
   */
  static triple computeRotation(const triple &z1, const triple &z2,
                                const matrix3 &axes);
};

#endif /* INCantennaPath_h */
