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
//   $Id: stackerPath.h,v 1.5 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: stackerPath.h,v $
//   Revision 1.5  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCstackerPath_h
#define INCstackerPath_h

#ifdef D2K_INTERNAL
#include <path.h>
#else
#include <darwin2k/path.h>
#endif

class stackerBase;

/** Moves carriers between the platform and the four corners of the rack of a
 * stackerBase. If the first joint module is a stackerGantry, then only the
 * arm moves into and out of bins, and only the gantry moves between them.
 * <p>
 * <u>File variables</u>
 * <ul>
 * <li>those of path, except for np, readPath, and pathFilename
 * <li>double armCost = 10; the relative cost for moving the arm while the
 * gantry moves, too. Can also be a task parameter.
 * </ul>
 */
class stackerPath : public path {
 public:
  int usingGantry;
  double armCost;

  MAKE_COVER_FUNCTIONS(stackerPath);
  DECLARE_PARENT_CLASS(path);

  stackerPath(void);

  ////////////////////////////////////////
  // functions from d2kComponent
  ////////////////////////////////////////
  virtual int init(std::vector<configuration *> *cfgs);
  virtual int readParams(paramParser *parser);
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  ////////////////////////////////////////
  // functions from path
  ////////////////////////////////////////
  virtual vector computeVel(double dt, quaternion *outputFrame = NULL);

  ////////////////////////////////////////
  // new methods for stackerPath
  ////////////////////////////////////////

  /// computes the waypoints for a rack
  void setWaypoints(const stackerBase *base);

  /// returns 1 if moving towards next bin/goal approach point
  int movingToNextBin(void) const;

 private:
  /// chooses the joints that move to the current target
  void updateJoints(void);
};

#endif /* INCstackerPath_h */
