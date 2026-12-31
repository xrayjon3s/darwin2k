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

#ifndef INCtrussPath_h
#define INCtrussPath_h

#include <memory>

#ifdef D2K_INTERNAL
#include <mathClasses.h>
#else
#include <darwin2k/mathClasses.h>
#endif

class mpoly;
class payload;
class relativePath;
class endPointRec;

/// a tube of a truss. In its frame, y points along it, and z away from it.
class trussSegment {
 public:
  /// until it is added to a structure
  std::unique_ptr<mpoly> tube;
  triple p1, p2;
  triple x, y, z;
  quaternion q;

  trussSegment(const triple &P1, const triple &P2, const triple &Z, double d,
               int nfaces, double density);
  ~trussSegment(void);
};

/** Plans the steps of a robot with two hands that walks along a tube. The robot
 * holds on to the tube with one hand while it moves the other one. */
class trussPath {
 public:
  triple viaOffset[2];
  triple approachOffset[2];
  double approachDist;

  quaternion goalQ[2];
  enum { MOVING_BASE = 0, MOVING_END = 1 };
  int verboseLevel;

  triple start;
  triple goal;
  triple dir;
  double len;

  quaternion q;

  trussPath(const triple &Start, const triple &Goal, const quaternion &Q,
            double hOffset, double vOffset, double approachDist,
            double approachAngle, double transitionDist);

  int computeNextTarget(const endPointRec *fixedPt, const endPointRec *movingPt,
                        payload *truss, relativePath *p, double stride,
                        int phase, double tol, double angleTol, double vTol,
                        double viaTol);
};

#endif /* INCtrussPath_h */
