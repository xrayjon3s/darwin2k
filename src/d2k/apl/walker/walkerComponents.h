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
//   $Id: walkerComponents.h,v 1.6 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: walkerComponents.h,v $
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCwalkerComponents_h
#define INCwalkerComponents_h

#ifdef D2K_INTERNAL
#include <memory>
#include <vector>
#include <mathClasses.h>
#include <d2kComponent.h>
#include <payload.h>
#else
#include <darwin2k/mathClasses.h>
#include <darwin2k/d2kComponent.h>
#include <darwin2k/payload.h>
#endif

class mpoly;
class relativePath;
class endPointRec;

class trussSegment {
 public:
  /// until panelSection::createGeometry() adds it to the panel
  std::unique_ptr<mpoly> tube;
  triple p1, p2;
  triple x, y, z;
  quaternion q;

  trussSegment(const triple &P1, const triple &P2, const triple &Z, double d,
               int nfaces);
  ~trussSegment(void);
};

class panelSection : public payload {
 public:
  double len;
  double h;
  int tubeFaces;
  int numSegments;
  double panelThickness;
  double tubeDiameter;

  enum { LOWER = 0, UPPER = 1, VERTICAL = 2, DIAGONAL = 3 };

  std::vector<std::unique_ptr<trussSegment>> segs;

  MAKE_COVER_FUNCTIONS(panelSection);
  DECLARE_PARENT_CLASS(payload);

  panelSection(void);
  ~panelSection(void);

  virtual int readParams(paramParser *parser);
  virtual int readFromFile(void) { return 0; }

  //////////////////////////////////////////
  // new functions for panelSection
  //////////////////////////////////////////
  int createGeometry(void);
  int setConnectorPosition(int type, int side, int idx, double d,
                           double twist = 0, double roll = 0);
  int computeFramePosition(tmatrix &frame, int type, int side, int idx,
                           double d, double twist, double roll = 0);

  //
  // convenience functions
  //
  trussSegment *getSegment(int type, int side, int idx) {
    return segs[segmentIndex(type, side, idx)].get();
  }

  int segmentIndex(int type, int side, int idx) const {
    return (side * numSegments + idx) * 4 + type;
  }

  int totalSegments(void) const { return numSegments * 12; }
};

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
                        panelSection *panel, relativePath *p, double stride,
                        int phase, double tol, double angleTol, double vTol,
                        double viaTol);
};

#endif /* INCwalkerComponents_h */
