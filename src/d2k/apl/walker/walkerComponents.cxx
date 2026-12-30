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
//   $Id: walkerComponents.cxx,v 1.9 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: walkerComponents.cxx,v $
//   Revision 1.9  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <dyno.h>
#include <dynoGeometry.h>
#include "walkerComponents.h"
#include <configuration.h>
#include <paramParser.h>
#include <path.h>

DEFINE_CLASS_ID(panelSection);

//////////////////////////////////////////////////////////////////////
//
// trussSegment stuff
//
//////////////////////////////////////////////////////////////////////
trussSegment::trussSegment(const triple &P1, const triple &P2, const triple &Z,
                           double d, int n) {
  p1 = P1;
  p2 = P2;
  z = Z;

  y = p2 - p1;  // y is along tube axis

  x = y ^ z;  // x is perp. to y and z

  z = x ^ y;  // ensure that z is perpendicular to axis of tube

  x /= abs(x);
  y /= abs(y);
  z /= abs(z);

  tmatrix temp;
  composeTmatrix(temp, x, y, z, 0);
  q = temp;

  tube = std::make_unique<mpoly>();

  std::vector<triple> &vert = tube->pts;
  std::vector<polyhedronFace> &f = tube->faces;
  vert.resize(2 * n);
  f.resize(n + 2);

  tube->density = 2000.0;
  tube->setColor(G_GREY2);

  int i;
  for (i = 0; i < n; i++) {
    double theta = i * 2 * M_PI / n;
    vert[i] = p2 + cos(theta) * x * 0.5 * d + sin(theta) * z * 0.5 * d;
    vert[i + n] = p1 + cos(theta) * x * 0.5 * d + sin(theta) * z * 0.5 * d;

    f[i].indices.resize(4);

    f[i].indices[0] = i;
    f[i].indices[1] = (i + 1) % n;
    f[i].indices[2] = n + ((i + 1) % n);
    f[i].indices[3] = n + i;
  }

  // add first end polygon
  f[n].indices.resize(n);
  for (i = 0; i < n; i++) {
    f[n].indices[i] = i;
  }

  // add second end polygon
  f[n + 1].indices.resize(n);
  for (i = 0; i < n; i++) {
    f[n + 1].indices[n - 1 - i] = n + i;
  }
}

trussSegment::~trussSegment(void) = default;

//////////////////////////////////////////////////////////////////////
//
// panelSection stuff
//
//////////////////////////////////////////////////////////////////////
panelSection::panelSection(void) = default;
panelSection::~panelSection(void) = default;

int panelSection::readParams(paramParser *p) {
  int retval = payload::readParams(p);

  retval &= p->GET_QUANTITY(len, "m");
  retval &= p->GET_QUANTITY(h, "m");
  retval &= p->GET_QUANTITY(panelThickness, "m");
  retval &= p->GET_QUANTITY(tubeDiameter, "m");
  retval &= p->GET_INT(tubeFaces);
  retval &= p->GET_INT(numSegments);

  return retval && createGeometry();
}

int panelSection::createGeometry(void) {
  int i, j;
  triple pts[3];
  triple offset(0, 0, h);

  // there are numSegments trussSegments on the top and bottom of each side,
  // numSegments vertical segments on each side, and numSegments diagonals
  // on each side; thus, total number of segments on a side is (numSegments*4),
  // and total number of segments in the panel is numSegments*12
  segs.clear();

  ///////////////////////////
  // first, create geometry
  ///////////////////////////

  // initialize corner points
  pts[0] = 0;
  pts[1] = triple(len, 0, 0);
  pts[2] = triple(len * 0.5, len * sqrt(3) / 2, 0);

  // create tubes for each side
  for (i = 0; i < 3; i++) {
    triple &pt1 = pts[i];
    triple &pt2 = pts[(i + 1) % 3];
    triple dir = pt2 - pt1;

    dir /= abs(dir);
    dir *= len / numSegments;

    for (j = 0; j < numSegments; j++) {
      // there are i*numSegments*4 segs in prev sides, and j*4 on this side

      triple p1 = pt1 + j * dir;
      triple p2 = p1 + dir;
      triple norm = dir ^ offset;

      // segment for lower edge
      segs.push_back(std::make_unique<trussSegment>(p1, p2, norm, tubeDiameter,
                                                    tubeFaces));

      // segment for upper edge
      segs.push_back(std::make_unique<trussSegment>(
          p1 + offset, p2 + offset, norm, tubeDiameter, tubeFaces));
      // vertical segment
      segs.push_back(std::make_unique<trussSegment>(p1, p1 + offset, norm,
                                                    tubeDiameter, tubeFaces));
      // diagonal segment
      if (j & 1) {
        // sloping up
        segs.push_back(std::make_unique<trussSegment>(p1, p2 + offset, norm,
                                                      tubeDiameter, tubeFaces));
      } else {
        // sloping down
        segs.push_back(std::make_unique<trussSegment>(p1 + offset, p2, norm,
                                                      tubeDiameter, tubeFaces));
      }
    }
  }

  //////////////////////////////
  // make a mechanism with a single link
  //////////////////////////////
  if (verboseLevel >= SO_INFO) {
    printf("number of segments: %d\n", isize(segs));
  }

  auto as = std::make_unique<assembly>();
  part *panel = as->addPart(std::make_unique<part>());
  as->root = panel;

  for (i = 0; i < isize(segs); i++) {
    panel->addMPoly(std::move(segs[i]->tube));
  }

  // make panel for top
  triple panelOffset = offset + triple(0, 0, tubeDiameter);
  for (i = 0; i < 3; i++) {
    pts[i] += panelOffset;
  }

  panel->addMPoly(
      extrudePolygon(3, pts, triple(0, 0, panelThickness), 2000, G_GREY2, 0));

  connector *c = panel->addConnector(0);
  connectors.push_back(c);
  as->addConnector(c);
  setConnectorPosition(LOWER, 0, 0, 2 * tubeDiameter);

  ownedMech = assembly::connectParts(std::move(as), mechanism::FREE_BASE);
  if (!ownedMech) return 0;
  m = ownedMech.get();
  l = m->root;

  if (verboseLevel >= SO_INFO) {
    printf("payload %s mass = %g\n", label.c_str(), l->mass);
  }

  return 1;
}

int panelSection::setConnectorPosition(int type, int side, int idx, double d,
                                       double twist, double roll) {
  return computeFramePosition(getConnector(0)->frame, type, side, idx, d, twist,
                              roll);
}

// NOTE: negative distance (d) indicated distance from *end* of segment
int panelSection::computeFramePosition(tmatrix &t, int type, int side, int idx,
                                       double d, double twist, double roll) {
  int whichSegment = segmentIndex(type, side, idx);
  if (whichSegment < 0 || whichSegment >= totalSegments()) {
    if (verboseLevel > SO_NONE) {
      printf("error in panelSection::setConnectorPosition():\n");
      printf("  segment index out of range (%d, should be btw 0 and %d)\n",
             whichSegment, totalSegments() - 1);
    }
    return 0;
  }

  const trussSegment *seg = segs[whichSegment].get();
  double l = abs(seg->p2 - seg->p1);
  if (d < 0) d = l + d;

  composeTmatrix(t, seg->x, seg->y, seg->z, seg->p1 + d * seg->y);
  tmatrix twistRot(0, 0, twist, 0, 0, 0);
  tmatrix rollRot(0, roll, 0, 0, 0, 0);
  t *= rollRot * twistRot;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// trussPath stuff
//
//////////////////////////////////////////////////////////////////////
trussPath::trussPath(const triple &Start, const triple &Goal,
                     const quaternion &Q, double hOffset, double vOffset,
                     double ApproachDist, double approachAngle,
                     double transitionDist) {
  start = Start;
  goal = Goal;
  q = Q;
  dir = goal - start;
  len = abs(dir);
  dir /= len;

  goal -= transitionDist * dir;
  len -= transitionDist;
  approachDist = ApproachDist;

  viaOffset[0] = q * triple(-hOffset, 0, vOffset) * (~q);
  viaOffset[1] = q * triple(hOffset, 0, vOffset) * (~q);
  goalQ[0] = q * quaternion(cos(-approachAngle / 2.0),
                            sin(-approachAngle / 2.0) * triple(0, 1, 0));
  goalQ[1] = q * quaternion(cos(approachAngle / 2.0),
                            sin(approachAngle / 2.0) * triple(0, 1, 0));

  approachOffset[0] = (goalQ[0]) * triple(0, 0, approachDist) * (~(goalQ[0]));
  approachOffset[1] = (goalQ[1]) * triple(0, 0, approachDist) * (~(goalQ[1]));
}

int trussPath::computeNextTarget(const endPointRec *fixedPt,
                                 const endPointRec *movingPt,
                                 panelSection *panel, relativePath *p,
                                 double stride, int phase, double tol,
                                 double angleTol, double vTol, double viaTol) {
  triple wstart = panel->l->T(start);
  triple wgoal = panel->l->T(goal);
  triple wdir = panel->l->Q * dir * (~panel->l->Q);

  int retval = 1;  // by default we won't reach goal this step
  double currentDist = (fixedPt->xworld - wstart) * wdir;
  double liftDist = (movingPt->xworld - wstart) * wdir;
  if (verboseLevel >= SO_INFO) {
    printf("currentDist: %.3f\n", currentDist);
    printf("liftDist: %.3f\n", liftDist);
  }

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(wstart);
    PRINT_TRIPLE(wgoal);
    PRINT_TRIPLE(wdir);
    PRINT_QUATERNION(panel->l->Q);
  }
  p->reset();
  p->np = 4;

  ///////////////////
  // deproach point
  ///////////////////
  p->waypt[0] =
      wstart + wdir * liftDist +
      movingPt->qworld * triple(0, 0, approachDist) * (~movingPt->qworld);
  // panel->l->Q*approachOffset[phase]*(~panel->l->Q);
  p->orientation[0] = (~panel->l->Q) * movingPt->qworld;
  p->stopAtPoint[0] = 0;

  ///////////////////
  // target point
  ///////////////////
  // note: swap these two if-clauses for a demonstration of zeno's paradox
  if (currentDist + stride > len) {
    if (verboseLevel >= SO_INFO) {
      printf("final step.\n");
    }
    stride = len - currentDist;
    retval = 0;
  } else if (currentDist + 2 * stride > len) {
    if (verboseLevel >= SO_INFO) {
      printf("penultimate step.\n");
    }
    stride = (len - currentDist) / 2;
  }

  p->waypt[3] = wstart + (currentDist + stride) * wdir;
  p->orientation[3] = goalQ[phase];
  p->stopAtPoint[3] = 1;

  ///////////////
  // via point
  ///////////////
  p->waypt[1] = wstart + wdir * currentDist +
                (panel->l->Q * viaOffset[phase] * (~panel->l->Q));
  p->orientation[1] = goalQ[phase];
  p->stopAtPoint[1] = 0;

  ///////////////////
  // approach point
  ///////////////////
  p->waypt[2] =
      p->waypt[3] + panel->l->Q * approachOffset[phase] * (~panel->l->Q);
  p->orientation[2] = goalQ[phase];
  p->stopAtPoint[2] = 1;

  // waypoint calculations were in world coords; need to convert back
  // to truss's coords (note that orientations are already in truss coords
  for (int i = 0; i < 4; i++) {
    triple pt;
    quaternion Q;
    p->waypt[i] = panel->l->Tinv(p->waypt[i]);
    if (!p->useSameTol) {
      p->tol[i] = tol;
      p->vTol[i] = vTol;
      p->angleTol[i] = angleTol;
    }

    if (verboseLevel >= SO_DEBUG) {
      printf("\n---waypoint %d---\n", i);
      PRINT_TRIPLE(p->waypt[i]);
      PRINT_QUATERNION(p->orientation[i]);
      p->getPoint(i, pt, Q);
      PRINT_TRIPLE(pt);
      PRINT_MATRIX(matrix(Q));
    }
  }
  if (p->useSameTol) {
    p->tol[0] = tol;
    p->vTol[0] = vTol;
    p->angleTol[0] = angleTol;
  } else {
    p->tol[0] = tol * 2;
    p->tol[1] = viaTol;
    p->angleTol[1] = 10.0 * M_PI / 180.0;
  }

  return retval;
}
