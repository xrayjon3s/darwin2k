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

DEFINE_CLASS_ID(panelSection);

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
                                                    tubeFaces, 2000));

      // segment for upper edge
      segs.push_back(std::make_unique<trussSegment>(
          p1 + offset, p2 + offset, norm, tubeDiameter, tubeFaces, 2000));
      // vertical segment
      segs.push_back(std::make_unique<trussSegment>(
          p1, p1 + offset, norm, tubeDiameter, tubeFaces, 2000));
      // diagonal segment
      if (j & 1) {
        // sloping up
        segs.push_back(std::make_unique<trussSegment>(
            p1, p2 + offset, norm, tubeDiameter, tubeFaces, 2000));
      } else {
        // sloping down
        segs.push_back(std::make_unique<trussSegment>(
            p1 + offset, p2, norm, tubeDiameter, tubeFaces, 2000));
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
