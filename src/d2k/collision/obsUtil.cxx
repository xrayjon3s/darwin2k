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
//   $Id: obsUtil.cxx,v 1.6 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: obsUtil.cxx,v $
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <synObject.h>
#include <mathClasses.h>
#include <obstacles.h>

const int blockInd[][4] = {{3, 2, 1, 0}, {4, 5, 6, 7}, {3, 7, 6, 2},
                           {0, 1, 5, 4}, {2, 6, 5, 1}, {7, 3, 0, 4}};

polyhedronObstacle *makeBoxObstacle(const triple &min, const triple &max) {
  mpoly *poly = new mpoly;
  polyhedronFace *f = new polyhedronFace[6];
  triple *vert = new triple[8];
  int i, j;

  vert[0] = triple(min(0), min(1), min(2));
  vert[1] = triple(max(0), min(1), min(2));
  vert[2] = triple(max(0), max(1), min(2));
  vert[3] = triple(min(0), max(1), min(2));

  vert[4] = triple(min(0), min(1), max(2));
  vert[5] = triple(max(0), min(1), max(2));
  vert[6] = triple(max(0), max(1), max(2));
  vert[7] = triple(min(0), max(1), max(2));

  for (i = 0; i < 6; i++) {
    f[i].indices = new int[4];
    f[i].npts = 4;
    for (j = 0; j < 4; j++) {
      f[i].indices[j] = blockInd[i][j];
    }
  }

  poly->npts = 8;
  poly->nfaces = 6;
  poly->pts = vert;
  poly->faces = f;

  return new polyhedronObstacle(poly, 1);
}

polyhedronObstacle *makeGroundPlane(double x1, double y1, double x2, double y2,
                                    double z) {
  mpoly *poly = new mpoly;
  polyhedronFace *f = new polyhedronFace[1];
  triple *vert = new triple[4];
  int j;

  vert[0] = triple(x1, y1, z);
  vert[1] = triple(x1, y2, z);
  vert[2] = triple(x2, y2, z);
  vert[3] = triple(x2, y1, z);

  f[0].indices = new int[4];
  f[0].npts = 4;

  for (j = 0; j < 4; j++) {
    f[0].indices[j] = j;
  }

  poly->npts = 4;
  poly->nfaces = 1;
  poly->pts = vert;
  poly->faces = f;

  return new polyhedronObstacle(poly, 1);
}
