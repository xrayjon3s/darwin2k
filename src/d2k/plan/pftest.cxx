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
//   $Id: pftest.cxx,v 1.6 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: pftest.cxx,v $
//   Revision 1.6  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>

#include <time.h>
#include <dyno.h>
#include <configuration.h>
#include <plan.h>

const int blockInd[][4] = {{3, 2, 1, 0}, {4, 5, 6, 7}, {3, 7, 6, 2},
                           {0, 1, 5, 4}, {2, 6, 5, 1}, {7, 3, 0, 4}};

polyhedronObstacle *makeBoxObstacle(const triple &min, const triple &max) {
  Polyhedron *poly = new Polyhedron;
  PolyhedronFace *f = new PolyhedronFace[6];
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

  poly->nvertices = 8;
  poly->nfaces = 6;
  poly->vertices = vert;
  poly->faces = f;

  return new polyhedronObstacle(poly, 1);
}

int main(void) {
  pfield3 *pf = new pfield3(0.01, triple(0, 0, 0), 100, 100, 100);
  pfield3 *pf2 = new pfield3(0.01, triple(0, 0, 0), 100, 100, 100);
  sphereObstacle *s1 = new sphereObstacle(triple(0.2, 0.2, 0.2), 0.1);
  polyhedronObstacle *p1 =
      makeBoxObstacle(triple(0.5, 0.5, 0.5), triple(0.6, 0.6, 0.6));
  ptrList *obs = new ptrList;

  obs->addPtr(s1);
  obs->addPtr(p1);

  //////////////////////////////////////////////////////////////////////
  printf("computing potential: ");
  fflush(stdout);

  clock_t start = clock();
  computePotential(pf, obs);
  clock_t end = clock();
  printf(" %.1f\n", (end - start) / (double)CLOCKS_PER_SEC);

  //////////////////////////////////////////////////////////////////////
  printf("computing gradient:");
  fflush(stdout);

  start = clock();
  pfield3 *grad = computeGradient(pf);
  end = clock();
  printf(" %.1f\n", (end - start) / (double)CLOCKS_PER_SEC);
  fflush(stdout);

  //////////////////////////////////////////////////////////////////////
  printf("computing gradient(2):");
  fflush(stdout);

  triple temp(0.5, 0.5, 0.5), temp2;

  start = clock();
  for (int i = 0; i < 1000000; i++) {
    temp2 = computeGradient(pf, temp);
  }
  end = clock();
  printf(" %.1f\n", (end - start) / (double)CLOCKS_PER_SEC);
  fflush(stdout);

  temp = temp2;

  //////////////////////////////////////////////////////////////////////
  writeGradientField(pf, grad, 2, 2, "grad2.iv");
  writeGradientField(pf, grad, 10, 10, "grad10.iv");
  writeGradientField(pf, grad, 20, 20, "grad20.iv");
  delete pf;
  delete s1;
  delete p1;
  delete obs;

  return 1;
}
