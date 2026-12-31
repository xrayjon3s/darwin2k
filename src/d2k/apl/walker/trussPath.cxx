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

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <dynoGeometry.h>
#include "trussPath.h"
#include <configuration.h>
#include <path.h>
#include <payload.h>

trussSegment::trussSegment(const triple &P1, const triple &P2, const triple &Z,
                           double d, int n, double density) {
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

  tube->density = density;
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
    f[n].indices[i] = n - 1 - i;
  }

  // add second end polygon
  f[n + 1].indices.resize(n);
  for (i = 0; i < n; i++) {
    f[n + 1].indices[i] = n + i;
  }
}

trussSegment::~trussSegment(void) = default;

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
                                 const endPointRec *movingPt, payload *truss,
                                 relativePath *p, double stride, int phase,
                                 double tol, double angleTol, double vTol,
                                 double viaTol) {
  triple wstart = truss->l->T(start);
  triple wgoal = truss->l->T(goal);
  triple wdir = truss->l->Q * dir * (~truss->l->Q);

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
    PRINT_QUATERNION(truss->l->Q);
  }
  p->reset();
  p->np = 4;

  ///////////////////
  // deproach point
  ///////////////////
  // (the hand may be on another tube)
  p->waypt[0] = movingPt->xworld + movingPt->qworld *
                                       triple(0, 0, approachDist) *
                                       (~movingPt->qworld);
  // truss->l->Q*approachOffset[phase]*(~truss->l->Q);
  p->orientation[0] = (~truss->l->Q) * movingPt->qworld;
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
                (truss->l->Q * viaOffset[phase] * (~truss->l->Q));
  p->orientation[1] = goalQ[phase];
  p->stopAtPoint[1] = 0;

  ///////////////////
  // approach point
  ///////////////////
  p->waypt[2] =
      p->waypt[3] + truss->l->Q * approachOffset[phase] * (~truss->l->Q);
  p->orientation[2] = goalQ[phase];
  p->stopAtPoint[2] = 1;

  // waypoint calculations were in world coords; need to convert back
  // to truss's coords (note that orientations are already in truss coords
  for (int i = 0; i < 4; i++) {
    triple pt;
    quaternion Q;
    p->waypt[i] = truss->l->Tinv(p->waypt[i]);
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
