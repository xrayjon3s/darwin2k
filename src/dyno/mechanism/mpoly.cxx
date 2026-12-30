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
//   $Id: mpoly.cxx,v 1.11 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: mpoly.cxx,v $
//   Revision 1.11  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

//////////////////////////////////////////////////////////////////////
//
// int polyhedronFace::process(mpoly *MP)
//
//////////////////////////////////////////////////////////////////////
int polyhedronFace::process(mpoly *MP) {
  int i;
  mp = MP;

  // compute plane equation
  triple v1 = mp->pts[indices[2]] - mp->pts[indices[1]];
  triple v2 = mp->pts[indices[0]] - mp->pts[indices[1]];
  n = v1 ^ v2;
  for (i = 0; abs(n) < 1e-9 && i < isize(indices) - 2; i++) {
    v1 = mp->pts[indices[i + 2]] - mp->pts[indices[i + 1]];
    v2 = mp->pts[indices[i]] - mp->pts[indices[i + 1]];
    n = v1 ^ v2;
  }
  if (i >= isize(indices) - 2) {
#if 0
    logWarning("polyhedronFace::process");
    logPrintf("  surface normal has 0 length.\n");
#endif
    n = triple(0, 0, 1);
    return 1;
  }
  n.normalize();
  d = mp->pts[indices[0]] * n;

  if (fabs(n(2)) > 1e-3) {
    zinv = 1.0 / n(2);
  } else {
    zinv = -1.0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int polyhedronFace::computeIntersection(const double x, const double y,
//					   double *z)
//
//////////////////////////////////////////////////////////////////////
int polyhedronFace::computeIntersection(const double x, const double y,
                                        double *z) {
  int i;
  double t1, t2, sum;

  // determine if (x, y) lies within the polygon, projected on the x-y
  // plane

  t1 = atan2(mp->pts[indices[0]](1) - y, mp->pts[indices[0]](0) - x);
  sum = 0;
  for (i = 1; i < isize(indices); i++) {
    t2 = atan2(mp->pts[indices[i]](1) - y, mp->pts[indices[i]](0) - x);

    sum += t1 - t2;
    if (t1 - t2 > M_PI) {
      sum -= 2 * M_PI;
    } else if (t1 - t2 < -M_PI) {
      sum += 2 * M_PI;
    }
    t1 = t2;
  }

  t2 = atan2(mp->pts[indices[0]](1) - y, mp->pts[indices[0]](0) - x);
  sum += t1 - t2;

  if (t1 - t2 > M_PI) {
    sum -= 2 * M_PI;
  } else if (t1 - t2 < -M_PI) {
    sum += 2 * M_PI;
  }

  if (fabs(sum) < 0.001) {
    // not in face
    return 0;
  }

  if (zinv >= 0) {
    // reasonably well-conditioned; compute actual intersection
    *z = (d - x * n(0) - y * n(1)) * zinv;
  } else {
    // can't reliably find intersection; just return z coord of closest pt
    double minDist = 1e100;

    for (int i = 1; i < isize(indices); i++) {
      triple &tempPt = mp->pts[indices[i]];
      double dist = sq(tempPt(0) - x) + sq(tempPt(1) - y);
      if (dist < minDist) {
        minDist = dist;
        *z = tempPt(2);
      }
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// mpoly::mpoly(const mpoly &other)
//
//////////////////////////////////////////////////////////////////////
mpoly::mpoly(const mpoly &other)
    : pts(other.pts),
      faces(other.faces),
      density(other.density),
      p(other.p),
      processed(0) {
  // process() sets it
  for (polyhedronFace &f : faces) f.mp = NULL;
}

//////////////////////////////////////////////////////////////////////
//
// int mpoly::process(void)
//
//////////////////////////////////////////////////////////////////////
int mpoly::process(void) {
  int i;

  if (processed) return 0;
  processed = 1;
  if (pts.empty()) return 0;

  for (i = 0; i < isize(faces); i++) {
    faces[i].process(this);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void mpoly::transform(const tmatrix &m)
//
//////////////////////////////////////////////////////////////////////
void mpoly::transform(const tmatrix &m) {
  int i;
  quaternion q(m);

  for (i = 0; i < isize(pts); i++) {
    pts[i] = m * pts[i];
  }

  for (i = 0; i < isize(faces); i++) {
    polyhedronFace *f = &faces[i];
    if (processed) {
      // already computed normals; need to modify them
      f->n = q * f->n * ~q;
    }
    for (triple &normal : f->narr) normal = q * normal * ~q;
  }
}

//////////////////////////////////////////////////////////////////////
//
// void mpoly::setAppearance(void *app)
//
//////////////////////////////////////////////////////////////////////
void mpoly::setAppearance(void *app) {
  int i;

  for (i = 0; i < isize(faces); i++) {
    faces[i].appearance = app;
  }
}

//////////////////////////////////////////////////////////////////////
//
// void mpoly::setColor(const float *Color)
//
//////////////////////////////////////////////////////////////////////
void mpoly::setColor(const float *Color) {
  int i;

  for (i = 0; i < isize(faces); i++) {
    faces[i].setColor(Color);
  }
}
