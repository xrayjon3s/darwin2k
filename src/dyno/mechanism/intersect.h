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
//   $Id: intersect.h,v 1.5 2003/02/12 01:44:07 xrayjones Exp $
//
// Change history:
//   $Log: intersect.h,v $
//   Revision 1.5  2003/02/12 01:44:07  xrayjones
//   Added dependent include files
//
//   Revision 1.4  2001/12/13 21:45:26  xrayjones
//   Fixing bugs found by Insure
//
//   Revision 1.3  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCintersect_h
#define INCintersect_h

#ifdef D2K_INTERNAL
#include <matrix.h>
#include <containers.h>
#else
#include <darwin2k/matrix.h>
#include <darwin2k/containers.h>
#endif

// classes defined in this file
class edge;
class intersection;
class iTri;
class cdObject;

// public functions
typedef std::vector<std::unique_ptr<intersection>> intersectionList;
intersectionList computeTriangleIntersection(iTri *t1, iTri *t2);
std::unique_ptr<intersection> computeEdgeIntersection(edge *e1, edge *e2,
                                                      iTri *T1, iTri *T2);
std::unique_ptr<intersection> computeFaceIntersection(edge *e, iTri *t,
                                                      iTri *T1, iTri *T2);
// any argument can be NULL; writes to "tint.iv" if outfile is NULL
int writeIntersections(FILE *outfile, std::vector<iTri *> *triangles,
                       int includeHeader,
                       const std::vector<intersectionList> *triIlist);

// cdObjectIntersection - records all triangle intersections between
// two cdObjects
class cdObjectIntersection {
 public:
  cdObject *o1, *o2;
  // the intersections of each pair of triangles
  std::vector<intersectionList> triIntersections;

  inline cdObjectIntersection(cdObject *O1 = NULL, cdObject *O2 = NULL) {
    o1 = O1;
    o2 = O2;
  }
};

class edge {
 public:
  triple pt[2];
  triple dir;       // pt[1]-pt[0]
  double pp[2][2];  // 2D projections of pt[]
  intersection *i1, *i2;
  iTri *t;
  int id;

  inline edge(void) { i1 = i2 = 0; }

  inline edge(const triple &pt1, const triple &pt2, iTri *T, int ID) {
    set(pt1, pt2, T, ID);
  }

  inline edge(const triple &pt1, const triple &pt2, double p1[2], double p2[2],
              iTri *T, int ID) {
    set(pt1, pt2, p1, p2, T, ID);
  }

  inline void set(const triple &pt1, const triple &pt2, iTri *T, int ID) {
    pt[0] = pt1;
    pt[1] = pt2;
    t = T;
    dir = pt2 - pt1;
    id = ID;
    i1 = i2 = 0;
  }

  inline void set(const triple &pt1, const triple &pt2, double p1[2],
                  double p2[2], iTri *T, int ID) {
    t = T;
    id = ID;
    pt[0] = pt1;
    pt[1] = pt2;
    dir = pt2 - pt1;
    pp[0][0] = p1[0];
    pp[0][1] = p1[1];
    pp[1][0] = p2[0];
    pp[1][0] = p2[1];
    i1 = i2 = 0;
  }
  inline void transformWorldCoords(const matrix3 &r, const triple &T) {
    dir = r * dir;
    pt[0] = r * pt[0] + T;
    pt[1] = r * pt[1] + T;
  }
  inline void transformWorldCoords(const tmatrix &T) {
    pt[0] = T * pt[0];
    pt[1] = T * pt[1];
    dir = pt[1] - pt[0];
  }
};

class iTri {
 public:
  int id;           // unique id; matches that given to RAPID tris
  triple bpt[3];    // body coordinates
  triple pt[3];     // stored ccw
  double pp[3][2];  // axis-parallel projection
  triple n;         // normal, computed from pts
  double d;         // distance from origin s.t. nTp - d = 0 for plane
  edge e[3];
  cdObject *cdo;
  int axis;                // axis of projection
  unsigned long pose = 0;  // cdObject::poseCount of the world coordinates

  inline ~iTri(void) {}

  // p1-p3 should be supplied in ccw order
  inline iTri(const triple &p1, const triple &p2, const triple &p3) {
    bpt[0] = p1;
    bpt[1] = p2;
    bpt[2] = p3;
    bcopy(bpt, pt, 3 * sizeof(triple));
    computeEquation();
    makeEdges();
  }
  void computeWorldCoords(const matrix3 &r, const triple &t);

  /** Prepares for computing intersections. The world coordinates are only
   * computed again if poseCount changed since the last call. */
  void prepare(const matrix3 &r, const triple &t, unsigned long poseCount);
  inline void computeEquation(void) {
    n = (pt[1] - pt[0]) ^ (pt[2] - pt[1]);
    n.normalize();
    d = pt[0] * n;
  }
  int projectPoints(int axis = -1);
  int isInside(double p[2]);
  int isInside(const triple &pt);
  void makeEdges(void);
  inline int isOnPlane(triple &p) { return fabs(p * n - d) < 1e-4; }
  void transformWorldCoords(const matrix3 &r, const triple &t);
};

class intersection {
 public:
  triple pt;
  double p[2];
  edge *e1;
  edge *e2;    // if e1 intersects e2       (coplanar triangles)
  iTri *t;     // if e1 intersects t's face (non-coplanar triangles)
  double d;    // fraction of distance along e1 that the intersection occurs
  int region;  // region ID for merging into contact patches
  double a;    // angle of pt in wheel coords (for computing contact patches)
  triple nb1, nb2;  // normals of triangles (e1/e2 or e1/t), in tri's coords
  triple n1, n2;    // same, but transformed by transformWorldCoords
  iTri *t1, *t2;    // triangles (same order as in computeTriangleIntersections
  int order;        // 0 -> t is t1, e1 is from t2; n1 is from t2, n2 from t1
  //          // 1 -> t is t2, e1 is from t1; n1 is from t1, n2 from t2

  inline intersection(const triple &Pt, double *P, edge *E1, edge *E2, double D,
                      iTri *T1, iTri *T2) {
    pt = Pt;
    if (P) {
      p[0] = P[0];
      p[1] = P[1];
    }
    e1 = E1;
    e2 = E2;
    d = D;
    t = NULL;
    region = -1;
    t1 = T1;
    t2 = T2;
    n1 = nb1 = t1->n;
    n2 = nb2 = t2->n;
    order = -1;
  }

  inline intersection(const triple &Pt, edge *E, iTri *T, double D, iTri *T1,
                      iTri *T2) {
    pt = Pt;
    e1 = E;
    e2 = NULL;
    t = T;
    d = D;
    region = -1;
    t1 = T1;
    t2 = T2;
    n1 = nb1 = t1->n;
    n2 = nb2 = t2->n;
    order = -1;
  }
  inline void transformWorldCoords(const matrix3 &r, const triple &T) {
    pt = r * pt + T;
    n1 = r * nb1;
    n2 = r * nb2;
  }
};

#endif /* INCintersect_h */
