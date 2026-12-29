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
//   $Id: intersect.cxx,v 1.5 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: intersect.cxx,v $
//   Revision 1.5  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <dynoLocal.h>
#pragma hdrstop

#include <intersect.h>

#define USE_CHECKS 0
#define DEBUG_OUTPUT 0

DEFINE_ALLOCATION_LIST(iTri);
DEFINE_ALLOCATION_LIST(intersection);

const double coplanarThresh = 0.99985;  // = cos(1 degree)
const double pointDistThresh = 1e-4;

//////////////////////////////////////////////////////////////////////
// triangle member functions
//////////////////////////////////////////////////////////////////////

void iTri::computeWorldCoords(const matrix &r, const triple &t) {
  pt[0] = r * bpt[0] + t;
  pt[1] = r * bpt[1] + t;
  pt[2] = r * bpt[2] + t;
  computeEquation();
  makeEdges();
}

void iTri::transformWorldCoords(const matrix &r, const triple &t) {
  pt[0] = r * pt[0] + t;
  pt[1] = r * pt[1] + t;
  pt[2] = r * pt[2] + t;
}

void iTri::makeEdges(void) {
  e[0].set(pt[0], pt[1], this, 0);
  e[1].set(pt[1], pt[2], this, 1);
  e[2].set(pt[2], pt[0], this, 2);
}

int iTri::projectPoints(int Axis) {
  axis = Axis;
  if (axis == -1) {
    double max = fabs(n(2));
    double temp;
    axis = 2;

    temp = fabs(n(1));
    if (temp > max) {
      axis = 1;
      max = temp;
    }
    if (fabs(n(0)) > max) axis = 0;
  }
  switch (axis) {
    case 0:
      // project onto y-z plane
      bcopy(pt[0].v + 1, pp[0], 2 * sizeof(double));
      bcopy(pt[1].v + 1, pp[1], 2 * sizeof(double));
      bcopy(pt[2].v + 1, pp[2], 2 * sizeof(double));
      break;
    case 1:
      // project onto x-z plane
      pp[0][0] = pt[0](0);
      pp[0][1] = pt[0](2);
      pp[1][0] = pt[1](0);
      pp[1][1] = pt[1](2);
      pp[2][0] = pt[2](0);
      pp[2][1] = pt[2](2);
      break;
    case 2:
      // project onto x-y plane
      bcopy(pt[0].v, pp[0], 2 * sizeof(double));
      bcopy(pt[1].v, pp[1], 2 * sizeof(double));
      bcopy(pt[2].v, pp[2], 2 * sizeof(double));
      break;
  }

  // copy projected points
  bcopy(pp[0], e[0].pp[0], 2 * sizeof(double));
  bcopy(pp[1], e[1].pp[0], 2 * sizeof(double));
  bcopy(pp[2], e[2].pp[0], 2 * sizeof(double));

  bcopy(pp[0], e[2].pp[1], 2 * sizeof(double));
  bcopy(pp[1], e[0].pp[1], 2 * sizeof(double));
  bcopy(pp[2], e[1].pp[1], 2 * sizeof(double));
  return axis;
}

//////////////////////////////////////////////////////////////////////
// int isInside(double pt[2], iTri *t)
//   returns 1 if pt is inside t (using t's projected points)
//////////////////////////////////////////////////////////////////////
int iTri::isInside(double p[2]) {
  int i;
  double t1, t2, sum;

  t1 = atan2(pp[0][1] - p[1], pp[0][0] - p[0]);
  sum = 0;
  for (i = 1; i < 3; i++) {
    t2 = atan2(pp[i][1] - p[1], pp[i][0] - p[0]);

    sum += t1 - t2;
    if (t1 - t2 > M_PI) {
      sum -= 2 * M_PI;
    } else if (t1 - t2 < -M_PI) {
      sum += 2 * M_PI;
    }
    t1 = t2;
  }

  t2 = atan2(pp[0][1] - p[1], pp[0][0] - p[0]);
  sum += t1 - t2;

  if (t1 - t2 > M_PI) {
    sum -= 2 * M_PI;
  } else if (t1 - t2 < -M_PI) {
    sum += 2 * M_PI;
  }

  if (fabs(sum) < 0.05) return 0;
  return 1;
}

int iTri::isInside(const triple &p) {
  double p2[2];
  switch (axis) {
    case 0:
      // project onto y-z plane
      bcopy(p.v + 1, p2, 2 * sizeof(double));
      break;
    case 1:
      // project onto x-z plane
      p2[0] = p(0);
      p2[1] = p(2);
      break;
    case 2:
      // project onto x-y plane
      bcopy(p.v, p2, 2 * sizeof(double));
      break;
  }

  return isInside(p2);
}

//////////////////////////////////////////////////////////////////////
// cdObjectIntersection
//////////////////////////////////////////////////////////////////////
cdObjectIntersection::~cdObjectIntersection(void) {
  int i, j;

  for (i = 0; i < isize(triIntersections); i++) {
    std::vector<intersection *> *ilist = triIntersections[i];
    for (j = 0; j < isize(*ilist); j++) {
      intersection *is = (*ilist)[j];
      delete is;
    }
    delete ilist;
  }
}

//////////////////////////////////////////////////////////////////////
// other public functions
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// std::vector<intersection *> *computeTriangleIntersection(iTri *t1, iTri *t2)
//   computes the intersection points (as triples) between t1 and t2 and
//   returns then in a vector.
//
// when the triangles are coplanar, there will be between 3 and 6
// intersections returned, each with e1 and e2 set.  when the triangles
// are not coplanar, then a list of two intersections will be returned,
// with the 'order' field indicating which triangle 't' is from.
//////////////////////////////////////////////////////////////////////
std::vector<intersection *> *computeTriangleIntersection(iTri *t1, iTri *t2) {
  int i, j;
  std::vector<intersection *> *ilist = new std::vector<intersection *>;

  if (fabs(t1->n * t2->n) >= coplanarThresh) {
    ////////////////////////////////////
    // triangles are coplanar
    ////////////////////////////////////

    int pdir;

    pdir = t1->projectPoints();
    t2->projectPoints(pdir);

    int inside = t2->isInside(t1->pp[0]);

    edge *last, *current;
    double d = 1.0;

    last = &t1->e[2];

    std::vector<intersection *> edgeList;
    for (i = 0; i < 3 && isize(*ilist) < 6; i++, last = current) {
      // get the current edge
      current = &t1->e[i];
      edgeList.clear();

      // if we're inside, then add an intersection between last and current
      if (inside) {
        intersection *is =
            new intersection(t1->pt[i], t1->pp[i], last, current, d, t1, t2);
#if DEBUG_OUTPUT
        if (intersectVerboseLevel >= SO_DEBUG) {
          logPrintf("point %d is inside t2: %g %g %g\n", i, t1->pt[i](0),
                    t1->pt[i](1), t1->pt[i](2));
        }
#endif
        ilist->push_back(is);
        last->i2 = is;
        current->i1 = is;
      }

      // compute any intersections between the current edge and t2's edges
      for (j = 0; j < 3 && isize(*ilist) < 6; j++) {
        edge *e2 = &t2->e[j];
        intersection *is = computeEdgeIntersection(current, e2, t1, t2);

        if (is) {
          inside = 1 - inside;
          edgeList.push_back(is);
          if (isize(edgeList) == 2) break;
        }
      }

      if (isize(edgeList) == 1) {
        // only one intersection
        intersection *is = edgeList[0];
        if (inside) {
          is->e1 = is->e2;
          is->e2 = current;
          current->i1 = is;
          is->e1->i2 = is;
        } else {
          current->i2 = is;
          is->e2->i1 = is;
        }
        ilist->push_back(is);
#if USE_CHECKS
        if (is->e1->i2 != is) {
          logPrintf("bad i2 [1]: is = %p e1 = %d,%d e1->i2 = %p\n", is,
                    is->e1->t->id, is->e1->id, is->e1->i2);
          logPrintf("inside: %d  i: %d  j: %d\n", inside, i, j);
        }
        if (is->e2->i1 != is) {
          logPrintf("bad i1 [1]: is = %p e2 = %d,%d e2->i1 = %p\n", is,
                    is->e2->t->id, is->e2->id, is->e2->i1);
          logPrintf("inside: %d  i: %d  j: %d\n", inside, i, j);
        }
#endif
      } else if (isize(edgeList) == 2) {
        intersection *is1 = edgeList[0];
        intersection *is2 = edgeList[1];
        if (is1->d > is2->d) {
          intersection *temp = is1;
          is1 = is2;
          is2 = temp;
        }
        // now, is1 is the first intersection along current edge
        // and is2 is the second.
        // first, swap e1 and e2 of is1, since e1 should be the incoming
        // edge
        edge *etemp = is1->e1;
        is1->e1 = is1->e2;
        is1->e2 = etemp;

        // now fix the intersection pointers for the edges
        current->i1 = is1;
        current->i2 = is2;
        is1->e1->i2 = is1;
        is2->e2->i1 = is2;
#if USE_CHECKS
        if (is1->e1->i2 != is1) {
          logPrintf("bad i2 [2]: is1 = %p e1 = %d,%d e1->i2 = %p\n", is1,
                    is1->e1->t->id, is1->e1->id, is1->e1->i2);
        }
        if (is1->e2->i1 != is1) {
          logPrintf("bad i1 [2]: is1 = %p e2 = %d,%d e2->i1 = %p\n", is1,
                    is1->e2->t->id, is1->e2->id, is1->e2->i1);
        }
        if (is2->e1->i2 != is2) {
          logPrintf("bad i2 [3]: is2 = %p e1 = %d,%d e1->i2 = %p\n", is2,
                    is2->e1->t->id, is2->e1->id, is2->e1->i2);
        }
        if (is2->e2->i1 != is2) {
          logPrintf("bad i1 [3]: is2 = %p e2 = %d,%d e2->i1 = %p\n", is2,
                    is2->e2->t->id, is2->e2->id, is2->e2->i1);
        }
#endif

        ilist->push_back(is1);
        ilist->push_back(is2);
      }
    }
    if (isize(*ilist) < 6) {
      int insertedEdge = 0;
      // see which points of t2 are inside t1, and add appropriate edges
      for (i = 0; i < 3; i++) {
        if (t1->isInside(t2->pp[i])) {
          edge *e1 = (i == 0 ? &t2->e[2] : &t2->e[i - 1]);
          edge *e2 = &t2->e[i];
          intersection *is;
          if (e1->i1) {
            // assign e1->i2 = is, e2->i1 = is
            is = new intersection(t2->pt[i], t2->pp[i], e1, e2, 1.0, t1, t2);
#if DEBUG_OUTPUT
            if (intersectVerboseLevel >= SO_DEBUG) {
              logPrintf("adding intersection[1]: %d,%d -> %d,%d\n", t2->id,
                        e1->id, t2->id, e2->id);
            }
#endif
#if USE_CHECKS
            if (e1->i2)
              logPrintf("no free intersection pointer: %d %d\n", t2->id,
                        e1->id);
            if (e2->i1)
              logPrintf("e2 should have free prev i1: %d %d\n", t2->id, e2->id);
#endif
            e1->i2 = is;
            e2->i1 = is;
          } else {
            // assign e1->i1 = is, e2->i2 = is
            is = new intersection(t2->pt[i], t2->pp[i], e2, e1, 0.0, t1, t2);
#if DEBUG_OUTPUT
            if (intersectVerboseLevel >= SO_DEBUG) {
              logPrintf("adding intersection[2]: %d,%d -> %d,%d\n", t2->id,
                        e2->id, t2->id, e1->id);
            }
#endif
#if USE_CHECKS
            if (e2->i2)
              logPrintf("e2 should have free i2 pointer: %d %d\n", t2->id,
                        e2->id);
#endif
            e1->i1 = is;
            e2->i2 = is;
          }
#if USE_CHECKS
          if (is->e1->i2 != is) {
            logPrintf("bad i2 [4]: is = %p e1 = %d,%d e1->i2 = %p\n", is,
                      is->e1->t->id, is->e1->id, is->e1->i2);
          }
          if (is->e2->i1 != is) {
            logPrintf("bad i1 [4]: is = %p e2 = %d,%d e2->i1 = %p\n", is,
                      is->e2->t->id, is->e2->id, is->e2->i1);
          }
#endif
          ilist->push_back(is);
          insertedEdge = 1;
        }
      }

      if (insertedEdge) {
        // we've inserted some edges using the next pointers, and now we
        // must rebuild ilist in the proper order
        intersection *is = (*ilist)[0];
        int n = isize(*ilist);
        ilist->clear();
        for (i = 0; i < n && is; i++) {
          ilist->push_back(is);
          is = is->e2->i2;
        }
        if (!is) {
          logError("computeTriangleIntersection");
          logPrintf("intersections aren't closed\n");
          logPrintf("  n: %d\n");
        }
      }
    }
  } else {
    ////////////////////////////////////
    // triangles are not coplanar
    ////////////////////////////////////
    t1->projectPoints();
    t2->projectPoints();
    for (i = 0; i < 3 && isize(*ilist) < 2; i++) {
      intersection *is = computeFaceIntersection(&t1->e[i], t2, t1, t2);
      if (is) {
        is->order = 1;  // is->t is t2, e1 is from t1
        if (isize(*ilist) == 1) {
          intersection *is2 = (*ilist)[0];
          if (abs(is2->pt - is->pt) >= pointDistThresh)
            ilist->push_back(is);
          else
            delete is;
        } else
          ilist->push_back(is);
      }
    }
    for (i = 0; i < 3 && isize(*ilist) < 2; i++) {
      intersection *is = computeFaceIntersection(&t2->e[i], t1, t1, t2);
      if (is) {
        is->order = 0;  // is->t is t1, e1 is from t2
        if (isize(*ilist) == 1) {
          intersection *is2 = (*ilist)[0];
          if (abs(is2->pt - is->pt) >= pointDistThresh)
            ilist->push_back(is);
          else
            delete is;
        } else
          ilist->push_back(is);
      }
    }
    if (isize(*ilist) > 0) {
      intersection *is1 = (*ilist)[0];
      intersection *is2 = NULL;
      for (i = 1; i < isize(*ilist); i++, is1 = is2) {
        is2 = (*ilist)[i];
        is1->next = is2;
        is2->prev = is1;
      }
    }
  }

  if (isize(*ilist) == 0) {
    if (intersectVerboseLevel >= SO_WARNINGS) {
      logWarning("computeTriangleIntersections");
      logPrintf("  no intersections found for triangles %d and %d\n", t1->id,
                t2->id);
      delete ilist;

      std::vector<iTri *> tempList;
      tempList.push_back(t1);
      tempList.push_back(t2);
      if (patchWriteFiles > 1) {
        writeIntersections(NULL, NULL, &tempList, 1, NULL);
      }

      return NULL;
    }
    delete ilist;
    ilist = NULL;
  }
  return ilist;
}

//////////////////////////////////////////////////////////////////////
// int computeEdgeIntersection(edge2 *e1, edge2 *e2, double pt[2])
//   computes the intersection (if any) between edges e1 and e2,
//   and stores in pt. returns 1 if there is an intersection in the
//   interior of both edges, 0 otherwise
//////////////////////////////////////////////////////////////////////
intersection *computeEdgeIntersection(edge *e1, edge *e2, iTri *t1, iTri *t2) {
  double a, b, c, d, s, t, e, f, det;

  a = e1->pp[0][0] - e1->pp[1][0];
  b = e2->pp[1][0] - e2->pp[0][0];
  c = e1->pp[0][1] - e1->pp[1][1];
  d = e2->pp[1][1] - e2->pp[0][1];
  e = e2->pp[1][0] - e1->pp[1][0];
  f = e2->pp[1][1] - e1->pp[1][1];

  det = a * d - b * c;
  if (fabs(det) < 1e-8) {
    return 0;
  }
  det = 1 / det;
  s = det * (d * e - b * f);
  t = det * (-c * e + a * f);

  // was:
  // pp[0] = e1->pp[0][0]*s + e1->pp[1][0]*(1-s);
  // pp[1] = e1->pp[0][1]*s + e1->pp[1][1]*(1-s);

  if (s < 0 || s >= 1 || t < 0 || t >= 1.0) return NULL;  // no intersection

  double pp[2];
  pp[0] = e1->pp[1][0] + a * s;
  pp[1] = e1->pp[1][1] + c * s;

  return new intersection(e1->pt[0] + e1->dir * (1 - s), pp, e1, e2, 1 - s, t1,
                          t2);
}

intersection *computeFaceIntersection(edge *e, iTri *t, iTri *t1, iTri *t2) {
  double s;
  double denom = (t->n * e->dir);

  if (fabs(denom) > abs(e->dir) * 1e-6) {
    // edge is not parallel to t
    s = (t->d - t->n * e->pt[0]) / denom;
    if (s < 0 || s >= 1.0) return NULL;  // no intersection

    triple ipt = e->pt[0] + e->dir * s;

    if (t->isInside(ipt)) {
      return new intersection(ipt, e, t, s, t1, t2);
    }
    return NULL;
  }

  // edge lies on same plane as t; ignore this case
  return NULL;
}

//////////////////////////////////////////////////////////////////////
// misc stuff
//////////////////////////////////////////////////////////////////////
static void writeInventorHeader(FILE *outfile) {
  fprintf(outfile, "#Inventor V2.1 ascii\n");
  fprintf(outfile, "  DrawStyle {\n");
  fprintf(outfile, "    pointSize 4\n");
  fprintf(outfile, "  }\n");
}

static void writeInventorTriangle(FILE *outfile, iTri *t) {
  fprintf(outfile, "Separator {\n");
  fprintf(outfile, "  Coordinate3 {\n");
  fprintf(outfile, "    point [\n");
  fprintf(outfile, "%f %f %f,\n", t->pt[0](0), t->pt[0](1), t->pt[0](2));
  fprintf(outfile, "%f %f %f,\n", t->pt[1](0), t->pt[1](1), t->pt[1](2));
  fprintf(outfile, "%f %f %f,\n", t->pt[1](0), t->pt[1](1), t->pt[1](2));
  fprintf(outfile, "%f %f %f,\n", t->pt[2](0), t->pt[2](1), t->pt[2](2));
  fprintf(outfile, "%f %f %f,\n", t->pt[2](0), t->pt[2](1), t->pt[2](2));
  fprintf(outfile, "%f %f %f]\n", t->pt[0](0), t->pt[0](1), t->pt[0](2));
  fprintf(outfile, "  }\n");
  fprintf(outfile, "  LineSet {\n");
  fprintf(outfile, "    startIndex 0\n");
  fprintf(outfile, "    numVertices 6\n");
  fprintf(outfile, "  }\n");
  fprintf(outfile, "}\n");
}

static void writeInventorTrailer(FILE *outfile) {}

int writeIntersections(FILE *outfile, std::vector<intersection *> *ilist,
                       std::vector<iTri *> *triangles, int includeHeader,
                       std::vector<std::vector<intersection *> *> *triIlist) {
  int myFile = 0;
  char str[200];
  static int fileIdx = 0;

  if (!outfile) {
    sprintf(str, "tint%d.iv", fileIdx++);
    outfile = fopen(str, "w");
    logPrintf("writing intersection file: %s\n", str);
    if (!outfile) {
      logError("writeIntersections");
      logPrintf("couldn't open %s for output.\n", str);
      return 0;
    }
    myFile = 1;
  }
  if (includeHeader) writeInventorHeader(outfile);
  if (ilist) {
    fprintf(outfile, "Separator {\n");
    fprintf(outfile, "  Coordinate3 {\n");
    fprintf(outfile, "    point [\n");
    for (int i = 0; i < isize(*ilist); i++) {
      intersection *is = (*ilist)[i];
      fprintf(outfile, "%f %f %f%c\n", is->pt(0), is->pt(1), is->pt(2),
              i == isize(*ilist) - 1 ? ']' : ',');
    }
    fprintf(outfile, "  }\n");
    fprintf(outfile, "  PointSet {}\n");
    fprintf(outfile, "}\n");
  }
  if (triangles) {
    for (int i = 0; i < isize(*triangles); i++) {
      iTri *it = (*triangles)[i];
      writeInventorTriangle(outfile, it);
    }
  }
  if (triIlist) {
    std::unordered_set<iTri *> triHash;
    for (int j = 0; j < isize(*triIlist); j++) {
      std::vector<intersection *> *ilist = (*triIlist)[j];
      for (int k = 0; k < isize(*ilist); k++) {
        intersection *is = (*ilist)[k];

        if (triHash.insert(is->e1->t).second) {
          writeInventorTriangle(outfile, is->e1->t);
        }
        if (is->e2) {
          if (triHash.insert(is->e2->t).second) {
            writeInventorTriangle(outfile, is->e2->t);
          }
        } else if (is->t) {
          if (triHash.insert(is->t).second) {
            writeInventorTriangle(outfile, is->t);
          }
        }
      }
    }
  }
  if (includeHeader) writeInventorTrailer(outfile);
  if (myFile) fclose(outfile);
  return 1;
}
