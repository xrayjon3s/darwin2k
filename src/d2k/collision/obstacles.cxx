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
//   $Id: obstacles.cxx,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: obstacles.cxx,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <synObject.h>
#include <obstacles.h>

DEFINE_CLASS_ID(planarObstacle);
DEFINE_CLASS_ID(obstacle3);
DEFINE_CLASS_ID(sphereObstacle);
DEFINE_CLASS_ID(polyhedronObstacle);

//////////////////////////////////////////////////////////////////////
//
// polyhedronObstacle functions
//
//////////////////////////////////////////////////////////////////////

polyhedronObstacle::polyhedronObstacle(mpoly *Poly, int FreePoly) {
  p = Poly;
  freePoly = FreePoly;
  computeHalfspaces();

  p->process();
}

polyhedronObstacle::~polyhedronObstacle(void) {
  if (freePoly && p) {
    delete p;
  }
  if (hs) delete[] hs;
}

int polyhedronObstacle::initFromFile(FILE *fp) {
  p = new mpoly;

  // first, create & read pts
  if (fscanf(fp, "%d", &p->npts) != 1) {
    logError("polyhedronObstacle::initFromFile");
    logPrintf("  Couldn't read number of pts for polyhderonObstacle\n");
    delete p;
    p = NULL;
    return 0;
  }
  p->pts = new triple[p->npts];

  int i;
  for (i = 0; i < p->npts; i++) {
    triple &t = p->pts[i];
    if (fscanf(fp, "%lf %lf %lf", &t(0), &t(1), &t(2)) != 3) {
      logError("polyhedronObstacle::initFromFile");
      logPrintf("  Couldn't read vertex %d\n", i);
      delete p->pts;
      delete p;
      p = NULL;
      return 0;
    }
  }

  // next, create & read faces
  if (fscanf(fp, "%d", &p->nfaces) != 1) {
    logError("polyhedronObstacle::initFromFile");
    logPrintf("  Couldn't read number of faces\n");
    delete p->pts;
    delete p;
    p = NULL;
    return 0;
  }
  p->faces = new polyhedronFace[p->nfaces];

  for (i = 0; i < p->nfaces; i++) {
    polyhedronFace *f = &p->faces[i];
    if (fscanf(fp, "%d", &f->npts) != 1) {
      logError("polyhedronObstacle::initFromFile");
      logPrintf("  couldn't read number of pts for face %d ", i);
      delete p->pts;
      delete p->faces;
      delete p;
      p = NULL;
      return 0;
    }

    int failed = 0;

    // create & read indices
    f->indices = new int[f->npts];

    for (int j = 0; j < f->npts && !failed; j++) {
      failed = 0;

      if (fscanf(fp, "%d ", &f->indices[j]) != 1) {
        logError("polyhedronObstacle::initFromFile");
        logPrintf("couldn't read index %d for face %d\n", j, i);
        failed = 1;
      }

      if (f->indices[j] < 0 || f->indices[j] >= p->npts) {
        logError("polyhedronObstacle::initFromFile");
        logPrintf("bad index %d for face %d.\n", j, i);
        logPrintf("     (%d, should be between 0 and %d, inclusive)\n",
                  f->indices[j], p->npts - 1);
        failed = 1;
      }
      if (failed) break;
    }

    if (failed) {
      for (int k = 0; k <= i; k++) {
        delete p->faces[k].indices;
      }
      delete p->faces;
      delete p->pts;
      delete p;
      p = NULL;
      return 0;
    }
  }

  computeHalfspaces();

  p->process();

  freePoly = 1;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void polyhedronObstacle::computeHalfspaces(void) - computes
//   a halfspace for each face of the polyhedron.  uses first 3
//   pts to compute plane equation; other vertices are ignored
//
//////////////////////////////////////////////////////////////////////
void polyhedronObstacle::computeHalfspaces(void) {
  int i;

  hs = new halfspace[p->nfaces];

  for (i = 0; i < p->nfaces; i++) {
    polyhedronFace *f = &p->faces[i];

    triple v1 = p->pts[f->indices[2]] - p->pts[f->indices[1]];
    triple v2 = p->pts[f->indices[0]] - p->pts[f->indices[1]];
    hs[i].n = normalize(v1 ^ v2);
    hs[i].d = p->pts[f->indices[0]] * hs[i].n;
  }
}

//////////////////////////////////////////////////////////////////////
//
//  int polyhedronObstacle::isInside(const triple &pt) - checks
//    to see if pt is inside the halfspace corresponding to each
//    face of the polyhedron
//
//////////////////////////////////////////////////////////////////////
int polyhedronObstacle::isInside(const triple &pt) {
  for (int i = 0; i < p->nfaces; i++) {
    if (!hs[i].isInside(pt)) return 0;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// sphereObstacle functions
//
//////////////////////////////////////////////////////////////////////

int sphereObstacle::initFromFile(FILE *fp) {
  if (fscanf(fp, "%lf %lf %lf", &c(0), &c(1), &c(2)) != 3) {
    logPrintf("couldn't read center for sphereObstacle.\n");
    return 0;
  }

  if (fscanf(fp, "%lf", &r) != 1) {
    logPrintf("couldn't read radius for sphereObstacle.\n");
    return 0;
  }

  return 1;
}
