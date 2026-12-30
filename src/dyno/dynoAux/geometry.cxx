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
//   $Id: geometry.cxx,v 1.23 2002/05/21 22:02:32 underdog Exp $
//
// Change history:
//   $Log: geometry.cxx,v $
//   Revision 1.23  2002/05/21 22:02:32  underdog
//   (createDiscPart): fixed setting color of top facet
//
//   Revision 1.22  2002/02/12 17:22:53  xrayjones
//   Dyno demos
//
//   Revision 1.21  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <dynoGeometry.h>

#define DEFAULT(color) (color ? color : G_BLUE2)

int lowDetailTubeNumSides = 8;

const float *gcolorTab[] = {
    G_WHITE,   G_BLACK,   G_GREY1,   G_GREY2,   G_BLUE1,   G_BLUE2,
    G_GREEN1,  G_GREEN2,  G_YELLOW1, G_YELLOW2, G_PURPLE1, G_PURPLE2,
    G_ORANGE1, G_ORANGE2, G_RED1,    G_RED2,    G_DARKGREY};

static int blockInd[][4] = {{3, 2, 1, 0}, {4, 5, 6, 7}, {3, 7, 6, 2},
                            {0, 1, 5, 4}, {2, 6, 5, 1}, {7, 3, 0, 4}};

const int numElbowFaces = 15;
const int numElbowPoints = 24;
static int elbowInd[][10] = {{4, 0, 1, 2, 3},
                             {4, 0, 3, 4, 5},
                             {4, 1, 7, 6, 2},
                             {4, 8, 10, 11, 9},
                             {4, 10, 12, 13, 11},
                             {4, 12, 14, 15, 13},
                             {4, 14, 16, 17, 15},
                             {4, 16, 18, 19, 17},
                             {4, 18, 20, 21, 19},
                             {4, 6, 8, 9, 22},
                             {4, 7, 23, 21, 20},
                             {4, 2, 22, 4, 3},
                             {4, 0, 5, 23, 1},
                             {9, 6, 7, 20, 18, 16, 14, 12, 10, 8},
                             {9, 4, 9, 11, 13, 15, 17, 19, 21, 5}};

double adjustDensity(int nsides) {
  return M_PI / (nsides * sin(M_PI / nsides) * cos(M_PI / nsides));
}

double computeInnerRadius(int n, double outerRadius, double t) {
  return outerRadius - t / cos(M_PI / (2 * n));
}

double computeOuterRadius(int n, double innerRadius, double t) {
  return innerRadius + t / cos(M_PI / (2 * n));
}

void transformPolyCoords(mpoly *p, const triple &trans, const quaternion &q) {
  int i;
  matrix r(q);

  for (i = 0; i < p->npts; i++) {
    p->pts[i] = r * p->pts[i] + trans;
  }
  for (i = 0; i < p->nfaces; i++) {
    polyhedronFace *f = &p->faces[i];
    if (f->narr) {
      for (int k = 0; k < f->npts; k++) {
        f->narr[k] = r * f->narr[k];
      }
    }
  }
}

void transformPolyListCoords(std::vector<mpoly *> *l, const triple &trans,
                             const quaternion &q) {
  matrix r(q);
  int i;

  for (int j = 0; j < isize(*l); j++) {
    mpoly *p = (*l)[j];

    for (i = 0; i < p->npts; i++) {
      p->pts[i] = r * p->pts[i] + trans;
    }
    for (i = 0; i < p->nfaces; i++) {
      polyhedronFace *f = &p->faces[i];
      if (f->narr) {
        for (int k = 0; k < f->npts; k++) {
          f->narr[k] = r * f->narr[k];
        }
      }
    }
  }
}

void transformPartCoords(part *p, const triple &trans, const quaternion &q) {
  tmatrix t(q, trans);

  int i;
  for (i = 0; i < isize(*p->mpolyList); i++) {
    mpoly *poly = p->getMPoly(i);

    for (int j = 0; j < poly->npts; j++) {
      poly->pts[j] = t * poly->pts[j];
    }
  }

  if (p->bpolyList) {
    for (i = 0; i < isize(*p->bpolyList); i++) {
      mpoly *poly = p->getBPoly(i);

      for (int j = 0; j < poly->npts; j++) {
        poly->pts[j] = t * poly->pts[j];
      }
    }
  }

  if (p->dpolyList) {
    for (i = 0; i < isize(*p->dpolyList); i++) {
      mpoly *poly = p->getDPoly(i);

      for (int j = 0; j < poly->npts; j++) {
        poly->pts[j] = t * poly->pts[j];
      }
    }
  }

  for (i = 0; i < isize(*p->connectors); i++) {
    connector *c = (connector *)p->getConnector(i);
    c->frame = t * c->frame;
  }
}

mpoly *createBlock(const triple &dim, const triple &offset, double density,
                   const float *color) {
  mpoly *poly = new mpoly;
  polyhedronFace *f = new polyhedronFace[6];
  triple *vert = new triple[8];
  int i, j;

  poly->density = density;

  vert[0] = triple(0, 0, 0);
  vert[1] = triple(dim(0), 0, 0);
  vert[2] = triple(dim(0), dim(1), 0);
  vert[3] = triple(0, dim(1), 0);

  vert[4] = triple(0, 0, dim(2));
  vert[5] = triple(dim(0), 0, dim(2));
  vert[6] = triple(dim(0), dim(1), dim(2));
  vert[7] = triple(0, dim(1), dim(2));

  for (i = 0; i < 8; i++) {
    vert[i] += offset;
  }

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
  poly->setColor(DEFAULT(color));
  return poly;
}

part *createBlockPart(const triple &dim, double density, const float *color) {
  part *p = new part;
  connector *c;

  p->addMPoly(createBlock(dim, triple(0, 0, 0), density, DEFAULT(color)));

  // connector 0 is at top of block, pointing out (z = dim(2))
  c = new connector(p, 0);
  c->frame = tmatrix(0, 0, 0, dim(0) / 2.0, dim(1) / 2.0, dim(2));

  // connector 1 is at bottom of block, pointing out
  c = new connector(p, 1);
  c->frame = tmatrix(0, M_PI, 0, dim(0) / 2.0, dim(1) / 2.0, 0);

  return p;
}

// assumes points are ordered as in createBlock().  the returned
// mpoly's pts[] field points to pts
mpoly *makePrismFromPoints(triple *pts) {
  int i, j;
  mpoly *poly = new mpoly;
  polyhedronFace *f = new polyhedronFace[6];

  for (i = 0; i < 6; i++) {
    f[i].indices = new int[4];
    f[i].npts = 4;
    for (j = 0; j < 4; j++) {
      f[i].indices[j] = blockInd[i][j];
    }
  }

  poly->npts = 8;
  poly->nfaces = 6;
  poly->pts = pts;
  poly->faces = f;

  return poly;
}

part *createDiscPart(double radius, double thickness, double density,
                     int numFacets, const float *color1, const float *color2,
                     int includeBounding) {
  int i;
  double theta;

  mpoly *poly = new mpoly;
  triple *vert = new triple[numFacets * 2];
  polyhedronFace *f = new polyhedronFace[numFacets * 2 + 2];

  // create pts
  for (i = 0; i < numFacets; i++) {
    theta = i * 2.0 * M_PI / numFacets;
    vert[i] = triple(radius * cos(theta), radius * sin(theta), 0);
    vert[i + numFacets] =
        triple(radius * cos(theta), radius * sin(theta), thickness);
  }

  // create faces on edge of wheel
  for (i = 0; i < numFacets; i++) {
    f[i].indices = new int[4];
    f[i].npts = 4;
    f[i].indices[0] = i;
    f[i].indices[1] = (i + 1) % numFacets;
    f[i].indices[2] = ((i + 1) % numFacets) + numFacets;
    f[i].indices[3] = i + numFacets;

    theta = i * 2.0 * M_PI / numFacets;
    f[i].narr = new triple[4];
    f[i].narr[0] = triple(cos(theta), sin(theta), 0);
    f[i].narr[3] = triple(cos(theta), sin(theta), 0);
    theta = ((i + 1) % numFacets) * 2.0 * M_PI / numFacets;
    f[i].narr[1] = triple(cos(theta), sin(theta), 0);
    f[i].narr[2] = triple(cos(theta), sin(theta), 0);
    if (i & 1)
      f[i].setColor(color2);
    else
      f[i].setColor(color1);
  }

  // create round surfaces
  int idx1 = numFacets;
  int idx2 = numFacets + 1;

  f[idx1].indices = new int[numFacets];
  f[idx1].npts = numFacets;
  f[idx1].setColor(color1);

  f[idx2].indices = new int[numFacets];
  f[idx2].npts = numFacets;
  f[idx2].setColor(color2);

  for (i = 0; i < numFacets; i++) {
    f[idx1].indices[i] = numFacets - 1 - i;
    f[idx2].indices[i] = numFacets + i;
  }

  poly->npts = 2 * numFacets;
  poly->nfaces = numFacets + 2;
  poly->pts = vert;
  poly->faces = f;
  poly->density = density;

  part *wheel = new part;
  wheel->addMPoly(poly);

  ////////////////////////////////////////
  // do low detail stuff - no sides
  ////////////////////////////////////////
  if (includeBounding) {
    poly = new mpoly;
    vert = new triple[numFacets * 2];
    polyhedronFace *f = new polyhedronFace[numFacets * 2];

    // create pts
    for (i = 0; i < numFacets; i++) {
      theta = i * 2.0 * M_PI / numFacets;
      vert[i] = triple(radius * cos(theta), radius * sin(theta), 0);
      vert[i + numFacets] =
          triple(radius * cos(theta), radius * sin(theta), thickness);
    }

    // create faces on edge of wheel
    for (i = 0; i < numFacets; i++) {
      f[i].indices = new int[4];
      f[i].npts = 4;
      f[i].indices[0] = i;
      f[i].indices[1] = (i + 1) % numFacets;
      f[i].indices[2] = ((i + 1) % numFacets) + numFacets;
      f[i].indices[3] = (i % numFacets) + numFacets;
    }
    poly->npts = 2 * numFacets;
    poly->nfaces = numFacets;
    poly->pts = vert;
    poly->faces = f;
    poly->density = density;
    wheel->addBPoly(poly);
  }

  connector *c = new connector(wheel);
  c->frame = tmatrix(0, 0, 0, 0, 0, thickness);

  return wheel;
}

double computeSphereActualZ(double radius, int numRings, int numFacets) {
  return radius - radius * 0.5 / (numRings - 1);
}

mpoly *createSphere(double radius, double density, int numRings, int numFacets,
                    const float *color1, const float *color2, double &actualZ) {
  int i, j, k;
  double theta, phi, z, r2;

  mpoly *poly = new mpoly;
  triple *vert = new triple[numFacets * numRings];
  polyhedronFace *f = new polyhedronFace[numFacets * (numRings - 1) + 2];

  // create pts
  for (i = 0; i < numRings; i++) {
    z = radius - 2 * radius * i / (numRings - 1);
    if (i == 0) {
      z -= 0.5 * radius / (numRings - 1);
      actualZ = z;
    } else if (i == numRings - 1) {
      z += 0.5 * radius / (numRings - 1);
    }

    r2 = sqrt(radius * radius - z * z);

    for (j = 0; j < numFacets; j++) {
      theta = j * 2 * M_PI / numFacets;
      vert[i * numFacets + j] = triple(r2 * cos(theta), r2 * sin(theta), z);
    }
  }

  for (i = 0; i < numRings - 1; i++) {
    for (j = 0; j < numFacets; j++) {
      k = i * numFacets + j;
      f[k].indices = new int[4];
      f[k].npts = 4;
      f[k].indices[0] = i * numFacets + j;
      f[k].indices[1] = (i + 1) * numFacets + j;
      f[k].indices[2] = (i + 1) * numFacets + ((j + 1) % numFacets);
      f[k].indices[3] = i * numFacets + ((j + 1) % numFacets);
      f[k].narr = new triple[4];

      f[k].narr[0] = normalize(vert[f[k].indices[0]]);
      f[k].narr[1] = normalize(vert[f[k].indices[1]]);
      f[k].narr[2] = normalize(vert[f[k].indices[2]]);
      f[k].narr[3] = normalize(vert[f[k].indices[3]]);
      if (i == 0 || i == numRings - 2 || j % 2)
        f[k].setColor(DEFAULT(color1));
      else
        f[k].setColor(DEFAULT(color2));
    }
  }

  k = numFacets * (numRings - 1);
  f[k].npts = f[k + 1].npts = numFacets;
  f[k].narr = new triple[numFacets];
  f[k + 1].narr = new triple[numFacets];
  f[k].indices = new int[numFacets];
  f[k + 1].indices = new int[numFacets];
  f[k].setColor(DEFAULT(color1));
  f[k + 1].setColor(DEFAULT(color1));

  for (i = 0; i < numFacets; i++) {
    f[k].indices[i] = i;
    f[k + 1].indices[i] = (numFacets - 1 - i) + numFacets * (numRings - 1);
    f[k].narr[i] = normalize(vert[f[k].indices[i]]);
    f[k + 1].narr[i] = normalize(vert[f[k + 1].indices[i]]);
  }

  poly->npts = numFacets * numRings;
  poly->nfaces = numFacets * (numRings - 1) + 2;
  poly->pts = vert;
  poly->faces = f;
  poly->density = density;

  return poly;
}

part *createSpherePart(double radius, double density, int numRings,
                       int numFacets, double &actualZ, const float *color1,
                       const float *color2) {
  part *wheel = new part;
  mpoly *poly = createSphere(radius, density, numRings, numFacets, color1,
                             color2, actualZ);
  wheel->addMPoly(poly);

  connector *c = new connector(wheel);
  c->frame = tmatrix(0, 0, 0, 0, 0, actualZ);

  return wheel;
}

// connector 0 is at end of elbow, pointing out
// connector 1 is at center of round part
part *makeElbowHalf(double w, double h, double l, double density,
                    const float *color) {
  part *p = new part;
  mpoly *poly = new mpoly;
  polyhedronFace *f = new polyhedronFace[numElbowFaces];
  triple *vert = new triple[numElbowPoints];
  connector *c;
  int i, j, numFacePoints;
  int *faceInd;
  double theta, x, y;

  vert[0] = triple(0, 0, 0);
  vert[1] = triple(l, 0, 0);
  vert[2] = triple(l, w, 0);
  vert[3] = triple(0, w, 0);

  vert[4] = triple(0, w, -h);
  vert[5] = triple(0, 0, -h);
  vert[6] = triple(l, w, -h / 2.0);
  vert[7] = triple(l, 0, -h / 2.0);

  for (i = 0; i < 7; i++) {
    theta = i * M_PI / 6.0;
    x = l + w / 2.0 + sin(theta) * w / 2.0;
    y = w / 2.0 + cos(theta) * w / 2.0;
    vert[2 * i + 8] = triple(x, y, -h / 2.0);
    vert[2 * i + 9] = triple(x, y, -h);
  }

  vert[22] = triple(l, w, -h);
  vert[23] = triple(l, 0, -h);

  for (i = 0; i < numElbowFaces; i++) {
    faceInd = elbowInd[i];
    numFacePoints = faceInd[0];
    f[i].indices = new int[numFacePoints];
    f[i].npts = numFacePoints;
    for (j = 0; j < numFacePoints; j++) {
      f[i].indices[j] = faceInd[j + 1];
    }
  }

  poly->npts = numElbowPoints;
  poly->nfaces = numElbowFaces;
  poly->pts = vert;
  poly->faces = f;
  poly->density = density;
  poly->setColor(DEFAULT(color));

  // connector 0 is at end of elbow, pointing out
  c = new connector(p, 0);
  c->frame = tmatrix(0, -M_PI / 2.0, 0, 0, w / 2.0, -h / 2.0);

  // connector is 1 at center of rounded part
  c = new connector(p, 1);
  c->frame = tmatrix(0, 0, 0, l + w / 2.0, w / 2.0, -h / 2.0);

  p->addMPoly(poly);
  return p;
}

// part 0 is one half of the elbow (ELBOW_BASE)
// part 1 is the other half        (ELBOW_TIP)
//
// connector 0 is at the base of ELBOW_BASE
// connector 1 is at the tip of ELBOW_TIP
assembly *makeElbowJoint(synObject *owner, double w, double h, double l,
                         double density, const float *color1,
                         const float *color2) {
  assembly *as = new assembly;
  part *p1 = makeElbowHalf(w, h, l, density, color1);
  part *p2 = makeElbowHalf(w, h, l, density, color2);
  connector *c1 = p1->getConnector(1);
  connector *c2 = p2->getConnector(1);
  joint *jt;
  int error = 0;

  c2->rotate(tmatrix::y, M_PI);
  jt = new joint(c1, c2, 0, joint::REVOLUTE, error, owner);
  if (error) {
    logError("makeElbowJoint");
    logPrintf("  failed to make joint\n");
    return NULL;
  }
  jt->limits[0] = 1;
  jt->max(0) = M_PI / 2.0;
  jt->min(0) = -M_PI / 2.0;

  as->addPart(p1);
  as->addPart(p2);

  p1->name = ELBOW_BASE;
  p2->name = ELBOW_TIP;

  as->addConnector(p1->getConnector(0));
  as->addConnector(p2->getConnector(0));

  as->root = p1;

  return as;
}

//////////////////////////////////////////////////////////////////////
//
// makeRegularHollowPrism() - makes polyhedrons for a hollow prism of specified
//   length, # sides, wall thickness, and radius.  the axis of the prism
//   is aligned with the z axis.  Returns a vector containing the prism's
//   polyhedrons.
//
//////////////////////////////////////////////////////////////////////

std::vector<mpoly *> *makeRegularHollowPrism(int n, double l, double r,
                                             double t, double density,
                                             const float *color,
                                             int computeNormals) {
  int i, j, k;
  std::vector<mpoly *> *p = new std::vector<mpoly *>;
  double theta;
  double xo1, yo1, xo2, yo2;
  double xi1, yi1, xi2, yi2;
  double ir;

  if (t >= r) {
    logWarning("makeRegularHollowPrism");
    logPrintf("  thickness > radius in makeRegularHollowPrism.\n");
    p->push_back(makeRegularPrism(n, l, r, density, color));
    return p;
  }
  ir = computeInnerRadius(n, r, t);

  xo1 = r;
  yo1 = 0;
  xi1 = ir;
  yi1 = 0;
  for (i = 0; i < n; i++) {
    theta = (i + 1) * 2 * M_PI / n;
    xo2 = r * cos(theta);
    yo2 = r * sin(theta);
    xi2 = ir * cos(theta);
    yi2 = ir * sin(theta);

    mpoly *side = new mpoly;
    side->density = density;
    p->push_back(side);

    polyhedronFace *f = new polyhedronFace[6];
    triple *vert = new triple[8];

    side->npts = 8;
    side->nfaces = 6;
    side->pts = vert;
    side->faces = f;
    side->setColor(color);

    vert[0] = triple(xi2, yi2, 0);
    vert[1] = triple(xi1, yi1, 0);
    vert[2] = triple(xo1, yo1, 0);
    vert[3] = triple(xo2, yo2, 0);

    vert[4] = triple(xi2, yi2, l);
    vert[5] = triple(xi1, yi1, l);
    vert[6] = triple(xo1, yo1, l);
    vert[7] = triple(xo2, yo2, l);

    for (j = 0; j < 6; j++) {
      f[j].indices = new int[4];
      f[j].npts = 4;
      for (k = 0; k < 4; k++) {
        f[j].indices[k] = blockInd[j][k];
      }
    }
    if (computeNormals) {
      f[2].narr = new triple[4];
      f[2].narr[0] = normalize(triple(xo2, yo2, 0));
      f[2].narr[2] = normalize(triple(xo1, yo1, 0));
      f[2].narr[1] = f[2].narr[0];
      f[2].narr[3] = f[2].narr[2];

      f[3].narr = new triple[4];
      f[3].narr[0] = -f[2].narr[0];
      f[3].narr[1] = -f[2].narr[3];
      f[3].narr[2] = -f[2].narr[2];
      f[3].narr[3] = -f[2].narr[1];
    }

    f[4].noDisplay = f[5].noDisplay = 1;

    xo1 = xo2;
    yo1 = yo2;
    xi1 = xi2;
    yi1 = yi2;
  }

  return p;
}

//////////////////////////////////////////////////////////////////////
//
// assumes that v points in the direction opposite the normal computed
// w/ the right hand rule
//
// NOTE: copies points in pts, rather than using them directly
//
//////////////////////////////////////////////////////////////////////
mpoly *extrudePolygon(int n, triple *pts, const triple &v, double density,
                      const float *color, int computeNormals) {
  int i;

  mpoly *poly = new mpoly;
  poly->density = density;

  triple *vert = new triple[2 * n];
  polyhedronFace *f = new polyhedronFace[n + 2];

  poly->npts = 2 * n;
  poly->nfaces = n + 2;
  poly->pts = vert;
  poly->faces = f;

  for (i = 0; i < n; i++) {
    vert[i] = pts[i];
    vert[i + n] = pts[i] + v;

    f[i].indices = new int[4];
    f[i].npts = 4;

    f[i].indices[0] = i;
    f[i].indices[1] = (i + 1) % n;
    f[i].indices[2] = n + ((i + 1) % n);
    f[i].indices[3] = n + i;
  }

  f[n].indices = new int[n];
  f[n + 1].indices = new int[n];
  f[n].npts = f[n + 1].npts = n;

  for (i = 0; i < n; i++) {
    f[n].indices[i] = n - i - 1;
    f[n + 1].indices[i] = n + i;
  }
  poly->setColor(color);

  return poly;
}

mpoly *makeRoundedRectangle(double r, double d, double t, double density,
                            const float *color) {
  triple pts[7];
  int i;

  for (i = 0; i < 5; i++) {
    double theta = (i / 4.0) * M_PI;
    pts[i] = triple(r * cos(theta), r * sin(theta), 0);
  }
  pts[5] = triple(-r, -d, 0);
  pts[6] = triple(r, -d, 0);

  mpoly *mp = extrudePolygon(7, pts, triple(0, 0, t), density, color, 0);

  for (i = 0; i < 5; i++) {
    polyhedronFace *f = &mp->faces[i];
    f->narr = new triple[4];
    double theta = i * M_PI / 4;
    f->narr[0] = f->narr[3] = triple(cos(theta), sin(theta), 0);
    theta = (i + 1) * M_PI / 4;
    f->narr[1] = f->narr[2] = triple(cos(theta), sin(theta), 0);
  }

  return mp;
}

// as makeRegularHollowPrism above, but solid.  (and only returns a
// single polyhedron, not a list)
mpoly *makeRegularPrism(int n, double l, double r, double density,
                        const float *color, int computeNormals,
                        int includeEnds) {
  int i;
  double theta, x, y;
  int np;

  np = n;
  if (includeEnds) np += 2;

  mpoly *poly = new mpoly;
  poly->density = density;

  triple *vert = new triple[2 * n];
  polyhedronFace *f = new polyhedronFace[np];

  poly->npts = 2 * n;
  poly->nfaces = np;
  poly->pts = vert;
  poly->faces = f;

  for (i = 0; i < n; i++) {
    theta = i * 2 * M_PI / n;
    x = r * cos(theta);
    y = r * sin(theta);

    vert[i] = triple(x, y, 0);
    vert[i + n] = triple(x, y, l);

    f[i].indices = new int[4];
    f[i].npts = 4;

    f[i].indices[0] = i;
    f[i].indices[1] = (i + 1) % n;
    f[i].indices[2] = n + ((i + 1) % n);
    f[i].indices[3] = n + i;

    if (computeNormals) {
      f[i].narr = new triple[4];
      f[i].narr[0] = f[i].narr[3] = triple(cos(theta), sin(theta), 0);
      f[i].narr[1] = f[i].narr[2] =
          triple(cos(theta + 2 * M_PI / n), sin(theta + 2 * M_PI / n), 0);
    }
  }

  if (includeEnds) {
    f[n].indices = new int[n];
    f[n + 1].indices = new int[n];
    f[n].npts = f[n + 1].npts = n;

    for (i = 0; i < n; i++) {
      f[n].indices[i] = n - i - 1;
      f[n + 1].indices[i] = n + i;
    }
  }
  if (color) poly->setColor(color);

  return poly;
}

// connectors: 0 is at origin of part
//             1 is at end of part
part *makeBoxBeam(double len, double iw, double ow, double ih, double oh,
                  double density, int addBounding, const float *color) {
  mpoly *top, *bottom, *left, *right;
  part *p;
  connector *c;

  top = createBlock(triple(ow, (oh - ih) / 2, len), triple(-ow / 2, ih / 2, 0),
                    density, DEFAULT(color));
  bottom = createBlock(triple(ow, (oh - ih) / 2, len),
                       triple(-ow / 2, -oh / 2, 0), density, DEFAULT(color));
  left = createBlock(triple((ow - iw) / 2, ih, len),
                     triple(-ow / 2, -ih / 2, 0), density, DEFAULT(color));
  right = createBlock(triple((ow - iw) / 2, ih, len),
                      triple(iw / 2, -ih / 2, 0), density, DEFAULT(color));

  p = new part;
  p->addMPoly(top);
  p->addMPoly(bottom);
  p->addMPoly(left);
  p->addMPoly(right);

  if (addBounding) {
    p->addBPoly(createBlock(triple(ow, oh, len), triple(-ow / 2, -oh / 2, 0),
                            density, DEFAULT(color)));
  }

  if (addDisplayPolys) {
    p->addDPoly(createBlock(triple(ow, oh, len), triple(-ow / 2, -oh / 2, 0),
                            density, DEFAULT(color)));
  }

  // connector at origin of part, aligned with part
  c = new connector(p, 0);
  c->frame = tmatrix::identity;

  c = new connector(p, 1);
  c->frame = tmatrix(tmatrix::translate, 0, 0, len);

  return p;
}

// part1 is the outer part  (BEAM_BASE)
// part2 is the inner part  (BEAM_TIP)
// free connectors:     0 - BEAM_BASE 0
//                      1 - BEAM_TIP 1
assembly *makeTelescopingBeam(synObject *owner, double l1, double l2, double ow,
                              double wt, double oh, double ht, double density,
                              const float *color1, const float *color2) {
  assembly *a;
  part *p1, *p2;
  connector *c1, *c2;
  joint *jt;
  int error = 0;

  // make outer beam
  p1 = makeBoxBeam(l1, ow - 2 * wt, ow, oh - 2 * ht, oh, density, 1, color1);

  // make inner beam
  p2 = makeBoxBeam(l2, ow - 4 * wt, ow - 2 * wt, oh - 4 * ht, oh - 2 * ht,
                   density, 1, color2);

  c1 = p1->getConnector(1);
  c2 = p2->getConnector(0);
  jt = new joint(c1, c2, 0, joint::PRISMATIC, error, owner);
  jt->limits[0] = 1;

  jt->min(0) = (l2 < l1) ? -l2 * 0.999 : -l1;
  jt->max(0) = 0;
  // logPrintf("prismatic limit: %f, %f\n", cn->min(0), cn->max(0));

  a = new assembly;
  a->addPart(p1);
  a->addPart(p2);

  p1->name = "BEAM_BASE";
  p2->name = "BEAM_TIP";

  p1->getConnector(0)->rotate(tmatrix::y, M_PI);

  a->connectors->push_back(p1->getConnector(0));
  a->connectors->push_back(p2->getConnector(1));

  a->root = p1;

  return a;
}

// part1 is the outer part  (BEAM_BASE)
// part2 is the inner part  (BEAM_TIP)
// free connectors:     0 - BEAM_BASE 0
//                      1 - BEAM_TIP 1
assembly *makeTelescopingBeam3(synObject *owner, double l1, double l2,
                               double l3, double ow, double wt, double oh,
                               double ht, double density, const float *color1,
                               const float *color2, const float *color3) {
  assembly *a;
  part *p1, *p2, *p3;
  connector *c1, *c2, *c3;
  joint *jt12, *jt23;
  int error = 0;

  // make outer beam
  p1 = makeBoxBeam(l1, ow - 2 * wt, ow, oh - 2 * ht, oh, density, 1, color1);

  // make middle beam
  p2 = makeBoxBeam(l2, ow - 4 * wt, ow - 2 * wt, oh - 4 * ht, oh - 2 * ht,
                   density, 1, color2);

  // make inner beam
  p3 = makeBoxBeam(l3, ow - 6 * wt, ow - 4 * wt, oh - 6 * ht, oh - 4 * wt,
                   density, 1, color3);

  c1 = p1->getConnector(1);
  c2 = p2->getConnector(0);
  jt12 = new joint(c1, c2, 0, joint::PRISMATIC, error, owner);

  c2 = p2->getConnector(1);
  c3 = p3->getConnector(0);
  jt23 = new joint(c2, c3, 1, joint::PRISMATIC, error, owner);

  jt12->limits[0] = 1;
  jt12->min(0) = (l2 < l1) ? -l2 * 0.999 : -l1;
  jt12->max(0) = 0;

  jt23->limits[0] = 1;
  jt23->min(0) = (l3 < l2) ? -l3 * 0.999 : -l2;
  jt23->max(0) = 0;

  a = new assembly;
  a->addPart(p1);
  a->addPart(p2);
  a->addPart(p3);

  p1->name = "BEAM_BASE";
  p2->name = "BEAM_MIDDLE";
  p3->name = "BEAM_TIP";

  p1->getConnector(0)->rotate(tmatrix::y, M_PI);

  a->connectors->push_back(p1->getConnector(0));
  a->connectors->push_back(p3->getConnector(1));

  a->root = p1;

  return a;
}

assembly *makeTelescopingTube(synObject *owner, double l1, double l2, double l3,
                              double outerRad, double t, int nsides,
                              int lowDetailNSides, double density,
                              const float *color1, const float *color2,
                              const float *color3) {
  assembly *a;
  part *p1, *p2, *p3;
  std::vector<mpoly *> *tubePolys;
  mpoly *lowDetailTube;
  connector *c, *c1, *c2, *c3;
  joint *jt12, *jt23;
  int error = 0;

  ////////////////////////////////////////
  // make outer beam
  ////////////////////////////////////////

  tubePolys = makeRegularHollowPrism(nsides, l1, outerRad, t, density,
                                     DEFAULT(color1), 1);

  p1 = new part;
  p1->addMPolyList(tubePolys);
  delete tubePolys;

  // add bounding polys
  lowDetailTube = makeRegularPrism(lowDetailNSides, l1, outerRad, density,
                                   DEFAULT(color1), 1);
  p1->addBPoly(lowDetailTube);

  if (addDisplayPolys) {
    // add display polys
    lowDetailTube = makeRegularPrism(lowDetailNSides, l1, outerRad, density,
                                     DEFAULT(color1), 1);
    p1->addDPoly(lowDetailTube);
  }

  c = new connector(p1, 0);
  c->frame = tmatrix::identity;

  c = new connector(p1, 1);
  c->frame = tmatrix(tmatrix::translate, 0, 0, l1);

  ////////////////////////////////////////
  // make middle beam
  ////////////////////////////////////////

  tubePolys = makeRegularHollowPrism(nsides, l2, outerRad - t, t, density,
                                     DEFAULT(color2), 1);
  p2 = new part;
  p2->addMPolyList(tubePolys);
  delete tubePolys;

  lowDetailTube = makeRegularPrism(lowDetailNSides, l2, outerRad - t, density,
                                   DEFAULT(color2), 1);
  p2->addBPoly(lowDetailTube);

  if (addDisplayPolys) {
    lowDetailTube = makeRegularPrism(lowDetailNSides, l2, outerRad - t, density,
                                     DEFAULT(color2), 1);
    p2->addDPoly(lowDetailTube);
  }

  c = new connector(p2, 0);
  c->frame = tmatrix::identity;

  c = new connector(p2, 1);
  c->frame = tmatrix(tmatrix::translate, 0, 0, l2);

  ////////////////////////////////////////
  // make inner beam
  ////////////////////////////////////////

  tubePolys = makeRegularHollowPrism(nsides, l3, outerRad - 2 * t, t, density,
                                     DEFAULT(color3), 1);

  p3 = new part;
  p3->addMPolyList(tubePolys);
  delete tubePolys;

  // add bounding poly
  lowDetailTube = makeRegularPrism(lowDetailNSides, l3, outerRad - 2 * t,
                                   density, DEFAULT(color3), 1);
  p3->addBPoly(lowDetailTube);

  if (addDisplayPolys) {
    // add display poly
    lowDetailTube = makeRegularPrism(lowDetailNSides, l3, outerRad - 2 * t,
                                     density, DEFAULT(color3), 1);
    p3->addDPoly(lowDetailTube);
  }

  c = new connector(p3, 0);
  c->frame = tmatrix::identity;

  c = new connector(p3, 1);
  c->frame = tmatrix(tmatrix::translate, 0, 0, l3);

  ////////////////////////////////////////
  // attach parts
  ////////////////////////////////////////

  c1 = p1->getConnector(1);
  c2 = p2->getConnector(0);
  jt12 = new joint(c1, c2, 0, joint::PRISMATIC, error, owner);

  c2 = p2->getConnector(1);
  c3 = p3->getConnector(0);
  jt23 = new joint(c2, c3, 1, joint::PRISMATIC, error, owner);

  jt12->limits[0] = 1;
  jt12->min(0) = (l2 < l1) ? -l2 * 0.999 : -l1;
  jt12->max(0) = 0;

  jt23->limits[0] = 1;
  jt23->min(0) = (l3 < l2) ? -l3 * 0.999 : -l2;
  jt23->max(0) = 0;

  a = new assembly;
  a->addPart(p1);
  a->addPart(p2);
  a->addPart(p3);

  p1->name = "BEAM_BASE";
  p2->name = "BEAM_MIDDLE";
  p3->name = "BEAM_TIP";

  p1->getConnector(0)->rotate(tmatrix::y, M_PI);

  a->connectors->push_back(p1->getConnector(0));
  a->connectors->push_back(p3->getConnector(1));

  a->root = p1;

  return a;
}

mpoly *readMPoly(FILE *fp, int process) {
  int i, j;
  double density;
  float color[3];
  int failed = 0;

  // read density
  if (fscanf(fp, "%lf", &density) != 1) {
    logError("readMPoly");
    logPrintf("  couldn't read density \n");
    return 0;
  }

  mpoly *p = new mpoly;
  p->density = density;

  if (fscanf(fp, "%f %f %f", color, color + 1, color + 2) != 3) {
    logError("readMPoly");
    logPrintf("  couldn't read color\n");
    logPrintf("  last value read: density = %f\n", density);
    delete p;
    return 0;
  }

  // create & read vertices
  if (fscanf(fp, "%d", &p->npts) != 1) {
    logError("readMPoly");
    logPrintf("  couldn't read number of vertices\n");
    logPrintf("  last value read: color = %f %f %f\n", color[0], color[1],
              color[2]);
    delete p;
    return 0;
  } else if (p->npts < 3) {
    logError("readMPoly");
    logPrintf("  too few vertices (%d) for polyhedron\n", p->npts);
    logPrintf("  last value read: color = %f %f %f\n", color[0], color[1],
              color[2]);
    delete p;
    return 0;
  }
  p->pts = new triple[p->npts];

  for (i = 0; i < p->npts; i++) {
    triple &t = p->pts[i];
    if (fscanf(fp, "%lf %lf %lf", &t(0), &t(1), &t(2)) != 3) {
      logError("readMPoly");
      logPrintf("  couldn't read vertex %d for polyhedronObstacle.\n", i);
      delete[] p->pts;
      delete p;
      return 0;
    }
  }

  // next, create & read faces
  if (fscanf(fp, "%d", &p->nfaces) != 1) {
    logError("readMPoly");
    logPrintf("  couldn't read number of faces\n");
    delete[] p->pts;
    delete p;
    return 0;
  } else if (p->nfaces < 1) {
    logError("readMPoly");
    logPrintf("  polyhedron must have >= 1 face\n");
    delete[] p->pts;
    delete p;
    return 0;
  }
  p->faces = new polyhedronFace[p->nfaces];

  for (i = 0; i < p->nfaces; i++) {
    polyhedronFace *f = &p->faces[i];
    if (fscanf(fp, "%d", &f->npts) != 1) {
      logError("readMPoly");
      logPrintf("  couldn't read number of vertices for face %d\n", i);
      delete[] p->pts;
      delete[] p->faces;
      delete p;
      return 0;
    } else if (f->npts < 3) {
      logError("readMPoly");
      logPrintf("  polyhedron face must have >= 3 points for face %d\n", i);
      delete[] p->pts;
      delete[] p->faces;
      delete p;
      return 0;
    }

    int failed = 0;

    // create & read indices
    f->indices = new int[f->npts];

    for (int j = 0; j < f->npts && !failed; j++) {
      failed = 0;

      if (fscanf(fp, "%d ", &f->indices[j]) != 1) {
        logError("readMPoly");
        logPrintf("  couldn't read index %d for face %d\n", j, i);
        failed = 1;
      }

      if (f->indices[j] < 0 || f->indices[j] >= p->npts) {
        logError("readMPoly");
        logPrintf("  bad index %d for face %d of payload.\n", j, i);
        logPrintf("     (%d, should be between 0 and %d, inclusive)\n",
                  f->indices[j], p->npts - 1);
        failed = 1;
      }
      if (failed) break;
    }

    if (failed) {
      delete p;
      return 0;
    }
  }

  if (!failed) {
    p->setColor(color);
    if (process) p->process();
  }

  return p;
}

std::vector<mpoly *> *readMPolyList(FILE *fp, int process) {
  int i;
  int np;
  std::vector<mpoly *> *p;

  if (fscanf(fp, "%d", &np) != 1) {
    logError("readMPolyList");
    logPrintf("  couldn't read number of mpolys\n");
    return NULL;
  }

  if (np > 0) p = new std::vector<mpoly *>;
  p = new std::vector<mpoly *>[1];

  for (i = 0; i < np; i++) {
    mpoly *mp = readMPoly(fp, process);
    if (!mp) {
      logError("readMPolyList");
      logPrintf("  couldn't read mpoly %d from file\n", i);
      for (i--; i >= 0; i--) {
        delete (*p)[i];
      }
      delete p;
      return NULL;
    }
    p->push_back(mp);
  }

  return p;
}

int connectAssemblies(assembly *as1, int cnId1, assembly *as2, int cnId2,
                      double twistDegrees, int useJoint) {
  int error = 0;

  if (cnId1 < 0 || cnId1 >= isize(*as1->connectors)) {
    logError("connectAssemblies");
    logPrintf("  bad connector id1 %d (should be 0..%d)\n", cnId1,
              isize(*as1->connectors) - 1);
    return 0;
  }
  if (cnId2 < 0 || cnId2 >= isize(*as2->connectors)) {
    logError("connectAssemblies");
    logPrintf("  bad connector id2 %d (should be 0..%d)\n", cnId2,
              isize(*as2->connectors) - 1);
    return 0;
  }

  connector *c1 = as1->getConnector(cnId1);
  connector *c2 = as2->getConnector(cnId2);

  c1->rotate(tmatrix::y, M_PI);
  c1->rotate(tmatrix::z, twistDegrees * M_PI / 180);

  if (useJoint) {
    new joint(c1, c2, 0, joint::REVOLUTE, error, NULL);
  } else {
    new connection(c1, c2, 0, error);
  }

  if (error) {
    logError("connectAssemblies");
    logPrintf("  failed to make connection\n");
    return 0;
  }

  as1->merge(as2);
  delete as2;
  removeValue(*as1->connectors, c2);
  removeValue(*as1->connectors, c1);

  return 1;
}

std::vector<mpoly *> *makeUbracket(double radius, double width,
                                   double clearance, double thickness,
                                   double density, const float *color) {
  mpoly *cap1 =
      makeRoundedRectangle(radius, clearance, thickness, density, color);
  mpoly *cap2 =
      makeRoundedRectangle(radius, clearance, thickness, density, color);
  mpoly *bracket =
      createBlock(triple(2 * radius, thickness, width),
                  triple(-radius, -clearance, -width / 2), density, color);
  std::vector<mpoly *> *polys = new std::vector<mpoly *>;
  polys->push_back(cap1);
  polys->push_back(cap2);
  polys->push_back(bracket);
  transformPolyCoords(cap1, triple(0, 0, width / 2), quaternion(0));
  transformPolyCoords(cap2, triple(0, 0, -thickness - width / 2),
                      quaternion(0));

  return polys;
}
