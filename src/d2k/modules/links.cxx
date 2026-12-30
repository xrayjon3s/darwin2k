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
//   $Id: links.cxx,v 1.22 2003/07/08 05:54:02 xrayjones Exp $
//
// Change history:
//   $Log: links.cxx,v $
//   Revision 1.22  2003/07/08 05:54:02  xrayjones
//   foo
//
//   Revision 1.21  2002/01/28 17:40:15  xrayjones
//   Minor fixes
//
//   Revision 1.20  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <linkForce.h>
#include <links.h>

DEFINE_CLASS_ID(virtualLink);
DEFINE_CLASS_ID(virtualTee);
DEFINE_CLASS_ID(virtualElbow);
DEFINE_CLASS_ID(squarePrism);
DEFINE_CLASS_ID(elbowLink);
DEFINE_CLASS_ID(counterWeight);
DEFINE_CLASS_ID(hollowTube);
DEFINE_CLASS_ID(angledHollowTube);
DEFINE_CLASS_ID(elbowLink2);
DEFINE_CLASS_ID(rockerTube);
DEFINE_CLASS_ID(genericLink);

extern int lowDetailTubeNumSides;

int virtualLink::createGeometry(handedness which) {
  connector *c;

  as = new assembly;
  part *p = new part;
  as->addPart(p);
  p->name = "virtualLink";

  c = new connector(p, 0);
  as->addConnector(c);

  c = new connector(p, 1);
  c->frame = module::connectionRotation;
  as->addConnector(c);
  assignConnectorIDs();
  as->root = p;

  return 1;
}

paramSpec *virtualTee::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"bend-angle", "deg", "angle between the connectors (deg)", 0.0, NULL,
       NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int virtualTee::createGeometry(handedness which) {
  connector *c;

  bendAngle = getParam(0)->val * DEG2RAD;
  bendAngle = M_PI - bendAngle;

  as = new assembly;
  part *p = new part;
  as->addPart(p);
  p->name = "virtualTee";

  c = new connector(p, 0);
  as->addConnector(c);

  if (which == LEFT) {
    c = new connector(p, 1);
    c->rotate(tmatrix::x, -M_PI / 2);
    c->rotate(tmatrix::y, bendAngle / 2);
    as->addConnector(c);

    c = new connector(p, 2);
    c->rotate(tmatrix::x, M_PI / 2);
    c->rotate(tmatrix::y, bendAngle / 2);
    as->addConnector(c);
  } else {
    c->rotate(tmatrix::z, M_PI);

    c = new connector(p, 1);
    c->rotate(tmatrix::x, M_PI / 2);
    c->rotate(tmatrix::y, bendAngle / 2);
    c->rotate(tmatrix::z, M_PI);
    as->addConnector(c);

    c = new connector(p, 2);
    c->rotate(tmatrix::x, -M_PI / 2);
    c->rotate(tmatrix::y, bendAngle / 2);
    c->rotate(tmatrix::z, M_PI);
    as->addConnector(c);
  }

  assignConnectorIDs();
  as->root = p;

  return 1;
}

paramSpec *virtualElbow::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"bend-angle", "deg", "angle between the connectors (deg)", 0.0, NULL,
       NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int virtualElbow::createGeometry(handedness which) {
  connector *c;

  bendAngle = getParam(0)->val * DEG2RAD;

  as = new assembly;
  part *p = new part;
  as->addPart(p);
  p->name = "virtualTee";

  c = new connector(p, 0);
  as->addConnector(c);

  c = new connector(p, 1);
  c->frame = module::connectionRotation;
  c->rotate(tmatrix::x, bendAngle);
  as->addConnector(c);

  assignConnectorIDs();
  as->root = p;

  return 1;
}

paramSpec *elbowLink::getParamSpec(void) const {
  static paramSpec specs[] = {{"size", "m", "size (m)", 0.1, NULL, NULL, NULL},
                              {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int elbowLink::createGeometry(handedness which) {
  double dim = getParam(0)->val;

  part *p = makeBoxBeam(dim, dim * 0.9, dim, dim * 0.9, dim, 1400, 1, G_GREY1);

  p->getConnector(0)->rotate(tmatrix::y, M_PI / 2.0);
  p->getConnector(0)->translate(dim / 2.0, 0, dim / 2.0);

  as = new assembly;

  as->addPart(p);
  as->root = p;
  p->name = "elbowLink";

  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  assignConnectorIDs();

  return 1;
}

paramSpec *squarePrism::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"width", "m", "outer width (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "length (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int squarePrism::createGeometry(handedness which) {
  part *p =
      makeBoxBeam(getParam(1)->val, getParam(0)->val * 0.9, getParam(0)->val,
                  getParam(0)->val * 0.9, getParam(0)->val, 1400, 1, G_GREY1);
  p->getConnector(0)->rotate(tmatrix::y, M_PI);
  p->name = "squarePrism";

  as = new assembly;

  as->addPart(p);
  as->root = p;

  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  assignConnectorIDs();

  return 1;
}

paramSpec *counterWeight::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"x-size", "m", "size along the x axis (m)", 0.1, NULL, NULL, NULL},
      {"y-size", "m", "size along the y axis (m)", 0.1, NULL, NULL, NULL},
      {"z-size", "m", "size along the z axis (m)", 0.1, NULL, NULL, NULL},
      {"mass", "kg", "mass (kg)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int counterWeight::createGeometry(handedness which) {
  part *p = createBlockPart(
      triple(getParam(0)->val, getParam(1)->val, getParam(2)->val),
      getParam(3)->val / getParam(0)->val * getParam(1)->val * getParam(2)->val,
      G_GREY1);
  transformPartCoords(p,
                      triple(-getParam(0)->val / 2, -getParam(1)->val / 2,
                             -getParam(2)->val / 2),
                      quaternion(0));

  as = new assembly;

  as->addPart(p);
  as->root = p;
  p->name = "counterWeight";

  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  assignConnectorIDs();

  return 1;
}

paramSpec *hollowTube::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.4, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *hollowTube::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of link (??)"},
      {"connector-2", "connector to end of link (??)"},
      {NULL, NULL}};
  return specs;
}

int hollowTube::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("hollowTube::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }
  double l = getParam(1)->val;
  double orad = getParam(2)->val / 2;
  double t = getParam(3)->val;

  double ir = computeInnerRadius(8, orad, t);

  std::vector<mpoly *> *tubePolys =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_BLUE2, 1);

  p = new part;
  p->name = "hollowTube";

  as = new assembly;
  as->addPart(p);
  as->root = p;

  p->addMPolyList(tubePolys);
  delete tubePolys;

  mpoly *poly =
      makeRegularPrism(lowDetailTubeNumSides, l, orad, mat.density, G_BLUE2, 1);
  p->addBPoly(poly);
  p->addDPoly(new mpoly(*poly));

  connector *c1 = new connector(p, 0);
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  as->addConnector(c1);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(0, 0, 0, 0, 0, l);
  as->addConnector(c2);

  // these assume a circular cross-section, not polygonal
  computeCylindricalInertias(getParam(2)->val, t, I, J, A);

  assignConnectorIDs();

  return 1;
}

int hollowTube::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                   triple &trans, quaternion &rot) {
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g, trans, rot);

  return 1;
}

double hollowTube::checkInternalForces(void) {
  connection *c = p->getConnector(0)->getConnection();
  triple axis = p->getConnector(1)->computePosition() -
                p->getConnector(0)->computePosition();
  double minSafety = 100;
  double safety;

  if (c) {
    minSafety = computeTubeSafetyFactor(axis, getParam(2)->val, c->fc, c->nc,
                                        mat.sy, I, J, A);
  }

  c = p->getConnector(1)->getConnection();
  if (c) {
    safety = computeTubeSafetyFactor(axis, getParam(2)->val, c->fc, c->nc,
                                     mat.sy, I, J, A);
    if (safety < minSafety) minSafety = safety;
  }

  return minSafety;
}

paramSpec *angledHollowTube::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.4, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"tilt1", "deg", "base connector tilt angle (deg)", 0.0, NULL, NULL,
       NULL},
      {"tilt2", "deg", "tip connector tilt angle (deg)", 0.0, NULL, NULL, NULL},
      {"twist", "deg", "twist angle between connectors (deg)", 0.0, NULL, NULL,
       NULL},
      {"tilt2isRelative", "",
       "indicates whether tip tilt angle is relative to base angle (0 or 1)",
       0.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int angledHollowTube::createGeometry(handedness which) {
  double l = getParam(1)->val;
  double t = getParam(3)->val;

  baseTiltAngle = getParam(4)->val * M_PI / 180;
  tipTiltAngle = getParam(5)->val * M_PI / 180;
  twistAngle = getParam(6)->val * M_PI / 180;
  tilt2IsRelative = getParam(7)->ival ? 1 : 0;

  if (which == RIGHT) twistAngle = -twistAngle;

  if (tilt2IsRelative) tipTiltAngle = -baseTiltAngle + tipTiltAngle;

  if (!hollowTube::createGeometry(which)) {
    logError("angledHollowTube::createGeometry");
    logPrintf("  hollowTube::createGeometry() failed (see above)\n");
    return 0;
  }

  connector *c1 = as->getConnector(0);
  c1->rotate(tmatrix::z, twistAngle);
  c1->rotate(tmatrix::x, baseTiltAngle);

  connector *c2 = as->getConnector(1);
  c2->frame = tmatrix(tipTiltAngle, 0, 0, 0, 0, l);

  assignConnectorIDs();

  return 1;
}

paramSpec *elbowLink2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.4, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *elbowLink2::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of link (??)"},
      {"connector-2", "connector to end of link (??)"},
      {NULL, NULL}};
  return specs;
}

int elbowLink2::createGeometry(handedness which) {
  const component *temp;
  int errors = 0;

  if (!context) {
    logError("elbowLink2::createGeometry");
    logPrintf("  component context required.\n");
    return 0;
  }

  GET_COMPONENT(mat, material, 0);

  if (errors) return 0;

  double l = getParam(1)->val;
  double orad = getParam(2)->val / 2;
  double t = getParam(3)->val;
  double d = orad * 2;
  double ir = orad - t;

  if (l < d) l = d;

  as = new assembly;

  //
  // make 1st part
  //
  part *p1 = new part;
  std::vector<mpoly *> *tubeList1 =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_PURPLE1, 1);

  as->addPart(p1);
  as->root = p1;
  p1->name = "elbowLink2";

  p1->addMPolyList(tubeList1);
  delete tubeList1;

  mpoly *lowDetailTube1 =
      makeRoundedRectangle(orad, orad + t, l, mat.density, G_PURPLE1);
  // transformPolyCoords(lowDetailTube1, triple(0, 0, -t), quaternion(0));

  p1->addBPoly(lowDetailTube1);

  mpoly *lBracket = createBlock(triple(t, orad, d), triple(-orad, -orad, 0),
                                mat.density, G_PURPLE1);
  mpoly *rBracket = createBlock(triple(t, orad, d), triple(orad - t, -orad, 0),
                                mat.density, G_PURPLE1);
  mpoly *bBracket =
      createBlock(triple(2 * orad, t, d), triple(-orad, -orad - t, 0),
                  mat.density, G_PURPLE1);
  p1->addMPoly(lBracket);
  p1->addMPoly(rBracket);
  p1->addMPoly(bBracket);

  connector *c1 = new connector(p1);
  c1->frame = tmatrix(M_PI / 2, 0, 0, 0, -orad - t, orad);
  as->addConnector(c1);  // connectorID = 0

  connector *c2 = new connector(p1);
  c2->frame = tmatrix(0, 0, 0, 0, 0, l);
  as->addConnector(c2);  // connectorID = 1

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  assignConnectorIDs();

  return 1;
}

int elbowLink2::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                   triple &trans, quaternion &rot) {
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g, trans, rot);

  return 1;
}

paramSpec *rockerTube::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.4, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"connector-loc", "", "fraction of length where connector is located",
       0.5, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *rockerTube::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"ctx-front", "connector to front of rockerTube"},
      {"ctx-back", "connector to back of rockerTube"},
      {"ctx-center", "connector to center of rockerTube"},
      {NULL, NULL}};
  return specs;
}

int rockerTube::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("rockerTube::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double cdist = getParam(4)->val;

  if (cdist < 0)
    cdist = 0;
  else if (cdist > 1)
    cdist = 1;
  if (which == RIGHT) cdist = 1.0 - cdist;

  cdist = cdist * getParam(1)->val;

  double l = getParam(1)->val;
  double orad = getParam(2)->val / 2;
  double t = getParam(3)->val;

  double ir = computeInnerRadius(8, orad, t);

  std::vector<mpoly *> *tubePolys =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_BLUE2, 1);

  part *p1 = new part;
  p1->name = "hollowTube";

  as = new assembly;
  as->addPart(p1);
  as->root = p1;

  p1->addMPolyList(tubePolys);
  delete tubePolys;

  mpoly *poly =
      makeRegularPrism(lowDetailTubeNumSides, l, orad, mat.density, G_BLUE2, 1);
  p1->addBPoly(poly);
  p1->addDPoly(new mpoly(*poly));

  connector *c1 = new connector(p1, 0);
  c1->frame = tmatrix(0, M_PI / 2, 0, 0, 0, 0);

  connector *c2 = new connector(p1, 1);
  c2->frame = tmatrix(0, M_PI / 2, 0, 0, 0, l);
  if (which == LEFT) {
    as->addConnector(c1);
    as->addConnector(c2);
  } else {
    // swap order
    as->addConnector(c2);
    as->addConnector(c1);
  }

  connector *c3 = new connector(p1, 2);
  c3->frame = tmatrix(0, -M_PI / 2, 0, 0, 0, cdist);
  as->addConnector(c3);

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  assignConnectorIDs();

  return 1;
}

int rockerTube::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                   triple &trans, quaternion &rot) {
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g, trans, rot);

  return 1;
}

double rockerTube::checkInternalForces(void) { return 100; }

genericLink::genericLink(void) {
  specs = NULL;
  _numConnectors = 0;
}

genericLink::~genericLink(void) {
  int i;

  if (specs) {
    for (i = 0; i < _numConnectors + 1; i++) {
      if (specs[i].name) delete[] specs[i].name;
      if (specs[i].description) delete[] specs[i].description;
    }
    delete[] specs;
    specs = NULL;
  }
}

int genericLink::createGeometry(handedness which) {
  int i;
  const component *temp;
  int errors = 0;

  GET_COMPONENT(geo, fileGeometry, 0);
  GET_COMPONENT(mat, material, 1);

  if (errors) {
    logError("genericLink::createGeometry");
    logPrintf("  failed to read 1 or more components\n");
    return 0;
  }

  part *p = new part;

  if (geo.mpolys) {
    for (i = 0; i < isize(*geo.mpolys); i++) {
      p->addMPoly(new mpoly(*(*geo.mpolys)[i]));
    }
  } else {
    logError("genericLink::createGeometry");
    logPrintf("  geometry component does not have an mpoly list\n");
    return 0;
  }

  if (geo.bpolys) {
    for (i = 0; i < isize(*geo.bpolys); i++) {
      p->addBPoly(new mpoly(*(*geo.bpolys)[i]));
    }
  }

  if (geo.dpolys) {
    for (i = 0; i < isize(*geo.dpolys); i++) {
      p->addDPoly(new mpoly(*(*geo.dpolys)[i]));
    }
  }

  as = new assembly;
  as->root = p;
  as->addPart(p);

  if (geo.frames) {
    for (i = 0; i < isize(*geo.frames); i++) {
      connector *c = new connector(p, i);
      c->frame = (*geo.frames)[i];
      as->addConnector(c);
    }
  }

  assignConnectorIDs();
  _numConnectors = isize(as->connectors);

  specs = new connectorSpec[_numConnectors + 1];
  for (i = 0; i < _numConnectors; i++) {
    specs[i].name = new char[32];
    sprintf(specs[i].name, "connector %d", i);
    specs[i].description = copyString("connector to link\n");
  }
  specs[i].name = NULL;
  specs[i].description = NULL;

  return 1;
}

paramSpec *genericLink::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-geometryFile1", "", "fileGeometry selection (int)", 0.0, NULL, NULL,
       "fileGeometry"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *genericLink::getConnectorSpec(void) const {
  if (specs) return specs;
  return NULL;
}
