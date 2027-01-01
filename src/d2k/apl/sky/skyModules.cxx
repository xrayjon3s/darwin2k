#define D2K_INTERNAL
#include <algorithm>
#include <array>

#include <globals.h>
#include "skyModules.h"
#include <synDB.h>
#include <components.h>
#include <dynoGeometry.h>
#include <linkForce.h>
#include <matrixAux.h>
#include <dyno.h>

DEFINE_CLASS_ID(skyGripper);
DEFINE_CLASS_ID(skyGrip2);
DEFINE_CLASS_ID(tLink);
DEFINE_CLASS_ID(skyBeam);
DEFINE_CLASS_ID(skyLink1);
DEFINE_CLASS_ID(skyLink2);
DEFINE_CLASS_ID(skyLink3);
DEFINE_CLASS_ID(skyLink4);
DEFINE_CLASS_ID(skyHub);

paramSpec *skyGrip2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"notused", "", "not used", 0.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int skyGrip2::createGeometry(handedness which) {
  gripDiameter = 0.05;
  wristLength = 0.05;
  wristDiameter = 0.08;
  gripperWidth = 0.005;
  gripperThickness = 0.1;
  triple pts[5];

  as = std::make_unique<assembly>();
  part *wrist = as->addPart(createDiscPart(wristDiameter / 2, wristLength, 1700,
                                           8, G_PURPLE1, G_PURPLE1));
  connector *c = wrist->getConnector(0);

  c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  c = wrist->addConnector(1);
  c->frame = tmatrix(M_PI, 0, -M_PI / 2, 0, 0, wristLength + gripDiameter);

  // add first portion of left finger
  pts[0] = triple(-gripperThickness / 2, 0, wristLength);
  pts[1] = triple(-gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 4);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 4);
  pts[4] = triple(-gripperThickness / 2, -wristDiameter / 2, wristLength);
  wrist->addMPoly(extrudePolygon(5, pts, triple(gripperThickness, 0, 0), 1700,
                                 G_YELLOW2, 0));

  // add first portion of right finger
  pts[0] = triple(gripperThickness / 2, 0, wristLength);
  pts[1] = triple(gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(gripperThickness / 2, wristDiameter / 2, wristLength);
  wrist->addMPoly(extrudePolygon(5, pts, triple(-gripperThickness, 0, 0), 1700,
                                 G_YELLOW2, 0));

  // add second portion of right finger
  pts[0] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth,
                  wristLength + gripDiameter * 1.5);
  wrist->addMPoly(extrudePolygon(4, pts, triple(-gripperThickness, 0, 0), 1700,
                                 G_YELLOW2, 0));

  as->addConnector(wrist->getConnector(0));
  assignConnectorIDs();

  tcpPart = wrist;
  tmatrix &frame = wrist->getConnector(1)->frame;
  decomposeTmatrix(q, x, frame);
  as->root = wrist;

  return 1;
}

paramSpec *tLink::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.4, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"connector-loc", "", "fraction of length where third connector is", 0.5,
       NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *tLink::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector at the base of the link"},
      {"connector-2", "connector at the end of the link"},
      {"connector-3", "connector on the side of the link"},
      {NULL, NULL}};
  return specs;
}

int tLink::createGeometry(handedness which) {
  if (!hollowTube::createGeometry(which)) return 0;

  double loc = getParam(4)->val;
  if (loc < 0)
    loc = 0;
  else if (loc > 1)
    loc = 1;

  connector *c3 = p->addConnector(2);
  c3->frame = tmatrix(0, -M_PI / 2, 0, 0, 0, loc * getParam(1)->val);
  as->addConnector(c3);
  assignConnectorIDs();

  return 1;
}

paramSpec *skyBeam::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "length (m)", 0.0, NULL, NULL, NULL},
      {"height", "m", "outer height (m)", 0.1, NULL, NULL, NULL},
      {"width", "m", "outer width (m)", 0.1, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.003, NULL, NULL, NULL},
      {"offset", "m", "distance from the ends to connectors on the sides (m)",
       0.05, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int skyBeam::createBeam(void) {
  const component *temp = getComponent(0);
  if (!temp) {
    logError("skyBeam::createBeam");
    logPrintf("  %s: no material specified.\n", className());
    return 0;
  }
  mat = *(material *)temp;

  const double l = getParam(1)->val;
  const double oh = getParam(2)->val;
  const double ow = getParam(3)->val;
  const double t = getParam(4)->val;
  const double ih = oh - 2 * t;
  const double iw = ow - 2 * t;
  if (l <= 0 || t <= 0 || ih <= 0 || iw <= 0) {
    logError("skyBeam::createBeam");
    logPrintf("  %s: bad dimensions.\n", className());
    return 0;
  }

  as = std::make_unique<assembly>();
  p = as->addPart(makeBoxBeam(l, iw, ow, ih, oh, mat.density, 1, G_GREY1));
  p->name = className();
  as->root = p;

  // hollowTube has only one moment of inertia: use that of the weaker axis
  const double Ix = (ow * oh * oh * oh - iw * ih * ih * ih) / 12;
  const double Iy = (oh * ow * ow * ow - ih * iw * iw * iw) / 12;
  I = Ix < Iy ? Ix : Iy;
  A = ow * oh - iw * ih;
  // thin-walled closed section: 4 * area^2 * thickness / perimeter
  const double mh = oh - t, mw = ow - t;
  J = 2 * t * mh * mh * mw * mw / (mh + mw);

  return 1;
}

void skyBeam::addConnector(side s, double z) {
  const double h = getParam(2)->val / 2;
  const int id = isize(as->connectors);
  // createBeam() made the first two
  connector *c = id < 2 ? p->getConnector(id) : p->addConnector(id);

  switch (s) {
    case BASE:
      c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
      break;
    case TIP:
      c->frame = tmatrix(0, 0, 0, 0, 0, getParam(1)->val);
      break;
    case TOP:
      c->frame = tmatrix(-M_PI / 2, 0, 0, 0, h, z);
      break;
    case BOTTOM:
      c->frame = tmatrix(M_PI / 2, 0, 0, 0, -h, z);
      break;
  }
  as->addConnector(c);
}

paramSpec *skyLink1::getParamSpec(void) const {
  // it has no connectors on its sides
  static std::array<paramSpec, 6> specs = [this] {
    std::array<paramSpec, 6> specs;
    const paramSpec *all = skyBeam::getParamSpec();
    std::copy(all, all + 5, specs.begin());
    specs[5] = all[6];
    return specs;
  }();
  return specs.data();
}

int skyLink1::createGeometry(handedness which) {
  if (!createBeam()) return 0;
  addConnector(BASE);
  addConnector(TIP);
  assignConnectorIDs();
  return 1;
}

const connectorSpec *skyLink2::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector at the base of the link"},
      {"connector-2", "connector on top of the link"},
      {"connector-3", "connector on the opposite side"},
      {NULL, NULL}};
  return specs;
}

int skyLink2::createGeometry(handedness which) {
  if (!createBeam()) return 0;
  const double z = getParam(1)->val - getParam(5)->val;
  addConnector(BASE);
  addConnector(TOP, z);
  addConnector(BOTTOM, z);
  assignConnectorIDs();
  return 1;
}

int skyLink3::createGeometry(handedness which) {
  if (!createBeam()) return 0;
  addConnector(TOP, getParam(5)->val);
  addConnector(BOTTOM, getParam(1)->val - getParam(5)->val);
  assignConnectorIDs();
  return 1;
}

int skyLink4::createGeometry(handedness which) {
  if (!createBeam()) return 0;
  addConnector(BASE);
  addConnector(TOP, getParam(1)->val - getParam(5)->val);
  assignConnectorIDs();
  return 1;
}

paramSpec *skyHub::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"num-connectors", "", "number of connectors (2-8)", 3, NULL, NULL, NULL},
      {"length", "m", "length (m)", 0.1, NULL, NULL, NULL},
      {"diameter", "m", "outer diameter (m)", 0.2, NULL, NULL, NULL},
      {"thickness", "m", "wall thickness (m)", 0.003, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int skyHub::numConnectors(void) const {
  const int n = (int)floor(getParam(1)->val + 0.5);
  return n < 2 ? 2 : n > MAX_CONNECTORS ? MAX_CONNECTORS : n;
}

const connectorSpec *skyHub::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector-1", "first arm"},
                                  {"connector-2", "second arm"},
                                  {"connector-3", "third arm"},
                                  {"connector-4", "fourth arm"},
                                  {"connector-5", "fifth arm"},
                                  {"connector-6", "sixth arm"},
                                  {"connector-7", "seventh arm"},
                                  {"connector-8", "eighth arm"},
                                  {NULL, NULL}};
  return specs;
}

int skyHub::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (!temp) {
    logError("skyHub::createGeometry");
    logPrintf("  no material specified.\n");
    return 0;
  }
  mat = *(material *)temp;

  const int n = numConnectors();
  const double l = getParam(2)->val;
  const double orad = getParam(3)->val / 2;
  const double t = getParam(4)->val;

  as = std::make_unique<assembly>();
  p = as->addPart(std::make_unique<part>());
  p->name = "skyHub";
  as->root = p;

  p->addMPolyList(
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_BLUE2, 1));
  p->addBPoly(makeRegularPrism(lowDetailTubeNumSides, l, orad, mat.density,
                               G_BLUE2, 1));

  for (int i = 0; i < n; i++) {
    const double angle = 2 * M_PI / n * i;
    connector *c = p->addConnector(i);
    c->frame = tmatrix(0, M_PI / 2, angle, cos(angle) * orad, sin(angle) * orad,
                       l / 4);
    as->addConnector(c);
  }
  computeCylindricalInertias(2 * orad, t, I, J, A);
  assignConnectorIDs();

  return 1;
}

int skyHub::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                               triple &trans, quaternion &rot) {
  return 1;
}

double skyHub::checkInternalForces(void) { return 100; }

void addSkyModules(void) {
  ADD_DB_TYPE(module, elbowLink2, NULL);
  ADD_DB_TYPE(module, skyGripper, NULL);
  ADD_DB_TYPE(module, skyGrip2, NULL);
  ADD_DB_TYPE(module, tLink, NULL);
  ADD_DB_TYPE(module, skyLink1, NULL);
  ADD_DB_TYPE(module, skyLink2, NULL);
  ADD_DB_TYPE(module, skyLink3, NULL);
  ADD_DB_TYPE(module, skyLink4, NULL);
  ADD_DB_TYPE(module, skyHub, NULL);
}
