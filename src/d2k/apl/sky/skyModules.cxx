#define D2K_INTERNAL
#include <globals.h>
#include <skyModules.h>
#include <synDB.h>
#include <dynoGeometry.h>
#include <matrixAux.h>
#include <dyno.h>

DEFINE_CLASS_ID(skyGripper);
DEFINE_CLASS_ID(tLink);
DEFINE_CLASS_ID(skyGrip2);
DEFINE_CLASS_ID(skyLink1);
DEFINE_CLASS_ID(skyLink2);
DEFINE_CLASS_ID(skyLink3);
DEFINE_CLASS_ID(skyLink4);
DEFINE_CLASS_ID(skyHub);

int skyGripper::createGeometry(handedness which) {
  gripDiameter = 0.1;
  wristLength = 0.05;
  wristDiameter = 0.08;
  gripperWidth = 0.005;
  gripperThickness = 0.02;
  triple pts[5];
  mpoly *poly;

  part *wrist =
      createDiscPart(wristDiameter / 2, wristLength, 1700, 8, G_PURPLE1);
  connector *c = wrist->getConnector(0);

  c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  c = new connector(wrist, 1);
  c->frame = tmatrix(M_PI, 0, -M_PI / 2, 0, 0, wristLength + gripDiameter);

  // add first portion of left finger
  pts[0] = triple(-gripperThickness / 2, 0, wristLength);
  pts[1] = triple(-gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(-gripperThickness / 2, -wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(gripperThickness, 0, 0), 1700, G_YELLOW2,
                        0);
  wrist->addMPoly(poly);

  // add first portion of right finger
  pts[0] = triple(gripperThickness / 2, 0, wristLength);
  pts[1] = triple(gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(gripperThickness / 2, wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add second portion of left finger
  pts[0] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth,
                  wristLength + gripDiameter * 1.5);
  poly = extrudePolygon(4, pts, triple(gripperThickness, 0, 0), 1700, G_YELLOW2,
                        0);
  wrist->addMPoly(poly);

  // add second portion of right finger
  pts[0] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth,
                  wristLength + gripDiameter * 1.5);
  poly = extrudePolygon(4, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  as = new assembly;

  as->addPart(wrist);

  as->addConnector(wrist->getConnector(0));
  assignConnectorIDs();

  tcpPart = wrist;
  tmatrix &frame = wrist->getConnector(1)->frame;
  decomposeTmatrix(q, x, frame);
  /*
  q = tmatrixToQuaternion(frame);
  x = triple(frame[0][3], frame[1][3], frame[2][3]);
  */
  as->root = wrist;

  return 1;
}

int tLink::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("tLink::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double cdist = getParam(4)->val;

  if (cdist < 0)
    cdist = 0;
  else if (cdist > 1)
    cdist = 1;
  cdist = cdist * getParam(1)->val;

  double l = getParam(1)->val;
  double or = getParam(2)->val / 2;
  double t = getParam(3)->val;

  double ir = computeInnerRadius(8, or, t);

  ptrList *tubePolys =
      makeRegularHollowPrism(8, l, or, t, mat.density, G_BLUE2);

  part *p1 = new part;
  p1->name = "hollowTube";

  as = new assembly;
  as->addPart(p1);
  as->root = p1;

  p1->addMPolyList(tubePolys);
  delete tubePolys;

  mpoly *poly =
      makeRegularPrism(lowDetailTubeNumSides, l, or, mat.density, G_BLUE2);
  p1->addLowDetailMPoly(poly);

  connector *c1 = new connector(p1, 0);
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  as->addConnector(c1);

  connector *c2 = new connector(p1, 1);
  c2->frame = tmatrix(0, 0, 0, 0, 0, l);
  as->addConnector(c2);

  connector *c3 = new connector(p1, 2);
  c3->frame = tmatrix(0, -M_PI / 2, 0, 0, 0, cdist);
  as->addConnector(c3);

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (or * or * or * or -ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (or * or -ir * ir);

  assignConnectorIDs();

  return 1;
}

int tLink::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                              triple &trans, quaternion &rot) {
  /*
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g,
                        trans, rot);
                        */
  return 1;
}

int skyGrip2::createGeometry(handedness which) {
  gripDiameter = 0.05;
  wristLength = 0.05;
  wristDiameter = 0.08;
  gripperWidth = 0.005;
  gripperThickness = 0.1;
  triple pts[5];
  mpoly *poly;

  part *wrist =
      createDiscPart(wristDiameter / 2, wristLength, 1700, 8, G_PURPLE1);
  connector *c = wrist->getConnector(0);

  c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  c = new connector(wrist, 1);
  c->frame = tmatrix(M_PI, 0, -M_PI / 2, 0, 0, wristLength + gripDiameter);

  // add first portion of left finger
  pts[0] = triple(-gripperThickness / 2, 0, wristLength);
  pts[1] = triple(-gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 4);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 4);
  pts[4] = triple(-gripperThickness / 2, -wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(gripperThickness, 0, 0), 1700, G_YELLOW2,
                        0);
  wrist->addMPoly(poly);

  // add first portion of right finger
  pts[0] = triple(gripperThickness / 2, 0, wristLength);
  pts[1] = triple(gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(gripperThickness / 2, wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add second portion of right finger
  pts[0] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth,
                  wristLength + gripDiameter * 1.5);
  poly = extrudePolygon(4, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  as = new assembly;

  as->addPart(wrist);

  as->addConnector(wrist->getConnector(0));
  assignConnectorIDs();

  tcpPart = wrist;
  tmatrix &frame = wrist->getConnector(1)->frame;
  decomposeTmatrix(q, x, frame);
  /*
  q = tmatrixToQuaternion(frame);
  x = triple(frame[0][3], frame[1][3], frame[2][3]);
  */
  as->root = wrist;

  return 1;
}

int skyLink1::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("tLink::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double l = getParam(1)->val;

  double oh = getParam(2)->val;
  double ih = oh - 2 * getParam(4)->val;
  double ow = getParam(3)->val;
  double iw = ow - 2 * getParam(4)->val;

  part *p = makeBoxBeam(l, iw, ow, ih, oh, mat.density, 1, G_GREY1);

  p->getConnector(0)->rotate(tmatrix::y, M_PI);
  p->name = "recPrismEndEnd";

  as = new assembly;
  as->addPart(p);
  as->root = p;

  connector *c1 = new connector(p, 0);
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  as->addConnector(c1);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(0, 0, 0, 0, 0, l);
  as->addConnector(c2);

  assignConnectorIDs();

  return 1;
}

int skyLink2::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("tLink::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double l = getParam(1)->val;

  double oh = getParam(2)->val;
  double ih = oh - 2 * getParam(4)->val;
  double ow = getParam(3)->val;
  double iw = ow - 2 * getParam(4)->val;

  double off = getParam(5)->val;

  part *p = makeBoxBeam(l, iw, ow, ih, oh, mat.density, 1, G_GREY1);

  p->getConnector(0)->rotate(tmatrix::y, M_PI);
  p->name = "recPrismEndEnd";

  as = new assembly;
  as->addPart(p);
  as->root = p;

  connector *c1 = new connector(p, 0);
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  as->addConnector(c1);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(-M_PI / 2, 0, 0, 0, oh / 2, l - off);
  as->addConnector(c2);

  connector *c3 = new connector(p, 1);
  c3->frame = tmatrix(M_PI / 2, 0, 0, 0, -oh / 2, l - off);
  as->addConnector(c3);

  assignConnectorIDs();

  return 1;
}

int skyLink3::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("tLink::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double l = getParam(1)->val;

  double oh = getParam(2)->val;
  double ih = oh - 2 * getParam(4)->val;
  double ow = getParam(3)->val;
  double iw = ow - 2 * getParam(4)->val;

  double off = getParam(5)->val;

  part *p = makeBoxBeam(l, iw, ow, ih, oh, mat.density, 1, G_GREY1);

  p->getConnector(0)->rotate(tmatrix::y, M_PI);
  p->name = "recPrismEndEnd";

  as = new assembly;
  as->addPart(p);
  as->root = p;

  connector *c1 = new connector(p, 1);
  c1->frame = tmatrix(-M_PI / 2, 0, 0, 0, oh / 2, off);
  as->addConnector(c1);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(M_PI / 2, 0, 0, 0, -oh / 2, l - off);
  as->addConnector(c2);

  assignConnectorIDs();

  return 1;
}

int skyLink4::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("tLink::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double l = getParam(1)->val;

  double oh = getParam(2)->val;
  double ih = oh - 2 * getParam(4)->val;
  double ow = getParam(3)->val;
  double iw = ow - 2 * getParam(4)->val;

  double off = getParam(5)->val;

  part *p = makeBoxBeam(l, iw, ow, ih, oh, mat.density, 1, G_GREY1);

  p->getConnector(0)->rotate(tmatrix::y, M_PI);
  p->name = "recPrismEndEnd";

  as = new assembly;
  as->addPart(p);
  as->root = p;

  connector *c1 = new connector(p, 0);
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  as->addConnector(c1);

  connector *c2 = new connector(p, 1);
  c2->frame = tmatrix(-M_PI / 2, 0, 0, 0, oh / 2, l - off);
  as->addConnector(c2);

  assignConnectorIDs();

  return 1;
}

int skyHub::createGeometry(handedness which) {
  const component *temp = getComponent(0);
  if (temp)
    mat = *(material *)temp;
  else {
    logError("skyHub::createGeometry");
    logPrintf("  no material specified.");
    return 0;
  }

  double numlinks = getParam(1)->val;
  double l = getParam(2)->val;
  double or = getParam(3)->val / 2;
  double t = getParam(4)->val;

  double ir = computeInnerRadius(8, or, t);

  ptrList *tubePolys =
      makeRegularHollowPrism(8, l, or, t, mat.density, G_BLUE2);

  part *p1 = new part;
  p1->name = "skyHub";

  as = new assembly;
  as->addPart(p1);
  as->root = p1;

  p1->addMPolyList(tubePolys);
  delete tubePolys;

  mpoly *poly =
      makeRegularPrism(lowDetailTubeNumSides, l, or, mat.density, G_BLUE2);
  p1->addLowDetailMPoly(poly);

  connector **connectorlist =
      (connector **)malloc(sizeof(connector *) * numlinks);

  for (int i = 0; i < numlinks; i++) {
    double deg = 2 * M_PI / numlinks * i;
    connectorlist[i] = new connector(p1, i);
    connectorlist[i]->frame =
        tmatrix(0, M_PI / 2, deg, cos(deg) * or, sin(deg) * or, l / 4);
    as->addConnector(connectorlist[i]);
  }

  free(connectorlist);

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (or * or * or * or -ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (or * or -ir * ir);

  assignConnectorIDs();

  return 1;
}

int skyHub::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                               triple &trans, quaternion &rot) {
  return 1;
}

int initializeUserPMDB(void) {
  printf("Adding sky types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, skyGrip2, NULL);
  ADD_DB_TYPE(module, skyGripper, NULL);
  ADD_DB_TYPE(module, tLink, NULL);
  ADD_DB_TYPE(module, skyLink1, NULL);
  ADD_DB_TYPE(module, skyLink2, NULL);
  ADD_DB_TYPE(module, skyLink3, NULL);
  ADD_DB_TYPE(module, skyLink4, NULL);
  ADD_DB_TYPE(module, skyHub, NULL);
  return 1;
}
