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
//   $Id: componentJoints.cxx,v 1.25 2003/07/11 03:16:20 xrayjones Exp $
//
// Change history:
//   $Log: componentJoints.cxx,v $
//   Revision 1.25  2003/07/11 03:16:20  xrayjones
//   fixed typo
//
//   Revision 1.24  2003/07/08 05:54:02  xrayjones
//   foo
//
//   Revision 1.23  2003/01/16 18:55:46  xrayjones
//   Added joint modules w/ 2-stage gearheads
//
//   Revision 1.22  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <linkForce.h>
#include <dynoCollision.h>
#include <componentJoints.h>

DEFINE_CLASS_ID(componentJoint);
DEFINE_CLASS_ID(elbowJoint2);
DEFINE_CLASS_ID(offsetElbow);
DEFINE_CLASS_ID(offsetElbow2);
DEFINE_CLASS_ID(rightAngleJoint);
DEFINE_CLASS_ID(rightAngleJoint2);
DEFINE_CLASS_ID(inlineRevolute2);
DEFINE_CLASS_ID(inlineRevolute3);
DEFINE_CLASS_ID(prismaticBeam2M);
DEFINE_CLASS_ID(prismaticBeam3M);
DEFINE_CLASS_ID(prismaticTube);
DEFINE_CLASS_ID(scaraElbow);
DEFINE_CLASS_ID(scaraElbow2);
DEFINE_CLASS_ID(driveMotor);
DEFINE_CLASS_ID(genericJoint);

std::vector<std::vector<int>> elbowJoint2::depTab;
std::vector<std::vector<int>> offsetElbow::depTab;
std::vector<std::vector<int>> offsetElbow2::depTab;
std::vector<std::vector<int>> rightAngleJoint::depTab;
std::vector<std::vector<int>> rightAngleJoint2::depTab;
std::vector<std::vector<int>> inlineRevolute2::depTab;
std::vector<std::vector<int>> inlineRevolute3::depTab;
std::vector<std::vector<int>> scaraElbow::depTab;
std::vector<std::vector<int>> prismaticBeam2M::depTab;
std::vector<std::vector<int>> prismaticBeam3M::depTab;
std::vector<std::vector<int>> prismaticTube::depTab;
std::vector<std::vector<int>> genericJoint::depTab;

//////////////////////////////////////////////////////////////////////
//
// elbowJoint2
//
//////////////////////////////////////////////////////////////////////
paramSpec *elbowJoint2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"joint-offset", "deg", "joint angle offset (deg)", 0.0, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *elbowJoint2::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first SCARA link (??)"},
      {"connector-2", "connector to end of first SCARA link  (??)"},
      {"connector-3", "connector to end of second SCARA link (??)"},
      {NULL, NULL}};
  return specs;
}

int elbowJoint2::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  double angleOffset = getParam(3)->val;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    GET_COMPONENT(mat, material, 2);
  } else {
    logError("elbowJoint2::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  double r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;

  // compute the required wall thickness
  // we'll pick 0.1 degrees as the acceptable deflection when the
  // actuator is producing maximum torque; this is applied over half
  // the actuator.  (i.e. integrated over l/2)
  // the relevant formulae are:
  //    J = M_PI*0.5*(or*or*or*or - ir*ir*ir*ir);
  //    deflection = (l/2)*J*mat.g*maxTorque()
  //    deflection = M_PI/1800.0;
  //
  // these equations are combined and solved for or (outer radius).

  double orad =
      pow(1 / (450.0 + l * lim._maxTorque * mat.g) + r * r * r * r, 0.25);
  // double orad = pow(7200.0/(l*lim._maxTorque*mat.g) + r*r*r*r, 0.25);
  double t = orad - r;
  if (t < 0.001) t = 0.001;

  orad = computeOuterRadius(8, r, t);

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto tubeList1 =
      makeRegularHollowPrism(8, l / 2, orad, t, mat.density, G_GREY1, 1);
  auto tubeList2 =
      makeRegularHollowPrism(8, l / 2, orad, t, mat.density, G_GREY2, 1);
  auto cap1 = makeRegularPrism(8, t, orad, mat.density, G_GREY1, 1);
  auto cap2 = makeRegularPrism(8, t, orad, mat.density, G_GREY2, 1);

  auto lowDetailTube1 = makeRegularPrism(lowDetailTubeNumSides, l / 2 + t, orad,
                                         mat.density, G_GREY1, 1);
  auto lowDetailTube2 = makeRegularPrism(lowDetailTubeNumSides, l / 2 + t, orad,
                                         mat.density, G_GREY2, 1);

  transformPolyCoords(*cap1, triple(0, 0, l), quaternion(0));
  transformPolyCoords(*cap2, triple(0, 0, -t), quaternion(0));

  as = std::make_unique<assembly>();
  part *p1 = as->addPart(std::make_unique<part>());
  part *p2 = as->addPart(std::make_unique<part>());

  as->root = p1;
  p1->name = "elbowPart1";
  p2->name = "elbowPart2";

  p1->addMPoly(std::move(cap1));
  transformPolyListCoords(tubeList1, triple(0, 0, l / 2), quaternion(0));
  p1->addMPolyList(std::move(tubeList1));

  transformPolyCoords(*lowDetailTube1, triple(0, 0, l / 2), quaternion(0));
  p1->addBPoly(std::move(lowDetailTube1));

  p2->addMPolyList(std::move(tubeList2));
  p2->addMPoly(std::move(cap2));
  p2->addMPoly(std::move(gearboxPoly));
  p2->addMPoly(std::move(motorPoly));

  transformPolyCoords(*lowDetailTube2, triple(0, 0, -t), quaternion(0));
  p2->addBPoly(std::move(lowDetailTube2));

  connector *c1 = p1->addConnector(0);
  c1->frame = tmatrix(0, 0, angleOffset * M_PI / 180.0, 0, 0, l / 2);

  connector *c2 = p2->addConnector(0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, l / 2);

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = 175 * M_PI / 180.0;
  jt->min(0) = -175 * M_PI / 180.0;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;

  c1 = p1->addConnector();
  c1->frame = tmatrix(0, -M_PI / 2, 0, -orad, 0, l / 2);
  as->addConnector(c1);

  c2 = p2->addConnector();
  c2->frame = tmatrix(0, M_PI / 2, 0, orad, 0, l / 2);
  as->addConnector(c2);

  c1 = p1->addConnector();
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, -t);
  as->addConnector(c1);

  assignConnectorIDs();

  return (errors == 0);
}

int elbowJoint2::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // material

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// offsetElbow
//
//////////////////////////////////////////////////////////////////////
paramSpec *offsetElbow::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"joint-offset", "deg", "joint angle offset (deg)", 0.0, NULL, NULL,
       NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"offset-dist", "m", "offset distance (m)", 0.5, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *offsetElbow::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of second joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int offsetElbow::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  // double angleOffset = getParam(3)->val;
  double t = getParam(4)->val;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("offsetElbow::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  GET_COMPONENT(mat, material, 2);

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  double r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;

  double orad = computeOuterRadius(8, r, t);
  double d = getParam(5)->val + (t + orad) * 1.001;

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);

  auto tubeList =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_GREY1, 1);
  auto cap1 = makeRoundedRectangle(orad, d, t, mat.density, G_BLUE2);
  auto cap2 = makeRoundedRectangle(orad, d, t, mat.density, G_BLUE2);
  auto bracket = createBlock(triple(2 * orad, t, l), triple(-orad, -d, 0),
                             mat.density, G_BLUE2);

  auto lowDetailTube =
      makeRegularPrism(lowDetailTubeNumSides, l - geomCollGap * 2, orad,
                       mat.density, G_GREY1, 1);
  transformPolyCoords(*lowDetailTube, triple(0, 0, geomCollGap), quaternion(0));

  transformPolyCoords(*cap1, triple(0, 0, l), quaternion(0));
  transformPolyCoords(*cap2, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*motorPoly, triple(0, 0, gbx.length), quaternion(0));

  as = std::make_unique<assembly>();
  part *p1 = as->addPart(std::make_unique<part>());
  part *p2 = as->addPart(std::make_unique<part>());

  p1->name = "offsetElbowTube";
  p2->name = "offsetElbowBracket";

  as->root = p1;

  p1->addMPolyList(std::move(tubeList));

  p1->addBPoly(std::move(lowDetailTube));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));

  p2->addMPoly(std::move(cap1));
  p2->addMPoly(std::move(cap2));
  p2->addMPoly(std::move(bracket));

  // if (whichSide == module::RIGHT) angleOffset = -angleOffset;
  connector *c1 = p1->addConnector(0);
  c1->frame = tmatrix(0, 0, 0, 0, 0, 0);
  // was c1->frame = tmatrix(0, 0, (angleOffset)*M_PI/180.0, 0, 0, 0);
  // was angleOffset+180

  connector *c2 = p2->addConnector(0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, 0);
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }
  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI / 2;
  jt->min(0) = -M_PI / 2;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;
  // was jt->max(0) = M_PI/2 - angleOffset*M_PI/180;
  // was jt->min(0) = -M_PI/2 - angleOffset*M_PI/180;
  /*
  if (whichSide == module::RIGHT) {
    double mtemp = -jt->min(0);
    jt->min(0) = -jt->max(0);
    jt->max(0) = mtemp;
  }
  */

  c1 = p1->addConnector();
  c1->frame = tmatrix(-M_PI / 2, 0, 0, 0, orad, l / 2);
  as->addConnector(c1);

  c2 = p2->addConnector();
  c2->frame = tmatrix(M_PI / 2, 0, 0, 0, -d, l / 2);
  as->addConnector(c2);

  assignConnectorIDs();

  return (errors == 0);
}

int offsetElbow::postInstantiationInit(void) {
  joint *jt = getJoint(0);
  jt->pos(0) = getParam(3)->val;
  if (jt->pos(0) < jt->min(0))
    jt->pos(0) = jt->min(0);
  else if (jt->pos(0) > jt->max(0))
    jt->pos(0) = jt->max(0);
  return 1;
}

int offsetElbow::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                    triple &trans, quaternion &rot) {
  trans = 0;
  rot = 0;
  return 1;
}

int offsetElbow::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // material
  depTab.push_back({});   // o.d.
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // offset distance

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// offsetElbow2
//
//////////////////////////////////////////////////////////////////////
paramSpec *offsetElbow2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-aux-gearbox", "", "aux gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"joint-offset", "deg", "joint angle offset (deg)", 0.0, NULL, NULL,
       NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"offset-dist", "m", "offset distance (m)", 0.5, NULL, NULL, NULL},
      {"use-aux-stage", "", "use aux gearhead stage? (int)", 0, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int offsetElbow2::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  double t = getParam(5)->val;
  int useAuxStage = getParam(7)->ival ? 1 : 0;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("offsetElbow::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  GET_COMPONENT(auxGbx, gearBox, 2);
  GET_COMPONENT(mat, material, 3);

  if (errors) return 0;

  if (useAuxStage) {
    lim.computeLimits(&act, &auxGbx);
    lim.addStage(&gbx);
  } else {
    lim.computeLimits(&act, &gbx);
  }

  double diam = act.diameter > gbx.diameter ? act.diameter : gbx.diameter;
  if (useAuxStage && auxGbx.diameter > diam) diam = auxGbx.diameter;

  double r = diam / 2;
  double l = act.length + gbx.length + (useAuxStage ? auxGbx.length : 0);

  double orad = computeOuterRadius(8, r, t);
  double d = getParam(6)->val + (t + orad) * 1.001;

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto auxGearboxPoly = useAuxStage ? createGearheadPoly(&auxGbx) : nullptr;

  auto tubeList =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_GREY1, 1);
  auto cap1 = makeRoundedRectangle(orad, d, t, mat.density, G_BLUE2);
  auto cap2 = makeRoundedRectangle(orad, d, t, mat.density, G_BLUE2);
  auto bracket = createBlock(triple(2 * orad, t, l), triple(-orad, -d, 0),
                             mat.density, G_BLUE2);

  auto lowDetailTube =
      makeRegularPrism(lowDetailTubeNumSides, l - geomCollGap * 2, orad,
                       mat.density, G_GREY1, 1);
  transformPolyCoords(*lowDetailTube, triple(0, 0, geomCollGap), quaternion(0));

  transformPolyCoords(*cap1, triple(0, 0, l), quaternion(0));
  transformPolyCoords(*cap2, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*gearboxPoly,
                      triple(0, 0, useAuxStage ? auxGbx.length : 0),
                      quaternion(0));
  transformPolyCoords(
      *motorPoly, triple(0, 0, gbx.length + (useAuxStage ? auxGbx.length : 0)),
      quaternion(0));

  as = std::make_unique<assembly>();
  part *p1 = as->addPart(std::make_unique<part>());
  part *p2 = as->addPart(std::make_unique<part>());

  p1->name = "offsetElbowTube";
  p2->name = "offsetElbowBracket";

  as->root = p1;

  p1->addMPolyList(std::move(tubeList));

  p1->addBPoly(std::move(lowDetailTube));
  p1->addMPoly(std::move(gearboxPoly));
  if (useAuxStage) p1->addMPoly(std::move(auxGearboxPoly));
  p1->addMPoly(std::move(motorPoly));

  p2->addMPoly(std::move(cap1));
  p2->addMPoly(std::move(cap2));
  p2->addMPoly(std::move(bracket));

  // if (whichSide == module::RIGHT) angleOffset = -angleOffset;
  connector *c1 = p1->addConnector(0);
  c1->frame = tmatrix(0, 0, 0, 0, 0, 0);
  // was c1->frame = tmatrix(0, 0, (angleOffset)*M_PI/180.0, 0, 0, 0);
  // was angleOffset+180

  connector *c2 = p2->addConnector(0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, 0);
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }
  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI / 2;
  jt->min(0) = -M_PI / 2;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;
  // was jt->max(0) = M_PI/2 - angleOffset*M_PI/180;
  // was jt->min(0) = -M_PI/2 - angleOffset*M_PI/180;
  /*
  if (whichSide == module::RIGHT) {
    double mtemp = -jt->min(0);
    jt->min(0) = -jt->max(0);
    jt->max(0) = mtemp;
  }
  */

  c1 = p1->addConnector();
  c1->frame = tmatrix(-M_PI / 2, 0, 0, 0, orad, l / 2);
  as->addConnector(c1);

  c2 = p2->addConnector();
  c2->frame = tmatrix(M_PI / 2, 0, 0, 0, -d, l / 2);
  as->addConnector(c2);

  assignConnectorIDs();

  return (errors == 0);
}

int offsetElbow2::postInstantiationInit(void) {
  joint *jt = getJoint(0);
  jt->pos(0) = getParam(4)->val;
  if (jt->pos(0) < jt->min(0))
    jt->pos(0) = jt->min(0);
  else if (jt->pos(0) > jt->max(0))
    jt->pos(0) = jt->max(0);
  return 1;
}

int offsetElbow2::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});  // motor
  depTab.push_back({});  // gearbox
  depTab.push_back({});  // aux gearbox
  depTab.push_back({});  // material
  depTab.push_back({});  // o.d.
  depTab.push_back({});  // wall thickness
  depTab.push_back({});  // offset distance
  depTab.push_back({});  // use aux stage

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// inlineRevolute2
//
//////////////////////////////////////////////////////////////////////
int inlineRevolute2::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    GET_COMPONENT(mat, material, 2);
  } else {
    logError("inlineRevolute2::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  double r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;
  double ol = getParam(5)->val;  // overall length
  double t = getParam(4)->val;
  double orad = computeOuterRadius(8, r, t);
  double ir;
  double l2;
  double or2, ir2;

  or2 = getParam(3)->val / 2;
  ir2 = or2 - t;
  if (getParam(3)->val > 2 * orad) {
    orad = or2;
    ir = ir2;
  } else
    ir = r;

  if (ol <= l + 2 * t) {
    l2 = -1;  // l2 < 0  -->  don't make 2nd tube
  } else {
    l2 = ol - l - 2 * t;  // length of 2nd section
  }

  as = std::make_unique<assembly>();

  //
  // make 1st part
  //
  part *p1 = as->addPart(std::make_unique<part>());
  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);

  auto tubeList1 =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_GREY1, 1);
  auto cap1 = makeRegularPrism(8, t, orad, mat.density, G_BLUE1, 1);

  auto lowDetailTube1 =
      makeRegularPrism(lowDetailTubeNumSides, l + t - geomCollGap, orad,
                       mat.density, G_GREY1, 1);
  transformPolyCoords(*lowDetailTube1, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));

  as->root = p1;
  p1->addMPolyList(std::move(tubeList1));

  transformPolyCoords(*cap1, triple(0, 0, -t), quaternion(0));
  p1->addMPoly(std::move(cap1));
  p1->addBPoly(std::move(lowDetailTube1));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));
  p1->name = "inlineRevolutePart1";

  //
  // make 2nd part
  //
  part *p2 = as->addPart(std::make_unique<part>());
  p1->name = "inlineRevolutePart2";
  std::unique_ptr<mpoly> cap2;
  if (l2 > 0) {
    if (l2 > geomMinDim) {
      cap2 = makeRegularPrism(8, t, or2, mat.density, G_GREY2, 1);
      transformPolyCoords(*cap2, triple(0, 0, l2), quaternion(0));
      auto tubeList2 =
          makeRegularHollowPrism(8, l2, or2, t, mat.density, G_GREY2, 1);
      auto lowDetailTube2 = makeRegularPrism(lowDetailTubeNumSides, l2 + t, or2,
                                             mat.density, G_GREY2, 1);

      p2->addMPolyList(std::move(tubeList2));
      p2->addBPoly(std::move(lowDetailTube2));
    } else {
      // l2 is tiny, just lump it into the cap.
      cap2 = makeRegularPrism(8, t + l2, or2, mat.density, G_BLUE2, 1);
    }
  } else {
    cap2 = makeRegularPrism(8, t, orad, mat.density, G_BLUE2, 1);
    auto lowDetailCap = makeRegularPrism(lowDetailTubeNumSides, t - geomCollGap,
                                         or2, mat.density, G_GREY2, 1);
    transformPolyCoords(*lowDetailCap, triple(0, 0, geomCollGap),
                        quaternion(0));
    p2->addBPoly(std::move(lowDetailCap));
  }
  p2->addMPoly(std::move(cap2));

  // c1 will have ID 2
  connector *c1 = p1->addConnector(0);
  c1->frame[2][3] = l;  // translate in the z direction by l

  // c2 will have ID 3
  connector *c2 = p2->addConnector(0);  // frame is at part origin
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI;
  jt->min(0) = -M_PI;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;

  c1 = p1->addConnector();
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, -t);
  as->addConnector(c1);  // connectorID = 0

  c2 = p2->addConnector();
  if (l2 < 0) l2 = 0;
  c2->frame = tmatrix(0, 0, 0, 0, 0, l2 + t);
  as->addConnector(c2);  // connectorID = 1

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  // these assume a circular cross-section, not polygonal
  I2 = M_PI * 0.25 * (or2 * or2 * or2 * or2 - ir2 * ir2 * ir2 * ir2);
  J2 = I2 * 2;
  A2 = M_PI * (or2 * or2 - ir2 * ir2);

  assignConnectorIDs();

  return (errors == 0);
}

int inlineRevolute2::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                        triple &trans, quaternion &rot) {
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  if (c1->id == 0 || c1->id == 2) {
    // first segment, containing motor
    lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g, trans, rot);
  } else {
    // second (hollow) segment
    lf->computeDeflection(d1, d2, I2, I2, J2, A2, mat.e, mat.g, trans, rot);
  }

  return 1;
}

paramSpec *inlineRevolute2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-diameter", "m", "outer diameter (m)", 0.0, NULL, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *inlineRevolute2::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of second joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int inlineRevolute2::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // material
  depTab.push_back({});   // o.d.
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // length

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// inlineRevolute3
//
//////////////////////////////////////////////////////////////////////

int inlineRevolute3::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  int useAuxStage = getParam(7)->ival ? 1 : 0;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    if (useAuxStage) {
      GET_COMPONENT(auxGbx, gearBox, 2);
    }
    GET_COMPONENT(mat, material, 3);
  } else {
    logError("inlineRevolute3::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  if (useAuxStage) {
    lim.computeLimits(&act, &auxGbx);
    lim.addStage(&gbx);
  } else {
    lim.computeLimits(&act, &gbx);
  }

  double diam = act.diameter > gbx.diameter ? act.diameter : gbx.diameter;
  if (useAuxStage && auxGbx.diameter > diam) diam = auxGbx.diameter;

  double r = diam / 2;
  double l = act.length + gbx.length + (useAuxStage ? auxGbx.length : 0);
  double ol = getParam(6)->val;  // overall length
  double t = getParam(5)->val;
  double orad = computeOuterRadius(8, r, t);
  double ir;
  double l2;
  double or2, ir2;

  or2 = getParam(4)->val / 2;
  ir2 = or2 - t;
  if (getParam(4)->val > 2 * orad) {
    orad = or2;
    ir = ir2;
  } else
    ir = r;

  if (ol <= l + 2 * t) {
    l2 = -1;  // l2 < 0  -->  don't make 2nd tube
  } else {
    l2 = ol - l - 2 * t;  // length of 2nd section
  }

  as = std::make_unique<assembly>();

  //
  // make 1st part
  //
  part *p1 = as->addPart(std::make_unique<part>());
  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto auxGearboxPoly = useAuxStage ? createGearheadPoly(&auxGbx) : nullptr;

  auto tubeList1 =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_GREY1, 1);
  auto cap1 = makeRegularPrism(8, t, orad, mat.density, G_BLUE1, 1);

  auto lowDetailTube1 =
      makeRegularPrism(lowDetailTubeNumSides, l + t - geomCollGap, orad,
                       mat.density, G_GREY1, 1);
  transformPolyCoords(*lowDetailTube1, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));
  if (useAuxStage) {
    transformPolyCoords(*auxGearboxPoly, triple(0, 0, act.length + gbx.length),
                        quaternion(0));
  }

  as->root = p1;
  p1->addMPolyList(std::move(tubeList1));

  transformPolyCoords(*cap1, triple(0, 0, -t), quaternion(0));
  p1->addMPoly(std::move(cap1));
  p1->addBPoly(std::move(lowDetailTube1));
  if (useAuxStage) p1->addMPoly(std::move(auxGearboxPoly));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));
  p1->name = "inlineRevolutePart1";

  //
  // make 2nd part
  //
  part *p2 = as->addPart(std::make_unique<part>());
  p1->name = "inlineRevolutePart2";
  std::unique_ptr<mpoly> cap2;
  if (l2 > 0) {
    if (l2 > geomMinDim) {
      cap2 = makeRegularPrism(8, t, or2, mat.density, G_GREY2, 1);
      transformPolyCoords(*cap2, triple(0, 0, l2), quaternion(0));
      auto tubeList2 =
          makeRegularHollowPrism(8, l2, or2, t, mat.density, G_GREY2, 1);
      auto lowDetailTube2 = makeRegularPrism(lowDetailTubeNumSides, l2 + t, or2,
                                             mat.density, G_GREY2, 1);

      p2->addMPolyList(std::move(tubeList2));
      p2->addBPoly(std::move(lowDetailTube2));
    } else {
      // l2 is tiny, just lump it into the cap.
      cap2 = makeRegularPrism(8, t + l2, or2, mat.density, G_BLUE2, 1);
    }
  } else {
    cap2 = makeRegularPrism(8, t, orad, mat.density, G_BLUE2, 1);
    auto lowDetailCap = makeRegularPrism(lowDetailTubeNumSides, t - geomCollGap,
                                         or2, mat.density, G_GREY2, 1);
    transformPolyCoords(*lowDetailCap, triple(0, 0, geomCollGap),
                        quaternion(0));
    p2->addBPoly(std::move(lowDetailCap));
  }
  p2->addMPoly(std::move(cap2));

  // c1 will have ID 2
  connector *c1 = p1->addConnector(0);
  c1->frame[2][3] = l;  // translate in the z direction by l

  // c2 will have ID 3
  connector *c2 = p2->addConnector(0);  // frame is at part origin
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI;
  jt->min(0) = -M_PI;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;

  c1 = p1->addConnector();
  c1->frame = tmatrix(0, M_PI, 0, 0, 0, -t);
  as->addConnector(c1);  // connectorID = 0

  c2 = p2->addConnector();
  if (l2 < 0) l2 = 0;
  c2->frame = tmatrix(0, 0, 0, 0, 0, l2 + t);
  as->addConnector(c2);  // connectorID = 1

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  // these assume a circular cross-section, not polygonal
  I2 = M_PI * 0.25 * (or2 * or2 * or2 * or2 - ir2 * ir2 * ir2 * ir2);
  J2 = I2 * 2;
  A2 = M_PI * (or2 * or2 - ir2 * ir2);

  assignConnectorIDs();

  return (errors == 0);
}

paramSpec *inlineRevolute3::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-aux-gearbox", "", "aux gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-diameter", "m", "outer diameter (m)", 0.0, NULL, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL, NULL},
      {"use-aux-stage", "", "use aux gearhead stage? (int)", 0, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int inlineRevolute3::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});  // motor
  depTab.push_back({});  // gearbox
  depTab.push_back({});  // aux gearbox (no dependency)
  depTab.push_back({});  // material
  depTab.push_back({});  // o.d.
  depTab.push_back({});  // wall thickness
  depTab.push_back({});  // length
  depTab.push_back({});  // use aux stage

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// rightAngleJoint
//
//////////////////////////////////////////////////////////////////////
paramSpec *rightAngleJoint::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-diameter", "m", "outer diameter (m)", 0.0, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL}};
  return specs;
}

const connectorSpec *rightAngleJoint::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of second joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int rightAngleJoint::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rightAngleJoint::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  GET_COMPONENT(mat, material, 2);

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  double r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;
  double ol = getParam(5)->val;  // overall length btw connectors
  double t = getParam(4)->val;
  double orad = computeOuterRadius(8, r, t);
  double ir;
  double l2;
  double or2, ir2;

  or2 = getParam(3)->val / 2;
  ir2 = or2 - t;
  if (getParam(3)->val > 2 * orad) {
    orad = or2;
    ir = ir2;
  } else
    ir = r;

  if (ol <= l / 2 + t) {
    l2 = -1;  // l2 < 0  -->  don't make 2nd tube
  } else {
    l2 = ol - l / 2 - t;  // length of 2nd section
  }

  as = std::make_unique<assembly>();

  //
  // make 1st part
  //
  part *p1 = as->addPart(std::make_unique<part>());
  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto tubeList1 =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_BLUE2, 1);
  auto cap1 = makeRegularPrism(8, t, orad, mat.density, G_BLUE2, 1);

  auto lowDetailTube1 =
      makeRoundedRectangle(orad, orad + t, l + t, mat.density, G_BLUE2);
  transformPolyCoords(*lowDetailTube1, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));

  as->root = p1;
  p1->name = "rightAngleBase";

  p1->addMPolyList(std::move(tubeList1));

  transformPolyCoords(*cap1, triple(0, 0, -t), quaternion(0));
  p1->addMPoly(std::move(cap1));
  p1->addBPoly(std::move(lowDetailTube1));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));

  auto lBracket = createBlock(triple(t, orad, l + t), triple(-orad, -orad, -t),
                              mat.density, G_BLUE2);
  auto rBracket =
      createBlock(triple(t, orad, l + t), triple(orad - t, -orad, -t),
                  mat.density, G_BLUE2);
  auto bBracket =
      createBlock(triple(2 * orad, t, l + t), triple(-orad, -orad - t, -t),
                  mat.density, G_BLUE2);
  p1->addMPoly(std::move(lBracket));
  p1->addMPoly(std::move(rBracket));
  p1->addMPoly(std::move(bBracket));

  //
  // make 2nd part
  //
  part *p2 = as->addPart(std::make_unique<part>());
  p1->name = "rightAngleTube";
  std::unique_ptr<mpoly> cap2;
  if (l2 > 0) {
    if (l2 > geomMinDim) {
      cap2 = makeRegularPrism(8, t, or2, mat.density, G_GREY2, 1);
      transformPolyCoords(*cap2, triple(0, 0, l2), quaternion(0));
      auto tubeList2 =
          makeRegularHollowPrism(8, l2, or2, t, mat.density, G_GREY2, 1);
      auto lowDetailTube2 =
          makeRegularPrism(lowDetailTubeNumSides, l2 + t - geomCollGap, or2,
                           mat.density, G_GREY2, 1);
      transformPolyCoords(*lowDetailTube2, triple(0, 0, geomCollGap),
                          quaternion(0));
      p2->addMPolyList(std::move(tubeList2));
      p2->addBPoly(std::move(lowDetailTube2));
    } else {
      cap2 = makeRegularPrism(8, l2 + t, or2, mat.density, G_GREY2, 1);
    }
  } else {
    cap2 = makeRegularPrism(8, t, orad, mat.density, G_GREY2, 1);
    auto lowDetailCap = makeRegularPrism(lowDetailTubeNumSides, t - geomCollGap,
                                         or2, mat.density, G_GREY2, 1);
    transformPolyCoords(*lowDetailCap, triple(0, 0, geomCollGap),
                        quaternion(0));
    p2->addBPoly(std::move(lowDetailCap));
  }
  p2->addMPoly(std::move(cap2));

  // c1 will have ID 2
  connector *c1 = p1->addConnector(0);
  c1->frame[2][3] = l;  // translate in the z direction by l

  // c2 will have ID 3
  connector *c2 = p2->addConnector(0);  // frame is at part origin
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI;
  jt->min(0) = -M_PI;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;

  c1 = p1->addConnector();
  c1->frame = tmatrix(M_PI / 2, 0, 0, 0, -orad - t, l / 2);
  as->addConnector(c1);  // connectorID = 0

  if (l2 < 0) l2 = 0;
  c2 = p2->addConnector();
  c2->frame = tmatrix(0, 0, 0, 0, 0, l2 + t);
  as->addConnector(c2);  // connectorID = 1

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  // these assume a circular cross-section, not polygonal
  I2 = M_PI * 0.25 * (or2 * or2 * or2 * or2 - ir2 * ir2 * ir2 * ir2);
  J2 = I2 * 2;
  A2 = M_PI * (or2 * or2 - ir2 * ir2);

  assignConnectorIDs();

  return 1;
}

int rightAngleJoint::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                        triple &trans, quaternion &rot) {
  connector *c1 = ms->getConnector(0);
  connector *c2 = ms->getConnector(1);

  triple pt1 = c1->computePosition();
  triple pt2 = c2->computePosition();

  double d1 = lf->computeD(pt1);
  double d2 = lf->computeD(pt2);

  if (c1->id == 0 || c1->id == 2) {
    // first segment
    lf->computeDeflection(d1, d2, I, I, J, A, mat.e, mat.g, trans, rot);
  } else {
    // second segment
    lf->computeDeflection(d1, d2, I2, I2, J2, A2, mat.e, mat.g, trans, rot);
  }

  return 1;
}

int rightAngleJoint::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // material
  depTab.push_back({});   // o.d.
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // length

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// rightAngleJoint2
//
//////////////////////////////////////////////////////////////////////
paramSpec *rightAngleJoint2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-aux-gearbox", "", "aux gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-diameter", "m", "outer diameter (m)", 0.0, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL},
      {"use-aux-stage", "", "use aux gearhead stage? (int)", 0, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL}};
  return specs;
}

int rightAngleJoint2::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  int useAuxStage = getParam(7)->ival ? 1 : 0;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("rightAngleJoint2::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  if (useAuxStage) {
    GET_COMPONENT(auxGbx, gearBox, 2);
  }
  GET_COMPONENT(mat, material, 3);

  if (errors) return 0;

  if (useAuxStage) {
    lim.computeLimits(&act, &auxGbx);
    lim.addStage(&gbx);
  } else {
    lim.computeLimits(&act, &gbx);
  }

  double diam = act.diameter > gbx.diameter ? act.diameter : gbx.diameter;
  if (useAuxStage && auxGbx.diameter > diam) diam = auxGbx.diameter;

  double r = diam / 2;
  double l = act.length + gbx.length + (useAuxStage ? auxGbx.length : 0);
  double ol = getParam(6)->val;  // overall length btw connectors
  double t = getParam(5)->val;
  double orad = computeOuterRadius(8, r, t);
  double ir;
  double l2;
  double or2, ir2;

  or2 = getParam(4)->val / 2;
  ir2 = or2 - t;
  if (getParam(4)->val > 2 * orad) {
    orad = or2;
    ir = ir2;
  } else
    ir = r;

  if (ol <= l / 2 + t) {
    l2 = -1;  // l2 < 0  -->  don't make 2nd tube
  } else {
    l2 = ol - l / 2 - t;  // length of 2nd section
  }

  as = std::make_unique<assembly>();

  //
  // make 1st part
  //
  part *p1 = as->addPart(std::make_unique<part>());
  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto auxGearboxPoly = useAuxStage ? createGearheadPoly(&auxGbx) : nullptr;
  auto tubeList1 =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_BLUE2, 1);
  auto cap1 = makeRegularPrism(8, t, orad, mat.density, G_BLUE2, 1);

  auto lowDetailTube1 =
      makeRoundedRectangle(orad, orad + t, l + t, mat.density, G_BLUE2);
  transformPolyCoords(*lowDetailTube1, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));
  if (useAuxStage) {
    transformPolyCoords(*auxGearboxPoly, triple(0, 0, act.length + gbx.length),
                        quaternion(0));
  }

  as->root = p1;
  p1->name = "rightAngleBase";

  p1->addMPolyList(std::move(tubeList1));

  transformPolyCoords(*cap1, triple(0, 0, -t), quaternion(0));
  p1->addMPoly(std::move(cap1));
  p1->addBPoly(std::move(lowDetailTube1));
  if (useAuxStage) p1->addMPoly(std::move(auxGearboxPoly));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));

  auto lBracket = createBlock(triple(t, orad, l + t), triple(-orad, -orad, -t),
                              mat.density, G_BLUE2);
  auto rBracket =
      createBlock(triple(t, orad, l + t), triple(orad - t, -orad, -t),
                  mat.density, G_BLUE2);
  auto bBracket =
      createBlock(triple(2 * orad, t, l + t), triple(-orad, -orad - t, -t),
                  mat.density, G_BLUE2);
  p1->addMPoly(std::move(lBracket));
  p1->addMPoly(std::move(rBracket));
  p1->addMPoly(std::move(bBracket));

  //
  // make 2nd part
  //
  part *p2 = as->addPart(std::make_unique<part>());
  p1->name = "rightAngleTube";
  std::unique_ptr<mpoly> cap2;
  if (l2 > 0) {
    if (l2 > geomMinDim) {
      cap2 = makeRegularPrism(8, t, or2, mat.density, G_GREY2, 1);
      transformPolyCoords(*cap2, triple(0, 0, l2), quaternion(0));
      auto tubeList2 =
          makeRegularHollowPrism(8, l2, or2, t, mat.density, G_GREY2, 1);
      auto lowDetailTube2 =
          makeRegularPrism(lowDetailTubeNumSides, l2 + t - geomCollGap, or2,
                           mat.density, G_GREY2, 1);
      transformPolyCoords(*lowDetailTube2, triple(0, 0, geomCollGap),
                          quaternion(0));
      p2->addMPolyList(std::move(tubeList2));
      p2->addBPoly(std::move(lowDetailTube2));
    } else {
      cap2 = makeRegularPrism(8, l2 + t, or2, mat.density, G_GREY2, 1);
    }
  } else {
    cap2 = makeRegularPrism(8, t, orad, mat.density, G_GREY2, 1);
    auto lowDetailCap = makeRegularPrism(lowDetailTubeNumSides, t - geomCollGap,
                                         or2, mat.density, G_GREY2, 1);
    transformPolyCoords(*lowDetailCap, triple(0, 0, geomCollGap),
                        quaternion(0));
    p2->addBPoly(std::move(lowDetailCap));
  }
  p2->addMPoly(std::move(cap2));

  // c1 will have ID 2
  connector *c1 = p1->addConnector(0);
  c1->frame[2][3] = l;  // translate in the z direction by l

  // c2 will have ID 3
  connector *c2 = p2->addConnector(0);  // frame is at part origin
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  jt->limits[0] = 1;
  jt->max(0) = M_PI;
  jt->min(0) = -M_PI;
  jt->dryFriction(0) = lim.dryFriction;
  jt->viscousFriction(0) = lim.damping;
  jt->inertia(0) = lim.actI;

  c1 = p1->addConnector();
  c1->frame = tmatrix(M_PI / 2, 0, 0, 0, -orad - t, l / 2);
  as->addConnector(c1);  // connectorID = 0

  if (l2 < 0) l2 = 0;
  c2 = p2->addConnector();
  c2->frame = tmatrix(0, 0, 0, 0, 0, l2 + t);
  as->addConnector(c2);  // connectorID = 1

  // these assume a circular cross-section, not polygonal
  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);

  // these assume a circular cross-section, not polygonal
  I2 = M_PI * 0.25 * (or2 * or2 * or2 * or2 - ir2 * ir2 * ir2 * ir2);
  J2 = I2 * 2;
  A2 = M_PI * (or2 * or2 - ir2 * ir2);

  assignConnectorIDs();

  return 1;
}

int rightAngleJoint2::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});  // motor
  depTab.push_back({});  // gearbox
  depTab.push_back({});  // aux gearbox
  depTab.push_back({});  // material
  depTab.push_back({});  // o.d.
  depTab.push_back({});  // wall thickness
  depTab.push_back({});  // length
  depTab.push_back({});  // use aux stage

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// prismaticBeam2M
//
//////////////////////////////////////////////////////////////////////
int prismaticBeam2M::createGeometry(handedness whichSide) {
  const component *temp;
  double ow = getParam(4)->val;
  double t = getParam(5)->val;
  double l = getParam(6)->val;
  int i, j, errors = 0;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    GET_COMPONENT(screw, leadScrew, 2);
    GET_COMPONENT(mat, material, 3);
  } else {
    logError("prismaticBeam2M::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);
  lim.adjustPowerForEfficiency(screw.efficiency);
  lim.adjustTorqueForRatio(1.0 / screw.distPerAngle, screw.maxForce,
                           screw.maxForce);

  double minIW = act.diameter;
  double motorL = gbx.length + act.length;
  if (gbx.diameter > act.diameter) minIW = gbx.diameter;
  if (l < motorL * 1.1) l = motorL * 1.1;

  if (ow - 2 * t < minIW) ow = minIW + 2 * t;

  as = makeTelescopingBeam(this, l, l - motorL, ow, t, ow, t, mat.density,
                           G_BLUE1, G_BLUE2);

  for (i = 0; i < as->numParts(); i++) {
    p1 = as->getPart(i);
    for (j = 0; j < p1->numConnectors(); j++) {
      if (p1->getConnector(j)->getConnection() &&
          p1->getConnector(j)->getConnection()->isJoint()) {
        joint *jt = (joint *)(p1->getConnector(j)->getConnection());
        jt->dryFriction(0) = lim.dryFriction;
        jt->viscousFriction(0) = lim.damping;
        jt->inertia(0) = lim.actI;
        // only one joint, so we're done
        break;
      }
    }
  }

  p1 = as->getPart(0);
  p2 = as->getPart(1);

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto screwPoly = makeRegularPrism(8, l - motorL, screw.diameter / 2,
                                    screw.massPerLength * l - motorL, G_WHITE);

  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));
  transformPolyCoords(*screwPoly, triple(0, 0, act.length + gbx.length),
                      quaternion(0));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));
  p1->addMPoly(std::move(screwPoly));

  assignConnectorIDs();

  double w1 = ow;
  double w2 = ow - t;
  double w3 = ow - 2 * t;

  w1 = w1 * w1;
  w2 = w2 * w2;
  w3 = w3 * w3;

  A1 = w1 - w2;
  A2 = w2 - w3;

  A12 = 1.0 / (1.0 / A1 + 1.0 / A2);

  w1 = w1 * w1;
  w2 = w2 * w2;
  w3 = w3 * w3;

  I1 = (w1 - w2) / 12;
  I2 = (w2 - w3) / 12;

  J1 = 2 * I1;
  J2 = 2 * I2;

  reversed = -1;

  return 1;
}

paramSpec *prismaticBeam2M::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-leadscrew", "", "leadScrew selection (int)", 0.0, NULL, NULL,
       "leadScrew"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-width", "m", "outer width (m)", 0.3, NULL, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *prismaticBeam2M::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of second joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int prismaticBeam2M::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // lead screw
  depTab.push_back({});   // material
  depTab.push_back({});   // outer width
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // length

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// prismaticBeam3M
//
//////////////////////////////////////////////////////////////////////
int prismaticBeam3M::createGeometry(handedness whichSide) {
  const component *temp;
  int i, j, errors = 0;
  double ow = getParam(4)->val;
  double t = getParam(5)->val;
  double l = getParam(6)->val;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    GET_COMPONENT(screw, leadScrew, 2);
    GET_COMPONENT(mat, material, 3);
  } else {
    logError("prismaticBeam3M::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);
  lim.adjustPowerForEfficiency(screw.efficiency);
  lim.adjustTorqueForRatio(1.0 / screw.distPerAngle, screw.maxForce,
                           screw.maxForce);

  reversed = -1;

  double minIW = act.diameter;
  double motorL = gbx.length + act.length;
  if (gbx.diameter > minIW) minIW = gbx.diameter;
  if (l < motorL * 1.1) l = motorL * 1.1;

  if (ow - 2 * t < minIW) ow = minIW + 2 * t;

  as = makeTelescopingBeam3(this, l, l - motorL, l - motorL, ow, t, ow, t,
                            mat.density, G_BLUE1, G_BLUE2, G_BLUE1);

  for (i = 0; i < as->numParts(); i++) {
    p1 = as->getPart(i);
    for (j = 0; j < p1->numConnectors(); j++) {
      if (p1->getConnector(j)->getConnection() &&
          p1->getConnector(j)->getConnection()->isJoint()) {
        joint *jt = (joint *)(p1->getConnector(j)->getConnection());
        jt->dryFriction(0) = lim.dryFriction;
        jt->viscousFriction(0) = lim.damping;
        jt->inertia(0) = lim.actI;
      }
    }
  }
  assignConnectorIDs();

  p1 = as->getPart(0);
  p2 = as->getPart(1);
  p3 = as->getPart(2);

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto screwPoly1 = makeRegularPrism(8, l - motorL, screw.diameter / 2,
                                     screw.massPerLength * l - motorL, G_WHITE);
  auto screwPoly2 = makeRegularPrism(8, l - motorL, screw.diameter / 2,
                                     screw.massPerLength * l - motorL, G_WHITE);

  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));
  transformPolyCoords(*screwPoly1, triple(0, 0, act.length + gbx.length),
                      quaternion(0));
  transformPolyCoords(*screwPoly2, triple(screw.diameter, 0, 0), quaternion(0));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));
  p1->addMPoly(std::move(screwPoly1));
  p2->addMPoly(std::move(screwPoly2));

  double w1 = ow;
  double w2 = ow - t;
  double w3 = ow - 2 * t;
  double w4 = ow - 3 * t;

  w1 = w1 * w1;
  w2 = w2 * w2;
  w3 = w3 * w3;
  w4 = w4 * w4;

  A1 = w1 - w2;
  A2 = w2 - w3;
  A3 = w3 - w4;

  A12 = 1.0 / (1.0 / A1 + 1.0 / A2);
  A23 = 1.0 / (1.0 / A2 + 1.0 / A3);
  A123 = 1.0 / (1.0 / A1 + 1.0 / A2 + 1.0 / A3);

  w1 = w1 * w1;
  w2 = w2 * w2;
  w3 = w3 * w3;
  w4 = w4 * w4;

  I1 = (w1 - w2) / 12;
  I2 = (w2 - w3) / 12;
  I3 = (w3 - w4) / 12;

  J1 = 2 * I1;
  J2 = 2 * I2;
  J3 = 2 * I3;

  return 1;
}

int prismaticBeam3M::addAdditionalIgnoredCDPairs(void) {
  p1->l->cdb->addIgnoredObject(p2->l->cdb);
  p1->l->cdb->addIgnoredObject(p3->l->cdb);
  p2->l->cdb->addIgnoredObject(p1->l->cdb);
  p2->l->cdb->addIgnoredObject(p3->l->cdb);
  p3->l->cdb->addIgnoredObject(p1->l->cdb);
  p3->l->cdb->addIgnoredObject(p2->l->cdb);

  return 1;
}

paramSpec *prismaticBeam3M::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-leadscrew", "", "leadScrew selection (int)", 0.0, NULL, NULL,
       "leadScrew"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-width", "m", "outer width (m)", 0.3, NULL, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *prismaticBeam3M::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of third joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int prismaticBeam3M::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // lead screw
  depTab.push_back({});   // material
  depTab.push_back({});   // outer width
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // length

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// prismaticTube
//
//////////////////////////////////////////////////////////////////////
int prismaticTube::createGeometry(handedness whichSide) {
  const component *temp;
  double orad = getParam(4)->val / 2;
  double t = getParam(5)->val;
  double l = getParam(6)->val;
  int i, j, errors = 0;

  if (context) {
    GET_COMPONENT(act, rotaryActuator, 0);
    GET_COMPONENT(gbx, gearBox, 1);
    GET_COMPONENT(screw, leadScrew, 2);
    GET_COMPONENT(mat, material, 3);
  } else {
    logError("prismaticTube::createGeometry");
    logPrintf("  no component context was specified!\n");
    return 0;
  }

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);
  lim.adjustPowerForEfficiency(screw.efficiency);
  lim.adjustTorqueForRatio(1.0 / screw.distPerAngle, screw.maxForce,
                           screw.maxForce);

  reversed = -1;

  double motorL = gbx.length + act.length;
  double minIW = act.diameter;
  if (gbx.diameter > act.diameter) minIW = gbx.diameter;

  double ir1 = orad - t;
  double ir2 = ir1 - t;
  double ir3 = ir2 - t;

  if (l < motorL * 1.1) l = motorL * 1.1;
  if (minIW > ir3 * 2) {
    ir3 = minIW / 2;
    ir2 = ir3 + t;
    ir1 = ir2 + t;
    orad = ir1 + t;
  }

  as = makeTelescopingTube(this, l, l - motorL, l - motorL, orad, t, 8,
                           lowDetailTubeNumSides, mat.density, G_BLUE2, G_GREY2,
                           G_BLUE2);
  for (i = 0; i < as->numParts(); i++) {
    p1 = as->getPart(i);
    for (j = 0; j < p1->numConnectors(); j++) {
      if (p1->getConnector(j)->getConnection() &&
          p1->getConnector(j)->getConnection()->isJoint()) {
        joint *jt = (joint *)(p1->getConnector(j)->getConnection());
        jt->dryFriction(0) = lim.dryFriction;
        jt->viscousFriction(0) = lim.damping;
        jt->inertia(0) = lim.actI;
      }
    }
  }

  assignConnectorIDs();

  p1 = as->getPart(0);
  p2 = as->getPart(1);
  p3 = as->getPart(2);

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto screwPoly1 = makeRegularPrism(8, l - motorL, screw.diameter / 2,
                                     screw.massPerLength * l - motorL, G_WHITE);
  auto screwPoly2 = makeRegularPrism(8, l - motorL, screw.diameter / 2,
                                     screw.massPerLength * l - motorL, G_WHITE);

  transformPolyCoords(*gearboxPoly, triple(0, 0, act.length), quaternion(0));
  transformPolyCoords(*screwPoly1, triple(0, 0, act.length + gbx.length),
                      quaternion(0));
  transformPolyCoords(*screwPoly2, triple(screw.diameter, 0, 0), quaternion(0));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));
  p1->addMPoly(std::move(screwPoly1));
  p2->addMPoly(std::move(screwPoly2));

  orad *= orad;
  ir1 *= ir1;
  ir2 *= ir2;
  ir3 *= ir3;

  A1 = M_PI * (orad - ir1);
  A2 = M_PI * (ir1 - ir2);
  A3 = M_PI * (ir2 - ir3);

  orad *= orad;
  ir1 *= ir1;
  ir2 *= ir2;
  ir3 *= ir3;

  I1 = M_PI * 0.25 * (orad - ir1);
  I2 = M_PI * 0.25 * (ir1 - ir2);
  I3 = M_PI * 0.25 * (ir2 - ir3);
  J1 = I1 * 2;
  J2 = I2 * 2;
  J3 = I3 * 2;

  A12 = 1.0 / (1.0 / A1 + 1.0 / A2);
  A23 = 1.0 / (1.0 / A2 + 1.0 / A3);
  A123 = 1.0 / (1.0 / A1 + 1.0 / A2 + 1.0 / A3);

  return 1;
}

int prismaticTube::addAdditionalIgnoredCDPairs(void) {
  p1->l->cdb->addIgnoredObject(p2->l->cdb);
  p1->l->cdb->addIgnoredObject(p3->l->cdb);
  p2->l->cdb->addIgnoredObject(p1->l->cdb);
  p2->l->cdb->addIgnoredObject(p3->l->cdb);
  p3->l->cdb->addIgnoredObject(p1->l->cdb);
  p3->l->cdb->addIgnoredObject(p2->l->cdb);

  return 1;
}

int prismaticBeam2M::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                        triple &trans, quaternion &rot) {
  connector *c0 = ms->getConnector(0), *c1 = ms->getConnector(1), *c2, *c3;
  triple tempTrans = 0;
  quaternion tempRot = 0;

  if (reversed == -1) {
    if (p2->l->parent == p1->l)
      reversed = 0;
    else
      reversed = 1;
  }

  if (c1->p == p1) {
    if (c0->id == 0)
      c2 = c1;
    else {
      c2 = c0;
      c0 = c1;
    }

    c3 = c2->getOtherConnector();

    // get the connector from the base of the other link

    double d0 = lf->computeD(c0->computePosition());
    double d3 = lf->computeD(c3->computePosition());

    lf->computeDeflection(d0, d3, I1, I1, J1, A1, mat.e, mat.g, trans, rot);

    if (reversed) {
      // also need to compute bending in overlapping section

      double d2 = lf->computeD(c2->computePosition());

      lf->computeDeflection(d2, d3, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                            mat.g, tempTrans, tempRot);
      trans += tempTrans;
      rot = rot * tempRot;
    }
  } else {
    if (c1->id == 1)
      c3 = c0;
    else {
      c3 = c1;
      c1 = c0;
    }

    // get the connector from the base of the other link
    c2 = c3->getOtherConnector();

    double d1 = lf->computeD(c1->computePosition());
    double d2 = lf->computeD(c2->computePosition());

    lf->computeDeflection(d1, d2, I2, I2, J2, A2, mat.e, mat.g, trans, rot);

    if (!reversed) {
      // compute deflection for portion of link that overlaps
      // other section of prismatic joint

      double d3 = lf->computeD(c3->computePosition());

      lf->computeDeflection(d2, d3, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                            mat.g, tempTrans, tempRot);
      trans += tempTrans;
      rot = rot * tempRot;
    }
  }

  return 1;
}

int prismaticBeam3M::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                        triple &trans, quaternion &rot) {
  connector *c0 = ms->getConnector(0), *c1 = ms->getConnector(1);
  connector *c2, *c3, *c4, *c5;
  triple tempTrans = 0;
  quaternion tempRot = 0;

  if (reversed == -1) {
    if (p2->l->parent == p3->l)
      reversed = 1;
    else
      reversed = 0;
  }

  if (c0->p == p1) {
    //////////////////////////////////////////
    // part 1
    //////////////////////////////////////////

    if (c0->id == 0) {
      c2 = c1;
    } else {
      c2 = c0;
      c0 = c1;
    }

    c3 = c2->getOtherConnector();

    double d0 = lf->computeD(c0->computePosition());
    double d3 = lf->computeD(c3->computePosition());

    lf->computeDeflection(d0, d3, I1, I1, J1, A1, mat.e, mat.g, trans, rot);
    if (reversed) {
      c5 = p3->getConnectorById(5);
      double d2 = lf->computeD(c2->computePosition());
      double d5 = lf->computeD(c5->computePosition());

      if (d2 > d0 && d5 < d2 || d2 < d0 && d5 > d2) {
        // all 3 beams overlap a bit
        lf->computeDeflection(d3, d5, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;

        lf->computeDeflection(d5, d2, I1 + I2 + I3, I1 + I2 + I3, J1 + J2 + J3,
                              A123, mat.e, mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;
      } else {
        // only p2 overlaps p1

        lf->computeDeflection(d3, d2, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;
      }
    }
  } else if (c0->p == p2) {
    //////////////////////////////////////////
    // part 2
    //////////////////////////////////////////

    if (c0->id == 4) {
      c4 = c0;
      c3 = c1;
    } else {
      c3 = c0;
      c4 = c1;
    }

    c2 = c3->getOtherConnector();
    c5 = c4->getOtherConnector();

    double d2 = lf->computeD(c2->computePosition());
    double d5 = lf->computeD(c5->computePosition());

    if (!reversed) {
      double d3 = lf->computeD(c3->computePosition());

      if (d5 > d3 && d2 < d5 || d5 < d3 && d2 > d5) {
        lf->computeDeflection(d3, d2, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, trans, rot);
        lf->computeDeflection(d2, d5, I2, I2, J2, A2, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      } else {
        lf->computeDeflection(d3, d5, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, trans, rot);
      }
    } else {
      double d4 = lf->computeD(c4->computePosition());

      if (d2 > d4 && d2 < d5 || d2 < d4 && d2 > d5) {
        lf->computeDeflection(d4, d2, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);
      } else {
        lf->computeDeflection(d4, d5, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);
        lf->computeDeflection(d5, d2, I2, I2, J2, A2, mat.e, mat.g, tempTrans,
                              tempRot);
      }
    }
  } else if (c1->p == p3) {
    //////////////////////////////////////////
    // part 3
    //////////////////////////////////////////

    if (c1->id == 1) {
      c5 = c0;
    } else {
      c1 = c0;
      c5 = c1;
    }

    c4 = c5->getOtherConnector();
    c2 = p1->getConnectorById(2);

    double d1 = lf->computeD(c1->computePosition());
    double d4 = lf->computeD(c4->computePosition());

    if (reversed) {
      lf->computeDeflection(d1, d4, I3, I3, J3, A3, mat.e, mat.g, trans, rot);
    } else {
      double d2 = lf->computeD(c2->computePosition());
      double d5 = lf->computeD(c5->computePosition());

      if (d2 > d5 && d2 < d1) {
        lf->computeDeflection(d5, d2, I1 + I2 + I3, I1 + I2 + I3, J1 + J2 + J3,
                              A123, mat.e, mat.g, trans, rot);

        lf->computeDeflection(d2, d4, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = rot * tempRot;

        lf->computeDeflection(d4, d1, I3, I3, J3, A3, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      } else {
        lf->computeDeflection(d5, d4, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);

        lf->computeDeflection(d4, d1, I3, I3, J3, A3, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      }
    }
  }

  return 1;
}

int prismaticTube::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                      triple &trans, quaternion &rot) {
  connector *c0 = ms->getConnector(0), *c1 = ms->getConnector(1);
  connector *c2, *c3, *c4, *c5;
  triple tempTrans = 0;
  quaternion tempRot = 0;

  if (reversed == -1) {
    if (p2->l->parent == p3->l)
      reversed = 1;
    else
      reversed = 0;
  }

  if (c0->p == p1) {
    //////////////////////////////////////////
    // part 1
    //////////////////////////////////////////

    if (c0->id == 0) {
      c2 = c1;
    } else {
      c2 = c0;
      c0 = c1;
    }

    c3 = c2->getOtherConnector();

    double d0 = lf->computeD(c0->computePosition());
    double d3 = lf->computeD(c3->computePosition());

    lf->computeDeflection(d0, d3, I1, I1, J1, A1, mat.e, mat.g, trans, rot);
    if (reversed) {
      c5 = p3->getConnectorById(5);
      double d2 = lf->computeD(c2->computePosition());
      double d5 = lf->computeD(c5->computePosition());

      if (d2 > d0 && d5 < d2 || d2 < d0 && d5 > d2) {
        // all 3 beams overlap a bit
        lf->computeDeflection(d3, d5, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;

        lf->computeDeflection(d5, d2, I1 + I2 + I3, I1 + I2 + I3, J1 + J2 + J3,
                              A123, mat.e, mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;
      } else {
        // only p2 overlaps p1

        lf->computeDeflection(d3, d2, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = tempRot * rot;
      }
    }
  } else if (c0->p == p2) {
    //////////////////////////////////////////
    // part 2
    //////////////////////////////////////////

    if (c0->id == 4) {
      c4 = c0;
      c3 = c1;
    } else {
      c3 = c0;
      c4 = c1;
    }

    c2 = c3->getOtherConnector();
    c5 = c4->getOtherConnector();

    double d2 = lf->computeD(c2->computePosition());
    double d5 = lf->computeD(c5->computePosition());

    if (!reversed) {
      double d3 = lf->computeD(c3->computePosition());

      if (d5 > d3 && d2 < d5 || d5 < d3 && d2 > d5) {
        lf->computeDeflection(d3, d2, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, trans, rot);
        lf->computeDeflection(d2, d5, I2, I2, J2, A2, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      } else {
        lf->computeDeflection(d3, d5, I1 + I2, I1 + I2, J1 + J2, A12, mat.e,
                              mat.g, trans, rot);
      }
    } else {
      double d4 = lf->computeD(c4->computePosition());

      if (d2 > d4 && d2 < d5 || d2 < d4 && d2 > d5) {
        lf->computeDeflection(d4, d2, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);
      } else {
        lf->computeDeflection(d4, d5, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);
        lf->computeDeflection(d5, d2, I2, I2, J2, A2, mat.e, mat.g, tempTrans,
                              tempRot);
      }
    }
  } else if (c1->p == p3) {
    //////////////////////////////////////////
    // part 3
    //////////////////////////////////////////

    if (c1->id == 1) {
      c5 = c0;
    } else {
      c1 = c0;
      c5 = c1;
    }

    c4 = c5->getOtherConnector();
    c2 = p1->getConnectorById(2);

    double d1 = lf->computeD(c1->computePosition());
    double d4 = lf->computeD(c4->computePosition());

    if (reversed) {
      lf->computeDeflection(d1, d4, I3, I3, J3, A3, mat.e, mat.g, trans, rot);
    } else {
      double d2 = lf->computeD(c2->computePosition());
      double d5 = lf->computeD(c5->computePosition());

      if (d2 > d5 && d2 < d1) {
        lf->computeDeflection(d5, d2, I1 + I2 + I3, I1 + I2 + I3, J1 + J2 + J3,
                              A123, mat.e, mat.g, trans, rot);

        lf->computeDeflection(d2, d4, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, tempTrans, tempRot);
        trans += tempTrans;
        rot = rot * tempRot;

        lf->computeDeflection(d4, d1, I3, I3, J3, A3, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      } else {
        lf->computeDeflection(d5, d4, I2 + I3, I2 + I3, J2 + J3, A23, mat.e,
                              mat.g, trans, rot);

        lf->computeDeflection(d4, d1, I3, I3, J3, A3, mat.e, mat.g, tempTrans,
                              tempRot);
        trans += tempTrans;
        rot = rot * tempRot;
      }
    }
  }

  return 1;
}

paramSpec *prismaticTube::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-leadscrew", "", "leadScrew selection (int)", 0.0, NULL, NULL,
       "leadScrew"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"out-width", "m", "outer width (m)", 0.3, NULL, NULL, NULL},
      {"wall-thick", "m", "wall thickness (m)", 0.1, NULL, NULL, NULL},
      {"length", "m", "overall-length (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *prismaticTube::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector-1", "connector to base of first joint link (??)"},
      {"connector-2", "connector to end of third joint link (??)"},
      {NULL, NULL}};
  return specs;
}

int prismaticTube::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // lead screw
  depTab.push_back({});   // material
  depTab.push_back({});   // outer diameter
  depTab.push_back({});   // wall thickness
  depTab.push_back({});   // length

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// scareElbow
//
//////////////////////////////////////////////////////////////////////
const char *scaraPartNames[] = {
    "scaraShoulder1", "scaraShoulder2", "scaraElbow1", "scaraElbow2",
    "scaraWrist1",    "scaraWrist2",    "scaraTube1",  "scaraTube2",
};

paramSpec *scaraElbow::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor-0", "", "motor selection -- joint 0 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-0", "", "gearbox selection -- joint 0 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-motor-1", "", "motor selection -- joint 1 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-1", "", "gearbox selection -- joint 1 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-motor-2", "", "motor selection -- joint 2 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-2", "", "gearbox selection -- joint 2 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "joint-to-joint length", 1.0, NULL, NULL, NULL},
      {"link-0-OD", "m", "outer-diameter (link 0) (m)", 0.5, NULL, NULL, NULL},
      {"link-0-wthick", "m", "wall thickness (link 0) (m)", 0.1, NULL, NULL,
       NULL},
      {"link-1-OD", "m", "outer-diameter (link 1) (m)", 0.5, NULL, NULL, NULL},
      {"link-1-wthick", "m", "wall thickness (link 1) (m)", 0.1, NULL, NULL,
       NULL},
      {"inv-final-jnt", "", "inverted-final-joint? (lsb)", 0.0, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *scaraElbow::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"ctx-j0-base", "connector at base of joint 0 (??)"},
      {"ctx-j0-plane", "connector on plane of joint 0 (??)"},
      {"ctx-j2-plane", "connector on plane of joint 2 (??)"},
      {"ctx-j2-base", "connector to base of joint 2 (??)"},
      {NULL, NULL}};
  return specs;
}

int scaraElbow::createScaraGeometry(double angleOffset1, double angleOffset2,
                                    double angleOffset3) {
  const component *temp;
  int errors = 0;
  int i;
  int inverted = (getParam(12)->ival) & 1;
  double angleOffset[3];

  angleOffset[0] = angleOffset1;
  angleOffset[1] = angleOffset2;
  angleOffset[2] = angleOffset3;

  if (context) {
    GET_COMPONENT(act[0], rotaryActuator, 0);
    GET_COMPONENT(gbx[0], gearBox, 1);
    GET_COMPONENT(act[1], rotaryActuator, 2);
    GET_COMPONENT(gbx[1], gearBox, 3);
    GET_COMPONENT(act[2], rotaryActuator, 4);
    GET_COMPONENT(gbx[2], gearBox, 5);
    GET_COMPONENT(mat, material, 6);
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("scaraElbow::createGeometry");
      logPrintf("  component context required.\n");
    }
    errors++;
  }

  if (errors) return 0;

  double rad[3];  // radius of each actuator/joint housing
  double l[3];    // overall length
  double l2[3];   // length of base half of housing

  for (i = 0; i < 3; i++) {
    lim[i].computeLimits(&act[i], &gbx[i]);
    rad[i] = act[i].diameter > gbx[i].diameter ? act[i].diameter / 2
                                               : gbx[i].diameter / 2;
    l[i] = act[i].length + gbx[i].length;
  }

  // l is overall length of the joint housing
  if (l[0] < getParam(8)->val * 1.1) l[0] = getParam(8)->val * 1.1;
  if (l[1] < (getParam(8)->val + getParam(10)->val) * 1.1) {
    l[1] = (getParam(8)->val + getParam(10)->val) * 1.1;
  }
  if (l[2] < getParam(10)->val * 1.1) l[2] = getParam(10)->val * 1.1;

  // l2 is the length of the base portion of the housing
  l2[0] = l[0] - getParam(8)->val / 2;
  l2[1] = l[1] / 2;
  l2[2] = getParam(10)->val / 2;

  as = std::make_unique<assembly>();

  connector *cn0[2], *cn1[2];

  for (i = 0; i < 3; i++) {
    double r = rad[i];
    // compute the required wall thickness
    // we'll pick 0.1 degrees as the acceptable deflection when the
    // actuator is producing maximum torque; this is applied over half
    // the actuator.  (i.e. integrated over l/2)
    // the relevant formulae are:
    //    J = M_PI*0.5*(or*or*or*or - ir*ir*ir*ir);
    //    deflection = (l/2)*J*mat.g*maxTorque()
    //    deflection = M_PI/1800.0;
    //
    // these equations are combined and solved for orad (outer radius).
#if 0
    double len = l[i];
    double orad = pow(1/(450.0+len*lim[i]._maxTorque*mat.g) + r*r*r*r, 0.25);
    double t = or-r;
    if (t < 0.001) t = 0.001;
#endif
    double t = getParam(9)->val;
    if (getParam(11)->val > t) t = getParam(11)->val;

    double orad = computeOuterRadius(8, r, t);
#if 0
    logPrintf("l: %.3f\n", len);
    logPrintf("l2: %.3f\n", l2[i]);
    logPrintf("r: %.3f\n", r);
    logPrintf("or: %.3f\n", orad);
    logPrintf("t: %.3f\n", t);
#endif
    auto motorPoly = createMotorPoly(&act[i]);
    auto gearboxPoly = createGearheadPoly(&gbx[i]);

    auto tubeList1 =
        makeRegularHollowPrism(8, l2[i], orad, t, mat.density, G_PURPLE1, 1);
    auto tubeList2 = makeRegularHollowPrism(8, l[i] - l2[i], orad, t,
                                            mat.density, G_PURPLE2, 1);
    auto cap1 = makeRegularPrism(8, t, r, mat.density, G_PURPLE1, 1);
    auto cap2 = makeRegularPrism(8, t, r, mat.density, G_PURPLE2, 1);

    auto lowDetailTube1 =
        makeRegularPrism(lowDetailTubeNumSides, l2[i] - geomCollGap, orad,
                         mat.density, G_PURPLE1, 1);
    auto lowDetailTube2 = makeRegularPrism(lowDetailTubeNumSides, l[i] - l2[i],
                                           orad, mat.density, G_PURPLE2, 1);

    transformPolyCoords(*cap2, triple(0, 0, l[i] - t), quaternion(0));
    transformPolyCoords(*gearboxPoly, triple(0, 0, act[i].length),
                        quaternion(0));

    part *p1 =
        as->addPart(std::make_unique<part>());  // p1 is the lower portion
    part *p2 =
        as->addPart(std::make_unique<part>());  // p2 is the upper portion

    p1->name = scaraPartNames[i * 2];
    p2->name = scaraPartNames[i * 2 + 1];

    if (i == 0) as->root = p1;

    //
    // add polyhedrons to p1
    //
    p1->addMPolyList(std::move(tubeList1));

    p1->addMPoly(std::move(motorPoly));
    p1->addMPoly(std::move(gearboxPoly));
    p1->addMPoly(std::move(cap1));
    p1->addBPoly(std::move(lowDetailTube1));

    //
    // add polyhedrons to p2
    //
    transformPolyListCoords(tubeList2, triple(0, 0, l2[i]), quaternion(0));
    p2->addMPolyList(std::move(tubeList2));

    p2->addMPoly(std::move(cap2));
    transformPolyCoords(*lowDetailTube2, triple(0, 0, l2[i]), quaternion(0));
    p2->addBPoly(std::move(lowDetailTube2));

    //
    // make connectors for joint
    //
    connector *c1 = p1->addConnector(0);
    c1->frame = tmatrix(0, 0, 0, 0, 0, l2[i]);

    connector *c2 = p2->addConnector(0);
    c2->frame = tmatrix(0, 0, 0, 0, 0, l2[i]);

    joint *jt = joint::create(c1, c2, i, joint::REVOLUTE, errors, this);
    jt->limits[0] = 1;
    jt->max(0) = 2 * M_PI + angleOffset[i];
    jt->min(0) = -2 * M_PI + angleOffset[i];
    jt->dryFriction(0) = lim[i].dryFriction;
    jt->viscousFriction(0) = lim[i].damping;
    jt->inertia(0) = lim[i].actI;

    //
    // make connectors for right attachments to other parts
    //

    switch (i) {
      case 0:
        // connector at base of joint
        c1 = p1->addConnector();
        c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
        as->addConnector(c1);

        // connector on plane of joint
        c1 = p1->addConnector();
        c1->frame = tmatrix(0, -M_PI / 2, 0, -orad, 0, l2[i]);
        as->addConnector(c1);

        // connector on plane of joint, for attachment to tube[0]
        c2 = p2->addConnector();
        c2->frame = tmatrix(0, M_PI / 2, 0, orad, 0, l2[i]);
        cn0[0] = c2;

        break;

      case 1:
        // connector on plane of joint, for attachment to tube[0]
        c1 = p1->addConnector();
        c1->frame = tmatrix(0, -M_PI / 2, 0, -orad, 0, getParam(8)->val / 2);
        cn0[1] = c1;

        // connector on plane of joint, for attachment to tube[1]
        c2 = p2->addConnector();
        c2->frame =
            tmatrix(0, -M_PI / 2, 0, orad, 0, l[i] - getParam(10)->val / 2);
        cn1[0] = c2;

        break;

      case 2:
        // connector on plane of joint, for attachment to tube[1]
        c1 = p1->addConnector();
        cn1[1] = c1;
        if (inverted) {
          c1->frame = tmatrix(0, -M_PI / 2, M_PI, -orad, 0, l2[i]);
        } else {
          c1->frame = tmatrix(0, M_PI / 2, 0, -orad, 0, l2[i]);
        }

        c2 = p2->addConnector();
        c2->frame = tmatrix(0, M_PI / 2, 0, orad, 0, l2[i]);
        as->addConnector(c2);

        c1 = p2->addConnector();  // was p1
        c1->frame = tmatrix(0, 0, 0, 0, 0, l[i]);
        as->addConnector(c1);
        break;
    }
  }

  l[0] = getParam(7)->val - (rad[0] + rad[1]);
  l[1] = getParam(7)->val - (rad[1] + rad[2]);
  rad[0] = getParam(8)->val / 2;
  rad[1] = getParam(10)->val / 2;
  l2[0] = getParam(9)->val;
  l2[1] = getParam(11)->val;

  // logPrintf("tubes:\n");
  for (i = 0; i < 2; i++) {
#if 0
    logPrintf(" l = %.3f\n", l[i]);
    logPrintf(" r = %.3f\n", rad[i]);
    logPrintf(" t = %.3f\n", l2[i]);
#endif
    auto tubeList =
        makeRegularHollowPrism(8, l[i], rad[i], l2[i], mat.density, G_GREY1, 1);
    auto lowDetailTube =
        makeRegularPrism(lowDetailTubeNumSides, l[i] - geomCollGap * 2, rad[i],
                         mat.density, G_GREY1, 1);
    transformPolyCoords(*lowDetailTube, triple(0, 0, geomCollGap),
                        quaternion(0));

    tube[i] = as->addPart(std::make_unique<part>());
    tube[i]->name = scaraPartNames[6 + i];
    tube[i]->addMPolyList(std::move(tubeList));

    tube[i]->addBPoly(std::move(lowDetailTube));
    connector *c1 = tube[i]->addConnector(0);
    c1->frame = tmatrix(0, 0, 0, 0, 0, 0);

    connector *c2 = tube[i]->addConnector(0);
    c2->frame = tmatrix(0, 0, 0, 0, 0, l[i]);

    connection::create(cn0[i], c1, 0, errors);
    connection::create(c2, cn1[i], 1, errors);

    double w1 = rad[i];
    double w2 = rad[i] - 2 * l2[i];

    w1 *= w1;
    w2 *= w2;

    A[i] = M_PI * (w1 - w2);
    w1 *= w1;
    w2 *= w2;

    I[i] = M_PI * 0.25 * (w1 - w2);
    J[i] = 2 * I[i];
  }

  assignConnectorIDs();

  reversed = -1;

  return (errors == 0);
}

int scaraElbow::createGeometry(handedness whichSide) {
  return createScaraGeometry(0.0, 0.0, 0.0);
}

int scaraElbow::postInstantiationInit(void) {
  if (tube[0]->l->parent == tube[1]->l) {
    reversed = 0;
  } else if (tube[1]->l->parent == tube[0]->l) {
    reversed = 1;
    // need to swap components around
    rotaryActuator actTemp = act[0];
    act[0] = act[2];
    act[2] = actTemp;

    gearBox gbxTemp = gbx[0];
    gbx[0] = gbx[2];
    gbx[2] = gbxTemp;

  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("scaraElbow::postInstantiationInit");
      logPrintf("  can't determine joint order.\n");
    }
    return 0;
  }

  return 1;
}

int scaraElbow::computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                   triple &trans, quaternion &rot) {
  connector *c0 = ms->getConnector(0), *c1;
  int i;

  if (c0->p->l == tube[0]->l)
    i = 0;
  else if (c0->p->l == tube[1]->l)
    i = 1;
  else {
    trans = 0;
    rot = 0;
    return 1;
  }

  c0 = tube[i]->getConnector(0);
  c1 = tube[i]->getConnector(1);
  double d0 = lf->computeD(c0->computePosition());
  double d1 = lf->computeD(c1->computePosition());
  if (d1 < d0) {
    double temp = d0;
    d0 = d1;
    d1 = temp;
  }

  lf->computeDeflection(d0, d1, I[i], I[i], J[i], A[i], mat.e, mat.g, trans,
                        rot);
  return 1;
}

int scaraElbow::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  // add entries to dep table
  depTab.push_back({});   // motor 0
  depTab.push_back({0});  // gearbox 0 depends on motor (param 0)
  depTab.push_back({});   // motor 1
  depTab.push_back({2});  // gearbox 1 depends on motor (param 2)
  depTab.push_back({});   // motor 2
  depTab.push_back({4});  // gearbox 2 depends on motor (param 4)
  depTab.push_back({});   // material
  depTab.push_back({});   // joint-to-joint length
  depTab.push_back({});   // link 0 OD
  depTab.push_back({});   // link 0 wall thickness
  depTab.push_back({});   // link 1 OD
  depTab.push_back({});   // overall width

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// scaraElbow2
//
//////////////////////////////////////////////////////////////////////
paramSpec *scaraElbow2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor-0", "", "motor selection -- joint 0 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-0", "", "gearbox selection -- joint 0 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-motor-1", "", "motor selection -- joint 1 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-1", "", "gearbox selection -- joint 1 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-motor-2", "", "motor selection -- joint 2 (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-2", "", "gearbox selection -- joint 2 (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"length", "m", "joint-to-joint length", 1.0, NULL, NULL, NULL},
      {"link-0-OD", "m", "outer-diameter (link 0) (m)", 0.5, NULL, NULL, NULL},
      {"link-0-wthick", "m", "wall thickness (link 0) (m)", 0.1, NULL, NULL,
       NULL},
      {"link-1-OD", "m", "outer-diameter (link 1) (m)", 0.5, NULL, NULL, NULL},
      {"link-1-wthick", "m", "wall thickness (link 1) (m)", 0.1, NULL, NULL,
       NULL},
      {"inv-final-jnt", "", "inverted-final-joint? (lsb)", 0.0, NULL, NULL,
       NULL},
      {"joint-0-off", "deg", "joint angle offset (joint 0, deg)", 0.0, NULL,
       NULL, NULL},
      {"joint-1-off", "deg", "joint angle offset (joint 1, deg)", 0.0, NULL,
       NULL, NULL},
      {"joint-2-off", "deg", "joint angle offset (joint 2, deg)", 0.0, NULL,
       NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int scaraElbow2::createGeometry(handedness whichSide) {
  return scaraElbow::createScaraGeometry(getParam(13)->val, getParam(14)->val,
                                         getParam(15)->val);
}

//////////////////////////////////////////////////////////////////////
//
// driveMotor
//
//////////////////////////////////////////////////////////////////////
int driveMotor::createGeometry(module::handedness which) {
  // the only difference between driveMotor and inlineRevolute2 is that
  // the driveMotor has no joint limits, while inlineRevolute2 does.
  // thus, we can call inlineRevolute2::createGeometry, and then find
  // the connector for the joint and set limits to 0.

  if (inlineRevolute2::createGeometry(which)) {
    // look through all parts in the assembly
    for (int i = 0; i < as->numParts(); i++) {
      part *p = as->getPart(i);

      // look through all connectors until we find the one with a
      // rotating connection
      for (int j = 0; j < p->numConnectors(); j++) {
        connection *cc = p->getConnector(j)->getConnection();
        if (cc && cc->isJoint()) {
          // set limits to 0 and exit the loop
          ((joint *)cc)->limits[0] = 0;
          i = as->numParts();
          break;
        }
      }
    }
  } else {
    if (verboseLevel >= SO_ERRORS) {
      logError("driveMotor::createGeometry");
      logPrintf("  hollowTube::createGeometry() failed.\n");
    }
    return 0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// genericJoint
//
//////////////////////////////////////////////////////////////////////
genericJoint::genericJoint(void) { _numConnectors = 0; }

genericJoint::~genericJoint(void) {}

int genericJoint::createGeometry(handedness which) {
  int i, j;
  const component *temp;
  part *p[2];
  int errors = 0;

  GET_COMPONENT(geo[0], fileGeometry, 0);
  GET_COMPONENT(geo[1], fileGeometry, 1);

  // figure out what to do about the actuator
  switch (getParam(6)->ival) {
    case 0:
      /* passive joint */
      useAuxGbx = 0;
      passive = 1;
      break;
    case 1:
      /* one-stage gearbox */
      useAuxGbx = 0;
      passive = 0;
      break;
    case 2:
      /* two-stage gearbox */
      useAuxGbx = 1;
      passive = 0;
      break;
    default:
      logError("genericJoint::createGeometry");
      logPrintf("  joint mode (7th) parameter must be one of the following:\n");
      logPrintf("    0 - passive joint\n");
      logPrintf("    1 - one-stage geared joint\n");
      logPrintf("    2 - two-stage geared joint\n");
      errors = 1;
  }

  amin = getParam(9)->val;
  amax = getParam(10)->val;

  if (!passive) {
    GET_COMPONENT(act, rotaryActuator, 2);
    GET_COMPONENT(gbx, gearBox, 3);
    GET_COMPONENT(mat, material, 5);
    if (useAuxGbx) {
      GET_COMPONENT(auxGbx, gearBox, 4);
      lim.computeLimits(&act, &auxGbx);
      lim.addStage(&gbx);
    } else {
      auxGbx = gbx;
      lim.computeLimits(&act, &gbx);
    }
  }

  if (errors) {
    logError("genericJoint::createGeometry");
    logPrintf("  failed to read 1 or more components\n");
    return 0;
  }

  as = std::make_unique<assembly>();

  //
  // create parts and add geometry
  //
  for (j = 0; j < 2; j++) {
    p[j] = as->addPart(std::make_unique<part>());

    if (geo[j].mpolys) {
      for (i = 0; i < isize(*geo[j].mpolys); i++) {
        p[j]->addMPoly(std::make_unique<mpoly>(*(*geo[j].mpolys)[i]));
      }
    } else {
      logError("genericJoint::createGeometry");
      logPrintf("  geometry component does not have an mpoly list\n");
      return 0;
    }

    if (geo[j].bpolys) {
      for (i = 0; i < isize(*geo[j].bpolys); i++) {
        p[j]->addBPoly(std::make_unique<mpoly>(*(*geo[j].bpolys)[i]));
      }
    }

    if (geo[j].dpolys) {
      for (i = 0; i < isize(*geo[j].dpolys); i++) {
        p[j]->addDPoly(std::make_unique<mpoly>(*(*geo[j].dpolys)[i]));
      }
    }

    if (geo[j].frames) {
      for (i = 0; i < isize(*geo[j].frames); i++) {
        connector *c = p[j]->addConnector(i);
        c->frame = (*geo[j].frames)[i];
      }
    } else {
      logError("genericJoint::createGeometry");
      logPrintf("  part %d must have at least 1 frame defined\n");
      return 0;
    }
  }

  //
  // get connectors for joints
  //

  int cidx1 = getParam(7)->ival;
  int cidx2 = getParam(8)->ival;

  if (cidx1 < 0) cidx1 = 0;
  if (cidx1 > p[0]->numConnectors() - 1) cidx1 = p[0]->numConnectors() - 1;

  if (cidx2 < 0) cidx2 = 0;
  if (cidx2 > p[1]->numConnectors() - 1) cidx2 = p[1]->numConnectors() - 1;

  connector *c1 = p[0]->getConnector(cidx1);
  connector *c2 = p[1]->getConnector(cidx2);

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  if (amin < amax) {
    jt->limits[0] = 1;
    jt->min(0) = amin * DEG2RAD;
    jt->max(0) = amax * DEG2RAD;
  } else {
    jt->limits[0] = 0;
  }
  if (passive) {
    jt->dryFriction(0) = 0;
    jt->viscousFriction(0) = 0;
    jt->inertia(0) = 0;
  } else {
    jt->dryFriction(0) = lim.dryFriction;
    jt->viscousFriction(0) = lim.damping;
    jt->inertia(0) = lim.actI;
  }

  as->root = p[0];

  for (j = 0; j < 2; j++) {
    for (i = 0; i < p[j]->numConnectors(); i++) {
      connector *c = p[j]->getConnector(i);
      if (!c->getConnection()) {
        logPrintf("*** adding part %d connector %d\n", j, i);
        as->addConnector(c);
      }
    }
  }

  assignConnectorIDs();
  _numConnectors = isize(as->connectors);

  // the last one has null pointers
  specs.assign(_numConnectors + 1, {NULL, NULL});
  specNames.resize(_numConnectors);
  for (i = 0; i < _numConnectors; i++) {
    specNames[i] = "connector " + std::to_string(i);
    specs[i].name = specNames[i].c_str();

    if (getConnector(i)->p == p[0]) {
      specs[i].description = "connector to part 1\n";
    } else {
      specs[i].description = "connector to part 2\n";
    }
  }

  return 1;
}

paramSpec *genericJoint::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-geometryFile1", "", "fileGeometry selection for part 1 (int)", 0.0,
       NULL, NULL, "fileGeometry"},
      {"sel-geometryFile2", "", "fileGeometry selection for part 2 (int)", 0.0,
       NULL, NULL, "fileGeometry"},
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-aux-gearbox", "", "aux gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 0.0, NULL, NULL,
       "material"},
      {"actuation-mode", "", "0=passive, 1=1-stage, 2=2-stage", 0.0, NULL, NULL,
       NULL},
      {"frame-idx-1", "", "index for part 1 joint frame (int)", 0.0, NULL, NULL,
       NULL},
      {"frame-idx-2", "", "index for part 2 joint frame (int)", 0.0, NULL, NULL,
       NULL},
      {"joint-min", "deg", "joint min angle (deg)", -180.0, NULL, NULL, NULL},
      {"joint-max", "deg", "joint max angle (deg)", 180.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *genericJoint::getConnectorSpec(void) const {
  return dataOrNull(specs);
}

int genericJoint::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // geometry 1
  depTab.push_back({});   // geometry 2
  depTab.push_back({});   // motor
  depTab.push_back({2});  // gearbox depends on motor (param 2)
  depTab.push_back({});   // aux gearbox
  depTab.push_back({});   // material
  depTab.push_back({});   // use aux gearbox? passive?
  depTab.push_back({});   // frame 1
  depTab.push_back({});   // frame 2
  depTab.push_back({});   // joint angle min
  depTab.push_back({});   // joint angle max

  return 1;
}
