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
//   $Id: joints.cxx,v 1.12 2002/05/21 21:59:48 underdog Exp $
//
// Change history:
//   $Log: joints.cxx,v $
//   Revision 1.12  2002/05/21 21:59:48  underdog
//   (elbowJoint):
//   added paramSpec and connectorSpec
//
//   Revision 1.11  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <linkForce.h>
#include <joints.h>
#include <components.h>
#include <dynoCollision.h>

DEFINE_CLASS_ID(nonComponentJoint);
DEFINE_CLASS_ID(elbowJoint);
DEFINE_CLASS_ID(offsetRevolute);
DEFINE_CLASS_ID(inlineRevolute);
DEFINE_CLASS_ID(dualArmBase);
DEFINE_CLASS_ID(prismaticBeam2);
DEFINE_CLASS_ID(prismaticBeam3);
DEFINE_CLASS_ID(bushJoint);

#ifdef OBSOLETE
void jointModule::computeConnectorForces(int whichConn, int whichJoint,
                                         double gf) {
  connector *c = getConnector(whichConn);
  joint *jt = getJoint(whichJoint);

  //  computeConnectorForces
}

void jointModule::computeConnectorForces(const triple &jointPos,
                                         const triple &jointAxis,
                                         double jointTorque, double jointForce,
                                         const triple &connPos,
                                         triple &connForce,
                                         triple &connTorque) {
  /*
  triple l = connPos - jointPos;
  triple cp =  jointAxis ^ l;
  double r = abs(cp);

  connTorque = jointTorque + l ^ (jointForce * jointAxis);
  connForce = jointForce + jointTorque * cp/(r*r);
  */
}
#endif

paramSpec *elbowJoint::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"width", "m", "box width  (m)", 0.2, NULL, NULL, NULL},
      {"height", "m", "box height (m)", 0.2, NULL, NULL, NULL},
      {"length", "m", "box length (m)", 0.5, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *elbowJoint::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"ctx-base", "connector to joint (ELBOW_BASE)"},
      {"ctx-tip", "connector from joint (ELBOW_TIP)"},
      {NULL, NULL}};
  return specs;
}

int elbowJoint::createGeometry(handedness which) {
  as = makeElbowJoint(this, getParam(0)->val, getParam(1)->val,
                      getParam(2)->val, 400, G_GREEN1, G_GREEN2);
  assignConnectorIDs();

  return 1;
}

paramSpec *inlineRevolute::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"width", "m", "box width  (m)", 0.2, NULL, NULL, NULL},
      {"height", "m", "box height (m)", 0.2, NULL, NULL, NULL},
      {"length", "m", "box length (m)", 0.5, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *inlineRevolute::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"ctx1", "connector to joint"},
                                  {"ctx2", "connector from joint"},
                                  {NULL, NULL}};
  return specs;
}

int inlineRevolute::createGeometry(handedness which) {
  int error = 0;
  as = std::make_unique<assembly>();
  part *p1 = as->addPart(createBlockPart(
      triple(getParam(0)->val, getParam(1)->val, getParam(2)->val / 2.0), 400,
      G_GREY1));
  part *p2 = as->addPart(createBlockPart(
      triple(getParam(0)->val, getParam(1)->val, getParam(2)->val / 2.0), 400,
      G_GREY2));

  connector *c1 = p1->getConnector(1);
  connector *c2 = p2->getConnector(0);
  c2->rotate(tmatrix::y, -M_PI);

  joint *jt = joint::create(c1, c2, 0, joint::REVOLUTE, error, this);
  if (error) {
    logError("inlineRevolute::createGeometry");
    logPrintf("  error creating joint\n");
    return 0;
  }
  jt->limits[0] = 1;
  jt->min(0) = -M_PI;
  jt->max(0) = M_PI;

  as->addConnector(p1->getConnector(0));
  as->addConnector(p2->getConnector(1));
  as->root = p1;
  assignConnectorIDs();

  return 1;
}

paramSpec *dualArmBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"size", "m", "size of the base (m)", 0.5, NULL, NULL, NULL},
      {"tool-size", "m", "size of the third connector's part (m)", 0.1, NULL,
       NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int dualArmBase::createGeometry(handedness which) {
  int error = 0;
  as = std::make_unique<assembly>();

  // create first block
  part *p1 = as->addPart(createBlockPart(
      triple(getParam(0)->val, getParam(0)->val, getParam(0)->val), 400,
      G_GREY1));

  // create second block
  part *p2 = as->addPart(createBlockPart(
      triple(getParam(0)->val, getParam(0)->val, getParam(1)->val), 400,
      G_GREY2));

  connector *c2 = p2->addConnector(2);
  c2->frame = tmatrix(0, -M_PI / 2.0, 0, getParam(0)->val,
                      getParam(0)->val / 2.0, getParam(1)->val / 2.0);

  joint *jt =
      joint::create(p1->getConnector(1), c2, 0, joint::REVOLUTE, error, this);

  if (error) {
    logError("dualArmBase::createGeometry");
    logPrintf("  error creating joint\n");
    return 0;
  }

  as->addConnector(p1->getConnector(0));
  as->addConnector(p2->getConnector(0));
  as->addConnector(p2->getConnector(1));

  if (which == module::LEFT) {
    p1->getConnector(0)->rotate(tmatrix::z, M_PI);
    p2->getConnector(0)->rotate(tmatrix::z, M_PI);
    p2->getConnector(1)->rotate(tmatrix::z, M_PI);
  }
  as->root = p1;
  assignConnectorIDs();

  return 1;
}

paramSpec *prismaticBeam2::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "length (m)", 1.0, NULL, NULL, NULL},
      {"width", "m", "outer width (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int prismaticBeam2::createGeometry(handedness which) {
  as = makeTelescopingBeam(this, getParam(0)->val, getParam(0)->val,
                           getParam(1)->val, getParam(1)->val * 0.05,
                           getParam(1)->val, getParam(1)->val * 0.05, 2700,
                           G_BLUE1, G_BLUE2);

  return 1;
}

paramSpec *prismaticBeam3::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "length of each part (m)", 1.0, NULL, NULL, NULL},
      {"width", "m", "outer width (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int prismaticBeam3::createGeometry(handedness which) {
  as = makeTelescopingBeam3(
      this, getParam(0)->val, getParam(0)->val, getParam(0)->val,
      getParam(1)->val, getParam(1)->val * 0.1, getParam(1)->val,
      getParam(1)->val * 0.1, 2700, G_BLUE1, G_BLUE2, G_BLUE1);
  p1 = as->getPart(0);
  p3 = as->getPart(2);

  assignConnectorIDs();

  return 1;
}

int prismaticBeam3::addAdditionalIgnoredCDPairs(void) {
  p1->l->cdb->addIgnoredObject(p3->l->cdb);
  p3->l->cdb->addIgnoredObject(p1->l->cdb);

  return 1;
}

paramSpec *bushJoint::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"size", "m", "length of the last part (m)", 0.5, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int bushJoint::createGeometry(handedness which) {
  int error1 = 0, error2 = 0;

  double size = getParam(0)->val;
  as = makeElbowJoint(this, size / 8, size / 8, size / 32, 400, G_BLUE2,
                      G_GREEN1);
  auto as2 = makeElbowJoint(this, size / 8, size / 8, size / 32, 400, G_BLUE2,
                            G_GREEN1);
  auto ownedBeam =
      createBlockPart(triple(size / 8, size / 8, size), 400, G_BLUE1);
  part *beam = ownedBeam.get();

  as->root = as->getPart(0);

  connector *c = beam->addConnector();
  c->frame = beam->getConnector(1)->frame;
  c->rotate(tmatrix::x, M_PI / 4.0);
  beam->getConnector(1)->rotate(tmatrix::x, -M_PI / 4.0);

  as2->getConnector(0)->rotate(tmatrix::x, M_PI);
  as2->getConnector(0)->rotate(tmatrix::z, M_PI / 2);
  connection::create(as->getConnector(1), as2->getConnector(0), 0, error1,
                     this);
  beam->getConnector(0)->rotate(tmatrix::x, M_PI);
  connection::create(as2->getConnector(1), beam->getConnector(0), 1, error2,
                     this);

  if (error1 || error2) {
    logError("bushJoint::createGeometry");
    logPrintf("  error creating connections");
    return 0;
  }
  as->merge(as2.get());
  as->addPart(std::move(ownedBeam));

  connector *baseConnector = as->getConnector(0);
  as->connectors.clear();
  as->addConnector(baseConnector);
  as->addConnector(beam->getConnector(1));
  as->addConnector(beam->getConnector(2));
  assignConnectorIDs();

  return 1;
}
