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
//   $Id: tether.cxx,v 1.14 2001/12/13 21:45:26 xrayjones Exp $
//
// Change history:
//   $Log: tether.cxx,v $
//   Revision 1.14  2001/12/13 21:45:26  xrayjones
//   Fixing bugs found by Insure
//
//   Revision 1.13  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop

#include <tether.h>
#include <d2kSimulator.h>
#include <dynoConstraint.h>

DEFINE_CLASS_ID(tetherModule);
DEFINE_CLASS_ID(tetherAnchor);

std::vector<std::vector<int>> tetherModule::depTab;

paramSpec *tetherModule::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 1.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearhead", "", "gearhead selection (int)", 1.0, NULL, NULL,
       "gearBox"},
      {"sel-material", "", "material selection (int)", 1.0, NULL, NULL,
       "material"},
      {"diameter", "m", "reel diameter (m)", 0.5, NULL, NULL, NULL},
      {"width", "m", "reel width (m)", 0.3, NULL, NULL, NULL},
      {"thickness", "m", "plate thickness (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *tetherModule::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to tether"},
                                  {NULL, NULL}};
  return specs;
}

int tetherModule::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  double t = getParam(5)->val;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("tetherModule::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  GET_COMPONENT(mat, material, 2);

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;

  if (getParam(3)->val / 2 > r) r = getParam(3)->val / 2;
  if (getParam(4)->val > l) l = getParam(4)->val;

  double orad = computeOuterRadius(8, r, t);
  double d = getParam(5)->val + (t + orad) * 1.001;

  auto motorPoly = createMotorPoly(&act);
  auto gearboxPoly = createGearheadPoly(&gbx);
  auto tubeList =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_YELLOW1, 1);
  auto cap1 = makeRoundedRectangle(orad, d, t, mat.density, G_ORANGE2);
  auto cap2 = makeRoundedRectangle(orad, d, t, mat.density, G_ORANGE2);
  auto bracket = createBlock(triple(2 * orad, t, l), triple(-orad, -d, 0),
                             mat.density, G_ORANGE2);

  auto lowDetailTube =
      makeRegularPrism(lowDetailTubeNumSides, l - geomCollGap * 2, orad,
                       mat.density, G_YELLOW1, 1);
  transformPolyCoords(*lowDetailTube, triple(0, 0, geomCollGap), quaternion(0));

  transformPolyCoords(*cap1, triple(0, 0, l), quaternion(0));
  transformPolyCoords(*cap2, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(*motorPoly, triple(0, 0, gbx.length), quaternion(0));

  as = std::make_unique<assembly>();
  part *p1 = as->addPart(std::make_unique<part>());
  part *p2 = as->addPart(std::make_unique<part>());

  p1->name = "tetherReel";
  p2->name = "tetherReelBracket";
  reelBase = p2;
  as->root = p1;

  p1->addMPolyList(std::move(tubeList));
  p1->addBPoly(std::move(lowDetailTube));
  p1->addMPoly(std::move(gearboxPoly));
  p1->addMPoly(std::move(motorPoly));

  p2->addMPoly(std::move(cap1));
  p2->addMPoly(std::move(cap2));
  p2->addMPoly(std::move(bracket));

  connector *c1 = p1->addConnector(0);
  c1->frame = tmatrix(0, 0, 0, 0, 0, 0);

  connector *c2 = p2->addConnector(0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, 0);
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  reel = joint::create(c1, c2, 0, joint::REVOLUTE, errors, this);
  reel->limits[0] = 0;
  reel->inertia(0) = lim.actI;
  reel->viscousFriction(0) = lim.damping;
  reel->dryFriction(0) = lim.dryFriction;

  c2 = p2->addConnector();
  c2->frame = tmatrix(M_PI / 2, 0, 0, 0, -d, l / 2);
  as->addConnector(c2);

  partPt = triple(0, orad, l / 2);
  assignConnectorIDs();

  return (errors == 0);
}

int tetherModule::initializeDependencyTable(void) {
  if (isize(depTab) > 0) return 0;

  depTab.push_back({});   // motor
  depTab.push_back({0});  // gearbox depends on motor (param 0)
  depTab.push_back({});   // material

  return 1;
}

int tetherModule::postInstantiationInit(void) {
  // compute the link coords of the attachment point
  bodyPt = reelBase->convertToLinkCoords(partPt);
  tc = NULL;
  return 1;
}

int tetherModule::addDynamicConstraints(void) {
  auto constraint = std::make_unique<tetherConstraint>(
      reelBase->l, bodyPt, getBodyPt(), reel, r, reelBase);
  tc = reel->mech->ds->addObject(std::move(constraint));
  if (!tc) {
    logError("tetherModule::addDynamicConstraints");
    logPrintf("  couldn't add the tetherConstraint.\n");
    return 0;
  }
  detach();
  return 1;
}

void tetherModule::setLength(double l) { tc->setLength(l); }

double tetherModule::getLength(void) const { return tc->length(); }

void tetherModule::detach(void) { tc->setLength(-1); }

void tetherModule::setAnchor(const triple &pt, int setLength) {
  if (setLength) {
    tc->setAnchor(pt);
  } else {
    tc->anchorPt = pt;
  }
}

triple tetherModule::getTetherDirection(void) const {
  return normalize(tc->anchorPt - getBodyPt());
}

//######################################################################
//
// tetherAnchor
//
//######################################################################

tetherAnchor::tetherAnchor(void) {
  length = -1;
  useImpulses = 1;
  chainIndex = 0;
  linkIndex = -1;
  tc = NULL;
}

int tetherAnchor::readParams(paramParser *p) {
  int retval = d2kComponent::readParams(p);

  retval &= p->GET_QUANTITY(anchorPt, "m");
  p->QGET_QUANTITY(length, "m");
  p->QGET_INT(useImpulses);
  p->QGET_QUANTITY(bodyPt, "m");
  p->QGET_INT(chainIndex);
  p->QGET_INT(linkIndex);

  return retval;
}

int tetherAnchor::init(std::vector<configuration *> *Cfgs) {
  if (!d2kComponent::init(Cfgs)) return 0;

  tc = NULL;
  for (int i = 0; i < cfg->numModules(); i++) {
    module *m = cfg->getModule(i);
    if (IS_OF_TYPE(m, tetherModule, 1)) tc = ((tetherModule *)m)->tc;
  }

  if (tc) {
    tc->setAnchor(anchorPt);
  } else {
    if (chainIndex < 0 || chainIndex >= cfg->numChains()) {
      logError("tetherAnchor::init");
      logPrintf("  bad chainIndex %d\n", chainIndex);
      return 0;
    }
    serialChain *c = cfg->getChain(chainIndex);
    const int i = linkIndex < 0 ? c->numLinks() + linkIndex : linkIndex;
    if (i < 0 || i >= c->numLinks()) {
      logError("tetherAnchor::init");
      logPrintf("  bad linkIndex %d\n", linkIndex);
      return 0;
    }
    tc = sim->ds->addObject(
        std::make_unique<tetherConstraint>(c->getLink(i), bodyPt, anchorPt));
    if (!tc) return 0;
  }
  if (length >= 0) tc->setLength(length);
  tc->useImpulses = useImpulses;

  return 1;
}
