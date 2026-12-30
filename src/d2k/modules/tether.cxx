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
#include <dynoSvals.h>
#include <dynoSvOps.h>
#include <dynoConstraint.h>

DEFINE_CLASS_ID(tetherModule);

ptrList tetherModule::depTab;

tetherModule *theTether = NULL;

paramSpec *tetherModule::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 1.0, NULL, NULL, "motor"},
      {"sel-gearhead", "", "gearhead selection (int)", 1.0, NULL, NULL,
       "gearBoxe"},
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

  theTether = this;
  len = 0;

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

  r = act.diameter > gbx.diameter ? act.diameter / 2 : gbx.diameter / 2;
  double l = act.length + gbx.length;

  if (getParam(3)->val / 2 > r) r = getParam(3)->val / 2;
  d = r * 2;
  if (getParam(4)->val > l) l = getParam(4)->val;

  double orad = computeOuterRadius(8, r, t);
  double d = getParam(5)->val + (t + orad) * 1.001;

  mpoly *motorPoly = makeRegularPrism(8, act.length, act.diameter / 2,
                                      act.density * adjustDensity(8), G_WHITE);
  mpoly *gearboxPoly = makeRegularPrism(
      8, gbx.length, gbx.diameter / 2, gbx.density * adjustDensity(8), G_WHITE);
  ptrList *tubeList =
      makeRegularHollowPrism(8, l, orad, t, mat.density, G_YELLOW1, 1);
  mpoly *cap1 = makeRoundedRectangle(orad, d, t, mat.density, G_ORANGE2);
  mpoly *cap2 = makeRoundedRectangle(orad, d, t, mat.density, G_ORANGE2);
  mpoly *bracket = createBlock(triple(2 * orad, t, l), triple(-orad, -d, 0),
                               mat.density, G_ORANGE2);

  mpoly *lowDetailTube =
      makeRegularPrism(lowDetailTubeNumSides, l - geomCollGap * 2, orad,
                       mat.density, G_YELLOW1, 1);
  transformPolyCoords(lowDetailTube, triple(0, 0, geomCollGap), quaternion(0));

  transformPolyCoords(cap1, triple(0, 0, l), quaternion(0));
  transformPolyCoords(cap2, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(motorPoly, triple(0, 0, gbx.length), quaternion(0));

  part *p1 = new part;
  part *p2 = new part;

  p1->name = "tetherReel";
  p2->name = "tetherReelBracket";

  reelBase = p2;

  as = new assembly;
  as->addPart(p1);
  as->addPart(p2);
  as->root = p1;

  p1->addMPolyList(tubeList);
  delete tubeList;

  p1->addBPoly(lowDetailTube);
  p1->addMPoly(gearboxPoly);
  p1->addMPoly(motorPoly);

  p2->addMPoly(cap1);
  p2->addMPoly(cap2);
  p2->addMPoly(bracket);

  connector *c1 = new connector(p1, 0);
  c1->frame = tmatrix(0, 0, 0, 0, 0, 0);

  connector *c2 = new connector(p2, 0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, 0);
  if (whichSide == module::RIGHT) {
    c1->rotate(tmatrix::y, M_PI);
    c2->rotate(tmatrix::y, M_PI);
  }

  reel = new joint(c1, c2, 0, joint::REVOLUTE, errors, this);
  reel->limits[0] = 0;
  reel->max(0) = M_PI / 2;
  reel->min(0) = -M_PI / 2;
  reel->inertia(0) = lim.actI;
  reel->viscousFriction(0) = lim.damping;
  reel->dryFriction(0) = lim.dryFriction;

  c2 = new connector(p2);
  c2->frame = tmatrix(M_PI / 2, 0, 0, 0, -d, l / 2);
  as->addConnector(c2);

  partPt = triple(0, orad, l / 2);
  assignConnectorIDs();

  return (errors == 0);
}

int tetherModule::postInstantiationInit(void) {
  // compute the link coords of the attachment point
  bodyPt = reelBase->convertToLinkCoords(partPt);
  tc = NULL;
  lDotDot = NULL;
  anchorPt = 0;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("---postInstantiationInit---\n");
    PRINT_TRIPLE(partPt);
    PRINT_TRIPLE(bodyPt);
    PRINT_TRIPLE(anchorPt);
    PRINT_TRIPLE(theTether->anchorPt);
    logPrintf("tc: %p reel: %p lDotDot: %p\n", tc, reel, lDotDot);
    fflush(logFP);
  }

  return 1;
}

int tetherModule::addDynamicConstraints(void) {
  // we won't reference lDotDot; let the tether constraint do it
  lDotDot = new svScalarResult(reel->accS[0]->n);
  *lDotDot = r * (*reel->accS[0]);
  lDotDot->name = "lDotDot";
  lDotDot->print(0);

  if (ddStatusFlag == SO_ERRORS) {
    logError("tetherModule::addDynamicConstraints");
    logPrintf("  detected earlier error in ddStatusFlag\n");
    return 0;
  }
  tc = new tetherConstraint(reelBase->l, bodyPt, anchorPt, &len, lDotDot);
  if (ddStatusFlag == SO_ERRORS) {
    logError("tetherModule::addDynamicConstraints");
    logPrintf("  error creating tetherConstraint.\n");
    return 0;
  }

  reel->mech->ds->addObject(tc);

  double currentLen = abs(reelBase->l->T(bodyPt) - anchorPt);
  l0 = currentLen - reel->pos(0) / r;
  if (verboseLevel >= SO_INFO) {
    logPrintf("tetherModule::addDynamicConstraints");
    logPrintf("len = %.3f  currentLen = %.3f  l0 = %.3f\n", len, currentLen,
              l0);
  }
  len = -1;  // deactivate for now

  return 1;
}

int tetherModule::updateConstraintDynamicValues(void) {
  if (!reel) {
    if (verboseLevel >= SO_ERRORS) {
      logError("tetherModule::updateConstraintDynamicValues");
      logPrintf("  reel joint is not set!\n");
    }
    return 0;
  }
  if (len >= 0) {
    len = reel->pos(0) * r + l0;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("tetherModule::updateConstraintValues");
      logPrintf("tether:  jt = %.3f  len = %.3f \n", reel->pos(0), len);
    }
  }

  return 1;
}

int tetherModule::activate(double l) {
  len = l;
  l0 = len - reel->pos(0) / r;
  if (verboseLevel >= SO_INFO) {
    logPrintf("tetherModule::activate:  len = %.3f  l0 = %.3f\n", len, l0);
  }
  return 1;
}

int tetherModule::deactivate(void) {
  len = -1;
  return 1;
}

int tetherModule::setAnchor(const triple &newAnchorPt, int setLength) {
  anchorPt = newAnchorPt;
  if (tc) {
    tc->anchorPt = anchorPt;
    tc->active = 1;
  }
  if (setLength) {
    len = abs(anchorPt - reelBase->l->T(bodyPt));
    l0 = len - reel->pos(0) * r;
    if (verboseLevel >= SO_INFO) {
      logPrintf("tetherModule::setAnchor");
      logPrintf("  new length: %.3f   l0: %.3f\n", len, l0);
    }
  }

  return 1;
}

int tetherModule::initializeDependencyTable(void) {
  if (depTab.n > 0) return 0;

  ptrList *l = new ptrList(1);
  l->addPtr(0);  // gearbox depends on motor (param 0)

  depTab.addPtr(NULL);  // motor
  depTab.addPtr(l);     // gearbox
  depTab.addPtr(NULL);  // material

  return 1;
}
