#include <modLocal.h> 
#pragma hdrstop

#include <tether.h>
#include <svals.h>
#include <svOps.h>
#include <constraint.h>

DEFINE_CLASS_ID(tetherModule);

ptrList tetherModule::depTab;

tetherModule *theTether = NULL;

int tetherModule::createGeometry(handedness whichSide) {
  const component *temp;
  int errors = 0;
  double t = getParam(5)->val;

  theTether = this;

  if (!context) {
    if (verboseLevel >= SO_ERRORS) {
      logError("offsetElbow::createGeometry");
      logPrintf("  component context required.\n");
    }
    return 0;
  }

  GET_COMPONENT(act, rotaryActuator,0);
  GET_COMPONENT(gbx, gearBox, 1);
  GET_COMPONENT(mat, material, 2);

  if (errors) return 0;

  lim.computeLimits(&act, &gbx);

  r = act.diameter > gbx.diameter ? act.diameter/2 : gbx.diameter/2;
  double l = act.length + gbx.length;

  if (getParam(3)->val/2 > r) r = getParam(3)->val/2;
  d = r*2;
  if (getParam(4)->val > l) l = getParam(4)->val;

  double orad = computeOuterRadius(8, r, t);
  double d = getParam(5)->val + (t + orad)*1.001;

  mpoly *motorPoly = makeRegularPrism(8, act.length, act.diameter/2, 
				      act.density*adjustDensity(8), G_WHITE);
  mpoly *gearboxPoly = makeRegularPrism(8, gbx.length, gbx.diameter/2, 
					gbx.density*adjustDensity(8), G_WHITE);
  ptrList *tubeList = makeRegularHollowPrism(8, l, orad,t,
					     mat.density, G_YELLOW1, 1);
  mpoly *cap1 = makeRoundedRectangle(orad,d, t, mat.density, G_ORANGE2);
  mpoly *cap2 = makeRoundedRectangle(orad,d, t, mat.density, G_ORANGE2);
  mpoly *bracket = createBlock(triple(2*orad,t, l),
			       triple(-orad,-d, 0), mat.density, G_ORANGE2);
  
  mpoly *lowDetailTube = makeRegularPrism(lowDetailTubeNumSides, 
					  l-geomCollGap*2, orad,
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

  p1->addLowDetailMPoly(lowDetailTube);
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

  connection *cn = 
    connection::makeConnection(connection::ROTATING, c1, c2, 0, this);
  cn->useLimits = false;
  cn->max = M_PI/2;
  cn->min = -M_PI/2;

  c2 = new connector(p2);
  c2->frame = tmatrix(M_PI/2, 0, 0, 0, -d, l/2);
  as->connectors->addPtr(c2);

  partPt = triple(0, orad,l/2);
  assignConnectorIDs();

  return 1;
}

int tetherModule::postInstantiationInit(void) {
  // compute the link coords of the attachment point
  bodyPt = reelBase->convertToLinkCoords(partPt);
  reel = NULL;
  tc = NULL;
  lDotDot = NULL;
  anchorPt = 0;

  // find the index & joint for the reel
  for (int i = 0; i < cfg->numChains(); i++) {
    c = cfg->getChain(i);

    for (int j = 0; j < c->numJoints(); j++) {
      joint *jt = c->getJoint(j);
      if (jt->mod == this) {
	reelIndex = j;
	reel = jt;
	i = cfg->numChains(); 
	break;
      }
    }
  }

  if (!reel) {
    if (verboseLevel >= SO_ERRORS) {
      logError("tetherModule::postInstantiationInit");
      logPrintf("couldn't find reel joint\n");
    }
    return 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("---postInstantiationInit---\n");
    PRINT_TRIPLE(partPt);
    PRINT_TRIPLE(bodyPt);
    PRINT_TRIPLE(anchorPt);
    PRINT_TRIPLE(theTether->anchorPt);
    logPrintf("tc: %p reel: %p lDotDot: %p\n", tc, reel, lDotDot);
    logPrintf("c: %p\n", c);
    fflush(logFP);
  }

  return 1;
}

int tetherModule::addDynamicConstraints(void) { 
  // we won't reference lDotDot; let the tether constraint do it
  lDotDot = new svScalarResult(cfg->numDOFs + 1);
  *lDotDot = r * (*c->sv->thetaDotDot[reelIndex]);
  lDotDot->name = "lDotDot";
  lDotDot->print(0);

  tc = new tetherConstraint(cfg, reelBase->l, bodyPt, anchorPt, 
			    &len, lDotDot);
  cfg->addConstraint(tc);

  double currentLen = abs(reelBase->l->T(bodyPt) - anchorPt);
  l0 = currentLen - reel->val/r;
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
    len = reel->val*r + l0;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("tetherModule::updateConstraintValues");
      logPrintf("tether:  jt = %.3f  len = %.3f \n", reel->val, len);
    }
  }

  return 1;
}

int tetherModule::activate(double l) {
  len = l;
  l0 = len - reel->val/r;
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
    l0 = len - reel->val*r;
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
  l->addPtr(0);          // gearbox depends on motor (param 0)

  depTab.addPtr(NULL);   // motor
  depTab.addPtr(l);      // gearbox
  depTab.addPtr(NULL);   // material

  return 1;
}
