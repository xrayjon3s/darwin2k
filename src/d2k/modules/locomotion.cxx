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
//   $Id: locomotion.cxx,v 1.56 2003/02/12 21:42:15 xrayjones Exp $
//
// Change history:
//   $Log: locomotion.cxx,v $
//   Revision 1.56  2003/02/12 21:42:15  xrayjones
//   Preparing for new release
//
//   Revision 1.55  2003/02/12 21:17:03  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.54  2003/01/23 02:09:16  xrayjones
//   Kludged a fix for the contact patch bug
//
//   Revision 1.53  2003/01/08 05:05:18  xrayjones
//   Syncing
//
//   Revision 1.52  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.51  2002/02/05 02:56:10  xrayjones
//   Fixed moonPatrol demos
//
//   Revision 1.50  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.49  2002/01/26 21:56:44  xrayjones
//   Fixed bug revealed by hex demo
//
//   Revision 1.48  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//   Revision 1.47  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <locomotion.h>
#include <dynoCollision.h>
#include <d2kComponent.h>
#include <terrainMaterial.h>
#include <terrain.h>

DEFINE_CLASS_ID(locomotorModule);
DEFINE_CLASS_ID(wheelModule);
DEFINE_CLASS_ID(footModule);
DEFINE_CLASS_ID(simpleFoot);
DEFINE_CLASS_ID(rubberFoot);
DEFINE_CLASS_ID(simpleWheel);
DEFINE_CLASS_ID(rubberWheel);
DEFINE_CLASS_ID(sphericalWheel);
DEFINE_CLASS_ID(hexapodBase);
DEFINE_CLASS_ID(wheelContactInfluence);

//////////////////////////////////////////////////////////////////////
//
// wheelModule functions
//
//////////////////////////////////////////////////////////////////////

wheelModule::~wheelModule(void) {
  if (winfo) delete winfo;
}

int wheelModule::addContactInfo(dynoContactor *dc, int flags) {
  int retval = 0;
  cdRecord *rec;

  dynoContactor::contactType ctype;

  if (isCompliant()) {
    rec = dc->addLink(tcpPart->l, dynoContactor::COMPLIANT, 1.0, 1.0, flags,
                      contactParts);
    if (rec) {
      retval = 1;
      rec->kp = kp;
      rec->kv = kv;
    }
  } else {
    if (isCylindrical())
      ctype = dynoContactor::CYLINDER;
    else
      ctype = dynoContactor::SPHERE;

    if (dc->addRollingLink(tcpPart->l, ctype, 1.0, 1.0, winfo, flags,
                           contactParts)) {
      retval = 1;
    }
  }
  return retval;
}

int wheelModule::postInstantiationInit(void) {
  if (jt) return 1;  // already found joint
  if (!jt && !tcpPart) {
    logWarning("wheelModule::postInstantiationInit(void)");
    logPrintf("  jt has not been set by derived class %s,\n", className());
    logPrintf("  and tcpPart is NULL.  Can't find parent joint.\n");
    return 1;
  }
  link *l = tcpPart->l;
  jt = l->parentJoint;

  winfo = new dynoWheelInfo;
  winfo->l = l;
  winfo->width = width;
  winfo->radius = radius;

  if (!jt) {
    logWarning("wheelModule::postInstantiationInit(void)");
    logPrintf("  link %s has no parentJoint.\n", l->name);
    logPrintf("  module %s (ref = %d)\n", className(), ref);
    winfo->wheelCoords = tcpPart->toLink;

    return 1;
  }

  winfo->wheelCoords = jt->bframe1;
  return 1;
}

triple wheelModule::axis(void) const {
  if (jt) return jt->axis[0];
  return tcpPart->convertToWorldCoords(triple(0, 0, 1));
}

double wheelModule::velocity(void) const {
  if (jt) return jt->vel(0);
  return 0;
}

triple wheelModule::center(void) const {
  if (jt) return jt->origin;
  return getWorldPt();
}

triple wheelModule::omega(void) const {
  if (jt) {
    return jt->axis[0] * jt->vel(0);
  }
  return tcpPart->l->omega;
}

//////////////////////////////////////////////////////////////////////
//
// simpleWheel methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *simpleWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"radius", "m", "wheel radius (m)", 0.5, NULL, NULL, NULL},
      {"width", "m", "wheel width  (m)", 0.2, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *simpleWheel::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to wheel"},
                                  {NULL, NULL}};
  return specs;
}

int simpleWheel::createGeometry(module::handedness which) {
  radius = getParam(0)->val;
  width = getParam(1)->val;

  as = std::make_unique<assembly>();
  part *p =
      as->addPart(createDiscPart(radius, width, 40, 16, G_GREY2, G_GREY1, 1));
  p->name = "simpleWheel";
  as->root = p;
  tcpPart = p;
  as->addConnector(p->getConnector(0));
  assignConnectorIDs();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// rubberWheel methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *rubberWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"radius", "m", "wheel radius (m)", 0.5, NULL, NULL, NULL},
      {"width", "m", "wheel width  (m)", 0.2, NULL, NULL, NULL},
      {"kp", "N_per_m", "stiffness constant (N/m)", 1000, NULL, NULL, NULL},
      {"kv", "Ns_per_m", "damping constant (N*s/m)", 300, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int rubberWheel::createGeometry(module::handedness which) {
  kp = getParam(2)->val;
  kv = getParam(3)->val;
  if (!simpleWheel::createGeometry(which)) {
    logError("rubberWheel::createGeometry");
    logPrintf("  simpleWheel::createGeometry() failed\n");
    return 0;
  }

  return 1;
}

int rubberWheel::contactObjCB(void *userData, dynoContact *dc,
                              dynoContactor::contactAction action) {
  rubberWheel *wheel = (rubberWheel *)userData;
  wheelContactInfluence *inf;

  inf = (wheelContactInfluence *)dc->contactObj;

  dynamicSystem *ds = wheel->cfg->mech->ds;

  if (action == dynoContactor::UPDATE) {
    inf->updateFromContact(dc, wheel);
    inf->active = 1;
  } else if (action == dynoContactor::CREATE) {
    auto influence = std::make_unique<wheelContactInfluence>(dc, wheel);
    influence->kp = wheel->kp;
    influence->kv = wheel->kv;

    inf = ds->addObject(std::move(influence));
    if (!inf) {
      logError("rubberWheel::contactObjCB");
      logPrintf("  failed to add contactInfluence to dynamicSystem\n");
      return 0;
    }
    inf->active = 1;
    dc->contactObj = inf;
  } else if (action == dynoContactor::DEACTIVATE) {
    inf->active = 0;
  } else if (action == dynoContactor::DELETE) {
    if (inf) ds->deleteObject(inf);
    dc->contactObj = NULL;
  }

  return 1;
}

int rubberWheel::addContactInfo(dynoContactor *dc, int flags) {
  int retval = 1;
  cdRecord *rec = dc->addLink(tcpPart->l, dynoContactor::POINT, 1.0, 1.0, flags,
                              contactParts);
  if (!rec) {
    logError("rubberWheel::addContactInfo");
    logPrintf("  failed to add link model to dynoContactor\n");
    return 0;
  }
  rec->objectCB = contactObjCB;
  rec->objectCBdata = this;

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// sphericalWheel methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *sphericalWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"radius", "m", "wheel radius (m)", 0.5, NULL, NULL, NULL},
      {"kp", "N_per_m", "stiffness constant (N/m)", 1000, NULL, NULL, NULL},
      {"kv", "Ns_per_m", "damping constant (N*s/m)", 300, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *sphericalWheel::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to wheel"},
                                  {NULL, NULL}};
  return specs;
}

double sphericalWheel::computeActualWidth(void) const {
  return computeSphereActualZ(getParam(0)->val, 9, 16);
}

int sphericalWheel::createGeometry(module::handedness which) {
  radius = getParam(0)->val;
  kp = getParam(1)->val;
  kv = getParam(2)->val;
  width = radius * 2;

  as = std::make_unique<assembly>();
  part *p = as->addPart(
      createSpherePart(radius, 2.0, 9, 16, actualWidth, G_WHITE, G_GREY1));
  p->name = "sphericalWheel";
  actualWidth *= 2;
  as->root = p;
  tcpPart = p;
  x = 0;
  q = 0;
  as->addConnector(p->getConnector(0));
  assignConnectorIDs();

  return 1;
}

int sphericalWheel::contactObjCB(void *userData, dynoContact *dc,
                                 dynoContactor::contactAction action) {
  sphericalWheel *wheel = (sphericalWheel *)userData;
  wheelContactInfluence *inf;

  inf = (wheelContactInfluence *)dc->contactObj;

  dynamicSystem *ds = wheel->cfg->mech->ds;

  if (action == dynoContactor::UPDATE) {
    inf->updateFromContact(dc, wheel);
    inf->active = 1;
  } else if (action == dynoContactor::CREATE) {
    auto influence = std::make_unique<wheelContactInfluence>(dc, wheel);
    influence->kp = wheel->kp;
    influence->kv = wheel->kv;

    inf = ds->addObject(std::move(influence));
    if (!inf) {
      logError("sphericalWheel::contactObjCB");
      logPrintf("  failed to add contactInfluence to dynamicSystem\n");
      return 0;
    }
    inf->active = 1;
    dc->contactObj = inf;
  } else if (action == dynoContactor::DEACTIVATE) {
    inf->active = 0;
  } else if (action == dynoContactor::DELETE) {
    if (inf) ds->deleteObject(inf);
    dc->contactObj = NULL;
  }

  return 1;
}

int sphericalWheel::addContactInfo(dynoContactor *dc, int flags) {
  int retval = 1;
  cdRecord *rec = dc->addLink(tcpPart->l, dynoContactor::POINT, 1.0, 1.0, flags,
                              contactParts);
  if (!rec) {
    logError("sphericalWheel::addContactInfo");
    logPrintf("  failed to add link model to dynoContactor\n");
    return 0;
  }
  rec->objectCB = contactObjCB;
  rec->objectCBdata = this;

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// wheelContactInfluence::wheelContactInfluence(dynoContact *dc)
//
//////////////////////////////////////////////////////////////////////

wheelContactInfluence::wheelContactInfluence(dynoContact *Dc,
                                             wheelModule *Wheel) {
  dc = Dc;
  l = dc->l;
  f = 0;
  wheel = Wheel;
  updateFromContact(dc, wheel);
  vtol = 1e-3;
  lastNn = lastFp = 0;
  lastVp = lastOmegaN = 0;
}

//////////////////////////////////////////////////////////////////////
//
// int wheelContactInfluence::updateFromContact(dynoContact *dc)
//
//////////////////////////////////////////////////////////////////////
int wheelContactInfluence::updateFromContact(dynoContact *Dc,
                                             wheelModule *Wheel) {
  n = dc->n;
  wheel = Wheel;
  dc = Dc;
  l = dc->l;
  worldPt = dc->xcontact;
  muS = dc->cdr1->muS * dc->cdr2->muS;
  muD = dc->cdr1->muD * dc->cdr2->muD;
  f = 0;

  // PRINT_TRIPLE(dc->xcontact);

  //////////////////////////////
  // compute the correct depth
  //////////////////////////////

  // PRINT_TRIPLE(l->x);

  if (wheel->isCylindrical()) {
    // vector along width of wheel
    triple wv = wheel->axis() * wheel->width;
    // PRINT_TRIPLE(wv);

    // compute radial vector in plane of n
    triple rv = -(n - (n * wheel->axis()) * wheel->axis()) * wheel->radius;
    // PRINT_TRIPLE(rv);

    // depth on inner side
    triple v1 = wheel->center() + rv - worldPt;
    // PRINT_TRIPLE(v1);
    double d1 = v1 * n;
    double d2 = d1 + wv * n;

    if (d1 < d2)
      depth = -d1;
    else
      depth = -d2;

    if (depth < 0)
      depth = 0;
    else if (depth > wheel->radius) {
      FIXME();
      // TOTAL KLUDGE - lamest possible fix for
      // bug in wheel contact patch code
      depth = wheel->radius - depth;
      // dc->n = -dc->n;
    }

    // logPrintf("d1: %f d2: %f depth: %f\n", d1, d2, depth);

    bodyPt = l->Tinv(worldPt + depth * dc->n);

    // PRINT_TRIPLE(bodyPt);
  } else {
    depth = wheel->radius - abs(dc->xcontact - wheel->getWorldPt());
    worldPt = dc->xcontact;
    bodyPt = l->Tinv(worldPt + depth * dc->n);
    n = dc->n;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int wheelContactInfluence::apply(void)
//
//////////////////////////////////////////////////////////////////////
int wheelContactInfluence::apply(void) {
  triple t = l->T(bodyPt);
  double disp = fabs((t - worldPt) * n);
  double f;
  // triple vc = l->Tdot(bodyPt);
  triple vc = l->v + (l->omega ^ (worldPt - l->x));
  double v = vc * n;
  triple vp = vc - v * n;
  triple fp = 0;
  static int cnt = 0;

  lastDisp = disp;

  v = l->v * n;

  // verboseLevel = SO_DEBUG;

  //////////////////////////////
  // compute patch area
  //////////////////////////////
  // This must not become negative because of rounding, so it is not written as
  // the difference of two squares.
  const double depthInWheel = std::min(fabs(disp), wheel->radius);
  double rpatch = sqrt(depthInWheel * (2 * wheel->radius - depthInWheel));
  area = sqrt(rpatch) * wheel->width;

  f = disp * kp;

  double zw = 0;

  //////////////////////////////
  // compute damping force
  //////////////////////////////

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\nwheelContactForce::apply() [%d] link %d:\n", cnt, l->idx);
    logPrintf("disp: %.3f  v: %.3f  f: %.3f\n", disp, v, f);
    PRINT_TRIPLE(t);
    PRINT_TRIPLE(bodyPt);
    PRINT_TRIPLE(worldPt);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(t - worldPt);
    logPrintf("radius: %f\n", wheel->radius);
    logPrintf("rpatch: %f\n", rpatch);
  }

  // note: f is always positive
  double dampingForce = -v * wheel->kv;
  if (v < -0.002) {
    if (dampingForce > f) dampingForce = f;
  } else if (v > 0.002) {
    if (dampingForce < -0.2 * f) dampingForce = -0.2 * f;
  } else
    dampingForce = 0;

  f += dampingForce;

  double vpMag = abs(vp);
  double omegaN = l->omega * n;
  double turningFriction = 0;
  triple fresist = 0;
  double maxTraction = 0;
  double fr = 0;

  // PRINT_TRIPLE(bodyPt);
  // PRINT_TRIPLE(t);
  // PRINT_TRIPLE(worldPt);
  // PRINT_TRIPLE(n);
  // logPrintf("rpatch: %f\n", rpatch);

  // compute lateral velocity of wheel (not contact patch)
  triple wheelV = l->v - ((l->v * n) * n);
  double vpMag2 = abs(wheelV);

  if (f > 0) {
    fr = wheel->internalResistance * f;
  }

  if (vpMag2 > vtol) {
    // moving; use full force, in direction opposing velocity
    fresist = wheelV * (-fr / vpMag2);
  } else if (abs(vp) > 1e-5) {
    // creep; use force proportional to abs(wheelV)/vtol, opposing velocity
    fresist = wheelV * (-fr / vtol);
  }

  //////////////////////////////
  // compute frictional force
  //////////////////////////////

  if (vpMag > vtol && f > 0) {
    fp = vp * (-muD * f / vpMag);
  } else if (f > 0) {
    fp = vp * (-muS * f / vtol);
  }

  lastOmegaN = fabs(omegaN);
  lastNn = fabs(turningFriction);

  lastFp = abs(fp);
  lastVp = vpMag;

  /*
  logPrintf("lastOmegaN: %f lastNn: %f\n", omegaN, lastNn);
  PRINT_TRIPLE(fp);
  logPrintf("lastVp: %f\n", lastVp);
  */

  //////////////////////////////
  // compute turning friction
  //////////////////////////////

  if (f > 0) {
    double vrim = omegaN * rpatch;
    if (vrim > vtol) {
      turningFriction = -4.0 * rpatch * muD * f / 3.0;
      /*
      logPrintf("[1] turningFriction = %f  rpatch = %f muD = %f f = %f\n",
                turningFriction, rpatch, muD, f);
      */
    } else if (vrim < -vtol) {
      turningFriction = 4.0 * rpatch * muD * f / 3.0;
      /*
      logPrintf("[2] turningFriction = %f  rpatch = %f muD = %f f = %f\n",
                turningFriction, rpatch, muD, f);
      */
    } else {
      double effectiveMu = muS * vrim / vtol;
      turningFriction = -4.0 * rpatch * effectiveMu * f / 3.0;
      /*
      logPrintf("[3] turningFriction = %f  rpatch = %f mu = %f f = %f\n",
                turningFriction, rpatch, effectiveMu, f);
      logPrintf("muS: %f vrim: %f vtol: %f\n", muS, vrim, vtol);
      */
    }
  }

  /////////////////////////////////
  // limit traction if necessary
  /////////////////////////////////

#if 0
  PRINT_TRIPLE(n);
  PRINT_TRIPLE(turningFriction*n);
  PRINT_TRIPLE(f*n + fresist);
  PRINT_TRIPLE(wheel->tcpPart->convertToWorldCoords(0));
  PRINT_TRIPLE(worldPt);
  PRINT_TRIPLE(fp);
#endif

  l->addMoment(turningFriction * n, wheel->tcpPart);
  l->addForce(f * n + fresist, wheel->tcpPart->convertToWorldCoords(0),
              wheel->tcpPart);
  l->addForce(fp, worldPt, wheel->tcpPart);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// simpleFoot methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *simpleFoot::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "foot length (m)", 0.5, NULL, NULL, NULL},
      {"diameter", "m", "tube diameter (m)", 0.5, NULL, NULL, NULL},
      {"thickness", "m", "tube thickness (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *simpleFoot::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to foot"},
                                  {NULL, NULL}};
  return specs;
}

int simpleFoot::createGeometry(module::handedness which) {
  double l = getParam(0)->val;
  double d = getParam(1)->val;
  double t = getParam(2)->val;

  as = std::make_unique<assembly>();
  part *p = as->addPart(std::make_unique<part>());
  auto footPad = makeRegularPrism(4, t, d / 2, 2700, G_BLACK);
  auto tubeList = makeRegularHollowPrism(4, l - t, d / 2, t, 2700, G_PURPLE1);

  auto lowDetailTube = makeRegularPrism(4, l, d / 2, 2700, G_PURPLE1);
  transformPolyListCoords(tubeList, triple(0, 0, t), quaternion(0));
  as->root = p;
  p->addMPolyList(std::move(tubeList));
  p->addMPoly(std::move(footPad));
  p->addBPoly(std::move(lowDetailTube));
  p->name = "simpleFoot";

  connector *c = p->addConnector();
  c->translate(0, 0, l);
  as->addConnector(c);
  assignConnectorIDs();

  tcpPart = p;
  q = 0;
  x = 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// rubberFoot methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *rubberFoot::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "foot length (m)", 0.5, NULL, NULL, NULL},
      {"diameter", "m", "tube diameter (m)", 0.5, NULL, NULL, NULL},
      {"thickness", "m", "tube thickness (m)", 0.1, NULL, NULL, NULL},
      {"stiffness", "N_per_m", "contact stiffness (N/m)", 1000, NULL, NULL,
       NULL},
      {"damping", "Ns_per_m", "contact damping coefficient (N*s/m)", 50, NULL,
       NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int rubberFoot::createGeometry(module::handedness which) {
  kp = getParam(3)->val;
  kv = getParam(4)->val;
  return simpleFoot::createGeometry(which);
}

//////////////////////////////////////////////////////////////////////
//
// hexapodBase methods
//
//////////////////////////////////////////////////////////////////////
paramSpec *hexapodBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "overall length (m)", 1.0, NULL, NULL, NULL},
      {"height", "m", "base height (m)", 0.5, NULL, NULL, NULL},
      {"width", "m", "base width (m)", 0.5, NULL, NULL, NULL},
      {"thickness", "m", "base thickness (m)", 0.1, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *hexapodBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"ctx-base-front", "connector to front of body (??)"},
      {"ctx-base-back", "connector to back of body (??)"},
      {"ctx-fl-leg", "connector to front left leg (??)"},
      {"ctx-fr-leg", "connector to front right leg (??)"},
      {"ctx-ml-leg", "connector to middle left leg (??)"},
      {"ctx-mr-leg", "connector to middle right leg (??)"},
      {"ctx-bl-leg", "connector to back left leg (??)"},
      {"ctx-br-leg", "connector to back right leg (??)"},
      {NULL, NULL}};
  return specs;
}

int hexapodBase::createGeometry(handedness which) {
  double l = getParam(0)->val;
  double h = getParam(1)->val;
  double w = getParam(2)->val;
  double t = getParam(3)->val;

  as = std::make_unique<assembly>();
  // origin is at center rear of part
  // x axis points left
  // y axis points up
  // z axis points from rear to front (origin at rear)
  // two connectors, one at each end
  part *p =
      as->addPart(makeBoxBeam(l, w - 2 * t, w, h - 2 * t, h, 2700, 1, G_GREY1));
  as->root = p;
  p->name = "hexapodBase";

  baseType = FREE_BASE;

  transformPartCoords(
      p, triple(0, 0, h / 2),
      quaternion(cos(-M_PI / 4), sin(-M_PI / 4) * triple(1, 0, 0)));
  p->getConnector(0)->rotate(tmatrix::x, M_PI);
  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  // now, x is right
  // y points from rear to front
  // z is up

  // add 6 connectors, one per leg, numbered 2-7
  for (int i = 0; i < 3; i++) {
    double x = w / 2;
    double y = (1.0 - 0.5 * i) * l;
    double z = h / 2;

    // create the left-hand connector
    connector *c = p->addConnector(i * 2 + 2);
    c->frame = tmatrix(0, -M_PI / 2, 0, -x, y, z);
    // create the left-hand connector
    as->addConnector(c);
    legConnectors[i * 2] = c;

    c = p->addConnector(i * 2 + 3);
    c->frame = tmatrix(0, M_PI / 2, 0, x, y, z);
    as->addConnector(c);
    legConnectors[i * 2 + 1] = c;
  }

  // add final connector on top
  connector *c = p->addConnector(8);
  c->frame = tmatrix(0, 0, 0, 0, l / 2, h / 2);
  assignConnectorIDs();

  bzero(chains, 6 * sizeof(void *));
  bzero(endPoints, 6 * sizeof(void *));

  return 1;
}

int hexapodBase::postInstantiationInit(void) {
  int i, j;

  for (i = 0; i < 6; i++) {
    part *p = legConnectors[i]->getOtherPart();
    if (!p) continue;
    for (j = 0; j < isize(p->children); j++) {
      part *child = p->children[j];
    }

    for (j = 0; j < cfg->numChains(); j++) {
      serialChain *c = cfg->getChain(j);
      joint *jt = c->getJoint(0);
      if (!jt) continue;

      part *p2 = jt->c1->p;
      if (p2 != p) {
        p2 = jt->c0->p;
      }
      while (p2 && (p2 != p)) {
        if (p2->parent) {
          p2 = p2->parent;
        } else {
          if (p2->l->parentJoint) {
            part *p3 = p2->l->parentJoint->c0->p;
            if (p3 == p2) {
              p3 = p2->l->parentJoint->c1->p;
            }
            p2 = p3;
          } else
            p2 = NULL;
        }
      }
      if (p2 == p) {
        chains[i] = c;
        endPoints[i] = c->getEndPoint(0);
        break;
      }
    }

    if (!chains[i]) {
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("hexapodBase::postInstantiationInit");
        logPrintf("  no leg for leg connector %d\n", i);
      }
    }
  }

  return 1;
}
