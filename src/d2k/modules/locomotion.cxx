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
DEFINE_CLASS_ID(simpleWheel);
DEFINE_CLASS_ID(rubberWheel);
DEFINE_CLASS_ID(sphericalWheel);
DEFINE_CLASS_ID(balloonWheel);
DEFINE_CLASS_ID(hexapodBase); 
DEFINE_CLASS_ID(balloonContactInfluence);
DEFINE_CLASS_ID(wheelContactInfluence);

int locomotorModule::addContactInfo(dynoContactor *dc,
				    int flags) {
  int retval = 0;

  if (isCompliant()) {
    cdRecord *rec = dc->addLink(tcpPart->l, 
				dynoContactor::COMPLIANT,
				1.0, 1.0, 
				flags,
				contactParts);
    if (rec) {
      rec->kp = kp;
      rec->kv = kv;
      retval = 1;
    }
  } else {
    if (dc->addLink(tcpPart->l, dynoContactor::POINT,
		    1.0, 1.0, 
		    DYNO_COMPUTE_OBSTACLE_CONTACTS,
		    contactParts)) retval = 1;
  }
  return retval;
}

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
    rec = dc->addLink(tcpPart->l, dynoContactor::COMPLIANT,
		      1.0, 1.0, flags,
		      contactParts);
    if (rec) {
      retval = 1;
      rec->kp = kp;
      rec->kv = kv;
    }
  } else {
    if (isCylindrical()) ctype = dynoContactor::CYLINDER;
    else ctype = dynoContactor::SPHERE;

    if (dc->addRollingLink(tcpPart->l, ctype,  
			   1.0, 1.0, winfo, 
			   flags,
			   contactParts)) {
      retval = 1;
    }
  }
  return retval;
}

int wheelModule::postInstantiationInit(void) {
  if (jt) return 1; // already found joint
  if (!jt && !tcpPart) {
    logWarning("wheelModule::postInstantiationInit(void)");
    logPrintf("  jt has not been set by derived class %s,\n", 
	      className());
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
  return jt->axis[0]; 
}

double wheelModule::velocity(void) const { 
  return jt->vel(0); 
}

triple wheelModule::center(void) const { 
  return jt->origin; 
}

triple wheelModule::omega(void) const { 
  return jt->axis[0]*jt->vel(0); 
}

//////////////////////////////////////////////////////////////////////
//
// simpleWheel methods
//
//////////////////////////////////////////////////////////////////////
paramSpec * simpleWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "radius",   "wheel radius (m)", 0.5, NULL, NULL, NULL },
    { "width",    "wheel width  (m)", 0.2, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
  return specs;
}

connectorSpec * simpleWheel::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
    { "connector",  "connector to wheel" },
    { NULL, NULL }
  };
  return specs;
}

int simpleWheel::createGeometry(module::handedness which) {
  radius = getParam(0)->val;
  width = getParam(1)->val;

  part *p = createDiscPart(radius, width, 40, 16, G_GREY2, G_GREY1, 1);
  p->name = "simpleWheel";
  as = new assembly;
  as->addPart(p);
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
paramSpec * rubberWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "radius",   "wheel radius (m)", 0.5, NULL, NULL, NULL },
    { "width",    "wheel width  (m)", 0.2, NULL, NULL, NULL },
    { "kp",    "stiffness constant (N/m)", 1000, NULL, NULL, NULL },
    { "kv",    "damping constant (N*s/m)", 300, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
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
    inf = new wheelContactInfluence(dc, wheel);
    inf->kp = wheel->kp;
    inf->kv = wheel->kv;

    if (!ds->addObject(inf)) {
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
  cdRecord *rec = dc->addLink(tcpPart->l, 
			      dynoContactor::POINT,
			      1.0, 1.0, 
			      flags,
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
paramSpec * sphericalWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "radius",   "wheel radius (m)", 0.5, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
  return specs;
}

connectorSpec * sphericalWheel::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
    { "connector",  "connector to wheel" },
    { NULL, NULL }
  };
  return specs;
}

double sphericalWheel::computeActualWidth(void) const {
  return computeSphereActualZ(getParam(0)->val, 9, 16);
}


int sphericalWheel::createGeometry(module::handedness which) {
  double surfaceDensity = 0.5;  // kg/m*m

  radius = getParam(0)->val;
  width = radius*2;

  // area = 4*pi*r^2, volume = (4/3)*pi*r^3	
  // density = surfaceDensity*area/volume
  double density = surfaceDensity*3/radius;

  part *p = createSpherePart(radius, density, 9, 16, actualWidth,
			     G_ORANGE1, G_ORANGE2);
  p->name = "sphericalWheel";
  actualWidth *= 2;
  as = new assembly;
  as->addPart(p);
  as->root = p;
  tcpPart = p;
  x = 0;
  q = 0;
  as->addConnector(p->getConnector(0));
  assignConnectorIDs();

  return 1;
}


//////////////////////////////////////////////////////////////////////
// 
// balloonWheel stuff
// 
//////////////////////////////////////////////////////////////////////
paramSpec * balloonWheel::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "radius",   "wheel radius (m)", 0.5, NULL, NULL, NULL },
    { "pressure",   "inflation pressure (psi)", 0.05, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
  return specs;
}

connectorSpec *balloonWheel::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
    { "connector",  "connector to wheel" },
    { NULL, NULL }
  };
  return specs;
}

balloonWheel::balloonWheel(void) {
  psi = 0.05; kr = 0.1; rec = NULL; kv = 50;
}

int balloonWheel::createGeometry(handedness which) {
  psi = getParam(1)->val;
  return sphericalWheel::createGeometry(which);
}

int balloonWheel::contactObjCB(void *userData, dynoContact *dc,
			       dynoContactor::contactAction action) {
  balloonWheel *wheel = (balloonWheel *)userData;
  balloonContactInfluence *inf;

  inf = (balloonContactInfluence *)dc->contactObj;

  dynamicSystem *ds = wheel->cfg->mech->ds;
  
  if (action == dynoContactor::UPDATE) {
    inf->updateFromContact(dc, wheel);
    inf->active = 1;
  } else if (action == dynoContactor::CREATE) {
    inf = new balloonContactInfluence(dc, wheel);
    if (!ds->addObject(inf)) {
      logError("balloonWheel::contactObjCB");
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

int balloonWheel::addContactInfo(dynoContactor *dc, int flags) {
  int retval = 1;
  cdRecord *rec = dc->addLink(tcpPart->l, 
			      dynoContactor::POINT,
			      1.0, 1.0, 
			      flags,
			      contactParts);
  rec->objectCB = contactObjCB;
  rec->objectCBdata = this;

  return retval;
}



//////////////////////////////////////////////////////////////////////
//
// balloonContactInfluence::balloonContactInfluence(dynoContact *dc)
//
//////////////////////////////////////////////////////////////////////

balloonContactInfluence::balloonContactInfluence(dynoContact *Dc,
						 balloonWheel *Wheel) {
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
// int balloonContactInfluence::updateFromContact(dynoContact *dc)
//
//////////////////////////////////////////////////////////////////////
int balloonContactInfluence::updateFromContact(dynoContact *Dc,
					       balloonWheel *Wheel) {
  wheel = Wheel;
  dc = Dc;
  l = dc->l;
  depth = wheel->radius - abs(dc->xcontact - wheel->getWorldPt());
  worldPt = dc->xcontact;
  bodyPt = l->Tinv(worldPt + depth*dc->n);
  n = dc->n;
  muS = dc->cdr1->muS * dc->cdr2->muS;
  muD = dc->cdr1->muD * dc->cdr2->muD;
  f = 0;

  return 1;
}


//////////////////////////////////////////////////////////////////////
//
// int balloonContactInfluence::apply(void)  
//
//////////////////////////////////////////////////////////////////////
int balloonContactInfluence::apply(void) { 
  triple t = l->T(bodyPt);
  double disp = fabs((t - worldPt)*n);
  double f;
  //triple vc = l->Tdot(bodyPt);
  triple vc = l->v + (l->omega ^ (worldPt - l->x));
  double v = vc * n;
  triple vp = vc - v*n;
  triple fp = 0;
  terrainMaterial *mat = NULL;

  lastDisp = disp;

  if (dc->cdr2->owner && IS_OF_TYPE(dc->cdr2->owner, terrainModel, 1) &&
      dc->cdr2->objectCBdata) {
    // use terrainMaterial to compute forces
    mat = (terrainMaterial *)(dc->cdr2->objectCBdata);
  }

  v = l->v * n;

  //verboseLevel = SO_DEBUG;

  //////////////////////////////
  // compute patch area
  //////////////////////////////
  double r2 = wheel->radius - fabs(disp);
  double rpatch = sq(wheel->radius) - sq(r2);
  area = M_PI*(rpatch);
  rpatch = sqrt(rpatch);

  //////////////////////////////
  // compute modified tire 
  // volume & pressure
  //////////////////////////////
  double rcubed = wheel->radius*sq(wheel->radius);
  double vol = (4.0/3.0)*M_PI*rcubed - M_PI*disp*disp*(wheel->radius - disp/3);
  double origVol = (4.0/3.0)*M_PI*rcubed;
  psi = wheel->psi*origVol/vol;

  f = area*psi/1.45e-4;

  double zw = 0;

  //////////////////////////////
  // compute damping force
  //////////////////////////////
  double kvLim = v < 0 ? fabs(f) : 0.3*fabs(f);
  if (kvLim > wheel->kv) kvLim = wheel->kv;
  
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\nballoonContactForce::apply() link %d:\n", l->idx);
    logPrintf("disp: %.3f  v: %.3f  f: %.3f kvLim: %.3f\n", disp, v, f,
	      kvLim);
    logPrintf("mat = %p  type = %d\n", mat, mat ? mat->materialType : -1);
  }
  
  if (v > 0.002) {
    f -= kvLim;
  } else if (v < -0.002) {
    f += kvLim;
  }
  
  if (mat && mat->materialType == terrainMaterial::SOIL) {
    //////////////////////////////
    // compute sinkage
    //////////////////////////////
    double dwDz = -r2/rpatch;
    zw = mat->computeSinkage(f, rpatch*2, area, dwDz, disp);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("disp: %.3f  zw: %.3f  f: %.3f\n", disp, zw, f);
    }
  }

  double vpMag = abs(vp);
  double omegaN = l->omega * n;
  double turningFriction = 0;
  triple fresist = 0;
  double maxTraction = 0;
  double fr = 0;

  //////////////////////////////////////////////////
  // compute rolling resistance
  //////////////////////////////////////////////////

  if (mat && mat->materialType == terrainMaterial::SOIL) {
    if (zw > 0) {
      fr = mat->computeRollingResistance(f, rpatch*2, area, zw);

      if (verboseLevel >= SO_DEBUG) {
	logPrintf("fr = %.3f\n", fr);
      }
    }
  }
   
  // compute lateral velocity of wheel (not contact patch)
  triple wheelV = l->v - ((l->v*n)*n);
  double vpMag2 = abs(wheelV);

  if (f > 0) {
    fr += wheel->internalResistance*f;
  }

  if (vpMag2 > vtol) {
    // moving; use full force, in direction opposing velocity
    fresist = wheelV*(-fr/vpMag2);
  } else if (abs(vp) > 1e-5) {
    // creep; use force proportional to abs(wheelV)/vtol, opposing velocity
    fresist = wheelV*(-fr/vtol);
  }

  //////////////////////////////
  // compute frictional force
  //////////////////////////////

  if (vpMag > vtol && f > 0) {
    fp = vp*(-muD*f/vpMag);
  } else if (f > 0) {
    fp = vp*(-muS*f/vtol);
  }

  lastOmegaN = fabs(omegaN);
  lastNn = fabs(turningFriction);

  lastFp = abs(fp);
  lastVp = vpMag;

  //////////////////////////////
  // compute turning friction
  //////////////////////////////
    
  if (f > 0) {
    double vrim = omegaN*rpatch;
    if (vrim > vtol) {
      turningFriction = -4.0*rpatch*muD*f/3.0;
    } else if (vrim < -vtol) {
      turningFriction = 4.0*rpatch*muD*f/3.0;
    } else {
      double effectiveMu = muS*vrim/vtol;
      turningFriction = -4.0*rpatch*effectiveMu*f/3.0;
    }
  }

  /////////////////////////////////
  // limit traction if necessary 
  /////////////////////////////////

  if (mat && mat->materialType == terrainMaterial::SOIL && f > 0) {
    maxTraction = mat->computeMaximumTraction(area, f);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("maxTraction: %.3f\n", maxTraction);
    }
    if (lastFp > maxTraction) {
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("-->limiting traction: %.3f -> %.3f\n", lastFp, maxTraction);
      }
      fp = fp*(maxTraction/lastFp);
      lastFp = maxTraction;
    }

    double limit = -4.0*rpatch*maxTraction/3;

    // note: turningFriction is negative
    if (turningFriction < limit) turningFriction = limit;
  }

  //l->addMoment(turningFriction*n, wheel->tcpPart);
  l->addForce(f*n + fresist, 
	      wheel->tcpPart->convertToWorldCoords(0), wheel->tcpPart);
  l->addForce(fp, worldPt, wheel->tcpPart);

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(t);
    PRINT_TRIPLE(worldPt);
    logPrintf("disp: %.4f  v: %.3f  f: %.3f kvLim: %.3f\n", 
	      disp, v, f, kvLim);
    logPrintf("  area: %.3fcm^2 (%.5fm^2)  psi: %.3f\n",
	      area*1e4, area, psi);
    logPrintf("  turning friction: %.3f\n", turningFriction);
    PRINT_TRIPLE(turningFriction*n);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(l->x);
    PRINT_TRIPLE(l->v);
    PRINT_TRIPLE(l->omega);
    PRINT_TRIPLE(vc);
    PRINT_TRIPLE(v*n);
    PRINT_TRIPLE(vp);
    PRINT_TRIPLE(fp);
    PRINT_TRIPLE(l->getFext());
    PRINT_TRIPLE(l->getNext());
  }

  return 1;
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

  //////////////////////////////
  // compute the correct depth
  //////////////////////////////

  // vector along width of wheel
  triple wv = wheel->axis()*wheel->width;

  // compute radial vector in plane of n
  triple rv = -(n - (n*wheel->axis())*wheel->axis())*wheel->radius;

  // depth on inner side
  triple v1 = wheel->center() + rv - worldPt;
  double d1 = v1*n;
  double d2 = d1 + wv*n;

  /*
  PRINT_TRIPLE(wheel->center());
  PRINT_TRIPLE(v1);
  logPrintf("depth: %.3f  d1: %.3f  d2: %.3f\n", dc->depth, d1, d2);
  */

  if (d1 < d2) depth = -d1;
  else depth = -d2;

  if (depth < 0) depth = 0;

  bodyPt = l->Tinv(worldPt + depth*dc->n);

  return 1;
}


//////////////////////////////////////////////////////////////////////
//
// int wheelContactInfluence::apply(void)  
//
//////////////////////////////////////////////////////////////////////
int wheelContactInfluence::apply(void) { 
  triple t = l->T(bodyPt);
  double disp = fabs((t - worldPt)*n);
  double f;
  //triple vc = l->Tdot(bodyPt);
  triple vc = l->v + (l->omega ^ (worldPt - l->x));
  double v = vc * n;
  triple vp = vc - v*n;
  triple fp = 0;
  terrainMaterial *mat = NULL;

  lastDisp = disp;

  if (dc->cdr2->owner && IS_OF_TYPE(dc->cdr2->owner, terrainModel, 1) &&
      dc->cdr2->objectCBdata) {
    // use terrainMaterial to compute forces
    mat = (terrainMaterial *)(dc->cdr2->objectCBdata);
  }

  v = l->v * n;

  //verboseLevel = SO_ERRORS;

  //////////////////////////////
  // compute patch area
  //////////////////////////////
  double r2 = wheel->radius - fabs(disp);
  double rpatch = sq(wheel->radius) - sq(r2);
  rpatch = sqrt(rpatch);
  area = sqrt(rpatch)*wheel->width;

  if (IS_OF_TYPE(wheel, rubberWheel, 1)) {
    f = disp*kp;
  } 
#if 0
  //////////////////////////////
  // compute modified tire 
  // volume & pressure
  //////////////////////////////
  double rcubed = wheel->radius*sq(wheel->radius);
  double vol = (4.0/3.0)*M_PI*rcubed - M_PI*disp*disp*(wheel->radius - disp/3);
  double origVol = (4.0/3.0)*M_PI*rcubed;

  psi = wheel->psi*origVol/vol;
  f = area*psi/1.45e-4;
#endif

  double zw = 0;

  //////////////////////////////
  // compute damping force
  //////////////////////////////

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("\nwheelContactForce::apply() link %d:\n", l->idx);
    logPrintf("disp: %.3f  v: %.3f  f: %.3f\n", disp, v, f);
    logPrintf("mat = %p  type = %d\n", mat, mat ? mat->materialType : -1);
  }

  // note: f is always positive
  double dampingForce = -v*wheel->kv;
  if (v < -0.002) {
    if (dampingForce > f) dampingForce = f;
  } else if (v > 0.002) {
    if (dampingForce < -0.2*f) dampingForce = -0.2*f;
  } else dampingForce = 0;
  
  f += dampingForce;
  
  if (mat && mat->materialType == terrainMaterial::SOIL) {
    //////////////////////////////
    // compute sinkage
    //////////////////////////////
    double dwDz = -r2/rpatch;
    zw = mat->computeSinkage(f, rpatch*2, area, dwDz, disp);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("disp: %.3f  zw: %.3f  f: %.3f\n", disp, zw, f);
    }
  }

  double vpMag = abs(vp);
  double omegaN = l->omega * n;
  double turningFriction = 0;
  triple fresist = 0;
  double maxTraction = 0;
  double fr = 0;

  //////////////////////////////////////////////////
  // compute rolling resistance
  //////////////////////////////////////////////////

  if (mat && mat->materialType == terrainMaterial::SOIL) {
    if (zw > 0) {
      fr = mat->computeRollingResistance(f, rpatch*2, area, zw);

      if (verboseLevel >= SO_DEBUG) {
	logPrintf("fr = %.3f\n", fr);
      }
    }
  }
   
  // compute lateral velocity of wheel (not contact patch)
  triple wheelV = l->v - ((l->v*n)*n);
  double vpMag2 = abs(wheelV);

  if (f > 0) {
    fr += wheel->internalResistance*f;
  }

  if (vpMag2 > vtol) {
    // moving; use full force, in direction opposing velocity
    fresist = wheelV*(-fr/vpMag2);
  } else if (abs(vp) > 1e-5) {
    // creep; use force proportional to abs(wheelV)/vtol, opposing velocity
    fresist = wheelV*(-fr/vtol);
  }

  //////////////////////////////
  // compute frictional force
  //////////////////////////////

  if (vpMag > vtol && f > 0) {
    fp = vp*(-muD*f/vpMag);
  } else if (f > 0) {
    fp = vp*(-muS*f/vtol);
  }

  lastOmegaN = fabs(omegaN);
  lastNn = fabs(turningFriction);

  lastFp = abs(fp);
  lastVp = vpMag;

  //////////////////////////////
  // compute turning friction
  //////////////////////////////
    
  if (f > 0) {
    double vrim = omegaN*rpatch;
    if (vrim > vtol) {
      turningFriction = -4.0*rpatch*muD*f/3.0;
    } else if (vrim < -vtol) {
      turningFriction = 4.0*rpatch*muD*f/3.0;
    } else {
      double effectiveMu = muS*vrim/vtol;
      turningFriction = -4.0*rpatch*effectiveMu*f/3.0;
    }
  }

  /////////////////////////////////
  // limit traction if necessary 
  /////////////////////////////////

  if (mat && mat->materialType == terrainMaterial::SOIL && f > 0) {
    maxTraction = mat->computeMaximumTraction(area, f);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("maxTraction: %.3f\n", maxTraction);
    }
    if (lastFp > maxTraction) {
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("-->limiting traction: %.3f -> %.3f\n", lastFp, maxTraction);
      }
      fp = fp*(maxTraction/lastFp);
      lastFp = maxTraction;
    }

    double limit = -4.0*rpatch*maxTraction/3;

    // note: turningFriction is negative
    if (turningFriction < limit) turningFriction = limit;
  }

  l->addMoment(turningFriction*n, wheel->tcpPart);
  l->addForce(f*n + fresist, 
	      wheel->tcpPart->convertToWorldCoords(0), wheel->tcpPart);
  l->addForce(fp, worldPt, wheel->tcpPart);

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(t);
    PRINT_TRIPLE(worldPt);
    logPrintf("disp: %.4f  v: %.3f  f: %.3f dampingForce: %.3f\n", 
	      disp, v, f, dampingForce);
    logPrintf("  area: %.3fcm^2 (%.5fm^2) \n",
	      area*1e4, area);
    logPrintf("  turning friction: %.3f\n", turningFriction);
    PRINT_TRIPLE(turningFriction*n);
    PRINT_TRIPLE(n);
    PRINT_TRIPLE(l->x);
    PRINT_TRIPLE(l->v);
    PRINT_TRIPLE(l->omega);
    PRINT_TRIPLE(vc);
    PRINT_TRIPLE(v*n);
    PRINT_TRIPLE(vp);
    PRINT_TRIPLE(fp);
    PRINT_TRIPLE(l->getFext());
    PRINT_TRIPLE(l->getNext());
  }

  return 1;
}



//////////////////////////////////////////////////////////////////////
//
// simpleFoot methods
//
//////////////////////////////////////////////////////////////////////
paramSpec * simpleFoot::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "length",    "foot length (m)",    0.5, NULL, NULL, NULL },
    { "diameter",  "tube diameter (m)",  0.5, NULL, NULL, NULL },
    { "thickness", "tube thickness (m)", 0.1, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
  return specs;
}

connectorSpec * simpleFoot::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
    { "connector",  "connector to foot" },
    { NULL, NULL }
  };
  return specs;
}

int simpleFoot::createGeometry(module::handedness which) {
  double l = getParam(0)->val;
  double d = getParam(1)->val;
  double t = getParam(2)->val;

  as = new assembly;
  part *p = new part;
  mpoly *footPad = makeRegularPrism(8, t, d/2, 2700, G_BLACK);
  ptrList *tubeList = makeRegularHollowPrism(8, l-t, d/2, t, 2700, 
					     G_PURPLE1);
  
  mpoly *lowDetailTube = makeRegularPrism(lowDetailTubeNumSides, 
					  l, d/2, 2700, G_PURPLE1);
  transformPolyListCoords(tubeList, triple(0, 0, t), quaternion(0));
  as->addPart(p);
  as->root = p;
  p->addMPolyList(tubeList);
  p->addMPoly(footPad);
  p->addBPoly(lowDetailTube);
  delete tubeList;
  p->name = "simpleFoot";

  connector *c = new connector(p);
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
// hexapodBase methods
//
//////////////////////////////////////////////////////////////////////
paramSpec * hexapodBase::getParamSpec(void) const {
  static paramSpec specs[] = {
    { "length",    "overall length (m)",  1.0, NULL, NULL, NULL },
    { "height",    "base height (m)",     0.5, NULL, NULL, NULL },
    { "width",     "base width (m)",      0.5, NULL, NULL, NULL },
    { "thickness", "base thickness (m)",  0.1, NULL, NULL, NULL },
    { NULL, NULL, 0.0, NULL, NULL, NULL }
  };
  return specs;
}

connectorSpec * hexapodBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
    { "ctx-base-front", "connector to front of body (??)" },
    { "ctx-base-back",  "connector to back of body (??)" },
    { "ctx-fl-leg",     "connector to front left leg (??)" },
    { "ctx-fr-leg",     "connector to front right leg (??)" },
    { "ctx-ml-leg",     "connector to middle left leg (??)" },
    { "ctx-mr-leg",     "connector to middle right leg (??)" },
    { "ctx-bl-leg",     "connector to back left leg (??)" },
    { "ctx-br-leg",     "connector to back right leg (??)" },
    { NULL, NULL }
  };
  return specs;
}

int hexapodBase::createGeometry(handedness which) {
  double l = getParam(0)->val;
  double h = getParam(1)->val;
  double w = getParam(2)->val;
  double t = getParam(3)->val;

  as = new assembly;
  // origin is at center rear of part
  // x axis points left
  // y axis points up
  // z axis points from rear to front (origin at rear)
  // two connectors, one at each end
  part *p = makeBoxBeam(l, w-2*t, w, h-2*t, h, 2700, 1, G_GREY1);
  as->addPart(p);
  as->root = p;
  p->name = "hexapodBase";
  logPrintf("##root: %p (%s)\n", p, p->name);

  baseType = FREE_BASE;

  transformPartCoords(p, triple(0, 0, h/2),
		      quaternion(cos(-M_PI/4), sin(-M_PI/4)*triple(1, 0, 0)));
  p->getConnector(0)->rotate(tmatrix::x, M_PI);
  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  // now, x is right
  // y points from rear to front
  // z is up
  
  // add 6 connectors, one per leg, numbered 2-7
  for (int i = 0; i < 3; i++) {
    double x = w/2;
    double y = (1.0-0.5*i)*l;
    double z = h/2;

    // create the left-hand connector
    connector *c = new connector(p, i*2+2);
    c->frame = tmatrix(0, -M_PI/2, 0, -x, y, z);
    // create the left-hand connector
    as->addConnector(c);
    legConnectors[i*2] = c;

    c = new connector(p, i*2+3);
    c->frame = tmatrix(0, M_PI/2, 0, x, y, z);
    as->addConnector(c);
    legConnectors[i*2+1] = c;
  }

  // add final connector on top
  connector *c = new connector(p, 8);
  c->frame = tmatrix(0, 0, 0, 0, l/2, h/2);
  assignConnectorIDs();

  bzero(chains, 6*sizeof(void *));
  bzero(endPoints, 6*sizeof(void *));

  return 1;
}

int hexapodBase::postInstantiationInit(void) {
  int i, j;

  for (i = 0; i < 6; i++) {
    part *p = legConnectors[i]->getOtherPart();
    logPrintf("## connector %d: p = %p (%s) other = %p (%s)\n", i, 
	      legConnectors[i]->p, legConnectors[i]->p->name, 
	      p, p ? p->name : "NULL");
    if (!p) continue;
    logPrintf("## other's children: %d\n## ", p->children->n);
    for (j = 0; j < p->children->n; j++) {
      part *child = (part *)(p->children->list[j]);
      logPrintf("[%p %s] ", child, child ? child->name : "NULL");
    }
    logPrintf("\n");

    for (j = 0; j < cfg->numChains(); j++) {
      serialChain *c = cfg->getChain(j);
      joint *jt = c->getJoint(0);
      if (!jt) continue;
      
      logPrintf("##chain %d:\n", j);
      part *p2 = jt->c1->p;
      logPrintf("##p2: %p %s\n", p2, p2->name);
      if (p2 != p) {
	p2 = jt->c0->p;
      }
      while (p2 && (p2 != p)) {
	logPrintf("##p2: %p %s\n", p2, p2->name);
	if (p2->parent) {
	  p2 = p2->parent;
	} else {
	  if (p2->l->parentJoint) {
	    part *p3 = p2->l->parentJoint->c0->p;
	    if (p3 == p2) {
	      p3 = p2->l->parentJoint->c1->p;
	    }
	    p2 = p3;
	  } else p2 = NULL;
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

