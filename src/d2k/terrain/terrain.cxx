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

#define D2K_INTERNAL
#include <globals.h> 
#include <configuration.h>
#include <mathClasses.h>
#include <evaluator.h>
#include <paramParser.h>
#include <terrain.h>
#include <locomotion.h>
#include <constraint.h>
#include <intersect.h>
#include <collision.h>
#include <patch.h>

DEFINE_CLASS_ID(terrainModel);
DEFINE_CLASS_ID(compliantTerrain);
DEFINE_CLASS_ID(rigidTerrain);



terrainContact::~terrainContact(void) { 
  if (patch) delete patch; 
}

//////////////////////////////////////////////////////////////////////
//
// methods for terrainModel
//
//////////////////////////////////////////////////////////////////////
int terrainModel::evInit(evaluator *Ev) {
  int retval = evComponent::evInit(Ev);

  cd = (collisionDetector *)(ev->getEvComponentByLabel("terrainIntersector"));
  
  if (cd) {
    if (!cd->createITris) {
      logError("terrainModel::evInit");
      logPrintf("  %s %s must have createITris = 1 to be used\n",
		cd->className(), cd->label);
      logPrintf("  by terrainModel for terrain intersection tests.\n");
      retval = 0;
    }
    if (cd->checkSelfCollisions != CD_NONE) {
      logError("terrainModel::evInit");
      logPrintf("  %s %s should have checkSelfCollisions = CD_NONE\n",
		cd->className(), cd->label);
      logPrintf("  for computing terrain intersection.\n");
      retval = 0;
    }
  } else {
    logWarning("terrainModel::evInit");
    logPrintf("  couldn't find any collision detectors\n");
    logPrintf("  named 'terrainIntersector' for use in\n");
    logPrintf("  computing terrain contacts.\n");
  }
  return retval;
}

int terrainModel::init(configuration *Cfg) {
  int retval = 1;

  if (!evComponent::init(Cfg)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainModel::init()");
      logPrintf("  evComponent::init() returned 0\n");
    }
    return 0;
  }

  if (useEndPoints()) {
    for (int i = 0; i < cfg->numEndPoints(); i++) {
      pts.addPtr(NULL);
      if (IS_OF_TYPE(cfg->getEndPoint(i)->tool, locomotorModule, 1)) {
	cfg->getEndPoint(i)->useAppliedForce = 1;
      }
    }
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("terrainModel::init(): %d endpoints\n", pts.n);
  }

  for (int i = 0; i < cfg->numEndPoints(); i++) {
    if (IS_OF_TYPE(cfg->getEndPoint(i)->tool, wheelModule, 1)) {
      wheelModule *wm = (wheelModule *)(cfg->getEndPoint(i)->tool);
      if (wm->radius < 0 || wm->width < 0) {
	if (verboseLevel >= SO_ERRORS) {
	  logError("terrainModel::init");
	  logPrintf("  wheel module %d (%s) has radius = %.1f, width = %.1f\n",
		    wm->radius, wm->width);
	  logPrintf("  Make sure the radius and width are properly set.\n");
	}
	return 0;
      }
    }
  }

  if (cd) {
    // need to add collision detection models for locomotor links
    for (int i = 0; i < cfg->numEndPoints(); i++) {
      pts.addPtr(NULL);
      if (IS_OF_TYPE(cfg->getEndPoint(i)->tool, locomotorModule, 1)) {
	cd->addLinkModel(cfg->getEndPoint(i)->l, cfg->getEndPoint(i));
      }
    }
    retval = cd->createLinkObstaclePairs();
  }

  return retval;
}

int terrainModel::cleanup(void) {
  for (int i = 0; i < numContacts(); i++) {
    delete getContact(i);
  }
  contacts.clear();
  pts.clear();
  return evComponent::cleanup();
}

int terrainModel::readParams(paramParser *parser) {
  checkViolations = 0;
  
  parser->QGET_INT(checkViolations);
  parser->QGET_DOUBLE(tol);
  parser->QGET_INT(verboseLevel);

  return evComponent::readParams(parser);
}

int terrainModel::computeDisplacement(const triple &pt, triple *Disp, 
				      triple *xcontact, triple *N,
				      double *depth) {
  triple n, xc, disp;
  
  n = getNormal(pt);
  xc = getClosestPoint(pt);
  disp = xc-pt;

  if (Disp) *Disp = disp;
  if (N) *N = n;
  if (xcontact) *xcontact = xc;

  // if normal and displacement are < 90 degrees apart, then the contact
  // point is below the nominal surface.
  if (depth) {
    *depth = disp*n;
    return (*depth >= -tol);
  } 
  return (disp*n >= -tol);
}

int terrainModel::computeContacts(void) {
  int i, j, k;
  int retval = 1;

  if (cd) {
    // delete old contacts
    for (i = 0; i < contacts.n; i++) {
      terrainContact *tc = (terrainContact *)(contacts.list[i]);
      breakContact(tc);
      if (tc->otherData) {
	contactConstraint *cc = (contactConstraint *)(tc->otherData);
	delete cc;
      }
      delete tc;
    }
    contacts.clear();

    // compute intersections btw objects
    ptrList *oiList = cd->computeIntersections();
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("terrainModel::computeContacts\n");
      logPrintf("  oiList: %p  # cdois: %d\n", oiList, oiList ? oiList->n : 0);
    }
    if (oiList) {
      // loop over all pairs of intersecting objects
      for (i = 0; i < oiList->n; i++) {
	cdObjectIntersection *cdoi = (cdObjectIntersection *)(oiList->list[i]);
	
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("cdoi %d: %p   %d triIntersections\n", 
		    i, cdoi, cdoi->triIntersections.n);
	}

	endPointRec *endPt = (endPointRec *)(cdoi->o1->userData);
	if (!endPt) {
	  logError("terrainModel::computeContacts");
	  logPrintf("  userData field for %s %p (idx = %d) is NULL.\n",
		    cdoi->o1->className(), cdoi->o1, cdoi->o1->index);
	  retval = 0;
	  continue;
	}

	if (IS_OF_TYPE(endPt->tool, footModule, 1)) {
	  ptrList *patches = computeContactPatches(cdoi);
	  footModule *fm = (footModule *)(endPt->tool);

	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    if (checkViolations && patch->depth > tol) {
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("terrainModel: depth > tol; returning early\n");
	      }
	      for (k = 0; k < patches->n; k++) {
		contactPatch *patch = (contactPatch *)(patches->list[k]);
		delete patch;
	      }
	      delete patches;
	      return -1;
	    }
	  }
	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    terrainContact *tc = newContact();
	    tc->pt = endPt;
	    tc->l = endPt->l;
	    tc->xcontact = patch->pt + patch->depth*patch->n;
	    tc->xlink = tc->l->Tinv(patch->pt);
	    tc->xworld = patch->pt;
	    tc->xdisp = tc->xcontact - tc->xworld;
	    tc->n = patch->n;
	    tc->sliding = -1;  // check
	    tc->otherData = NULL;
	    tc->depth = tc->maxDepth = patch->depth;
	    tc->patch = patch;
	    tc->isWheel = 0;
	    tc->m = fm;

	    contacts.addPtr(tc);
	    makeContact(tc);

	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("contact %d made: module %p\n", i, fm);
	      PRINT_TRIPLE(tc->xworld);
	      PRINT_TRIPLE(endPt->xworld);
	      PRINT_TRIPLE(tc->xlink);
	      PRINT_TRIPLE(fm->xlink);
	    }
	  }
	  delete patches;
	} else if (IS_OF_TYPE(endPt->tool, sphericalWheel, 1)) {
	  wheelModule *wm = (wheelModule *)(endPt->tool);
	  wm->computeWheelTransforms();
	  ptrList *patches = computeContactPatches(cdoi);

	  if (checkViolations) {
	    for (j = 0; j < patches->n; j++) {
	      contactPatch *patch = (contactPatch *)(patches->list[j]);
	      if (patch->depth > tol) {
		if (verboseLevel >= SO_DEBUG) {
		  logPrintf("terrainModel: depth > tol; returning early\n");
		}
		for (k = 0; k < patches->n; k++) {
		  contactPatch *patch = (contactPatch *)(patches->list[k]);
		  delete patch;
		}
		delete patches;
		return -1;
	      }
	    }
	  }
	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    terrainContact *tc = newContact();
	    tc->pt = endPt;
	    tc->l = endPt->l;
	    tc->xcontact = patch->pt + patch->depth*patch->n;
	    tc->xlink = tc->l->Tinv(patch->pt);
	    tc->xworld = patch->pt;
	    tc->xdisp = tc->xcontact - tc->xworld;
	    tc->n = patch->n;
	    tc->sliding = -1;  // check
	    tc->otherData = NULL;
	    tc->depth = tc->maxDepth = patch->depth;
	    tc->patch = patch;
	    tc->isWheel = 1;
	    tc->m = wm;

	    contacts.addPtr(tc);
	    makeContact(tc);
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("contact %d made: module %p\n", i, wm);
	      PRINT_TRIPLE(tc->xcontact);
	      PRINT_TRIPLE(tc->xworld);
	      PRINT_TRIPLE(endPt->xworld);
	      PRINT_TRIPLE(tc->xlink);
	      PRINT_TRIPLE(wm->xlink);
	      logPrintf("depth = %.3f\n", tc->depth);
	    }	
	  }	
	  delete patches;

	} else if (IS_OF_TYPE(endPt->tool, wheelModule, 1)) {
	  wheelModule *wm = (wheelModule *)(endPt->tool);
	  wm->computeWheelTransforms();
	  // intersections found; now compute contact patches
	  ptrList *patches = computeWheelContacts(wm, cdoi);
	  // next, compute constraints from patches

	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    if (checkViolations && patch->depth > tol) {
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("terrainModel: depth > tol; returning early\n");
	      }
	      for (k = 0; k < patches->n; k++) {
		contactPatch *patch = (contactPatch *)(patches->list[k]);
		delete patch;
	      }
	      delete patches;
	      return -1;
	    }
	  }
	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    terrainContact *tc = newContact();
	    tc->pt = endPt;
	    tc->l = endPt->l;
	    tc->xcontact = patch->pt + patch->depth*patch->n;
	    tc->xlink = tc->l->Tinv(patch->pt);
	    tc->xworld = patch->pt;
	    tc->xdisp = tc->xcontact - tc->xworld;
	    tc->n = patch->n;
	    tc->sliding = -1;  // check
	    tc->otherData = NULL;
	    tc->depth = tc->maxDepth = patch->depth;
	    tc->patch = patch;
	    tc->isWheel = 1;
	    tc->m = wm;

	    contacts.addPtr(tc);
	    makeContact(tc);
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("contact %d made: module %p\n", i, wm);
	    }
	  }
	  delete patches;

	} else {
	  // uh do something ELSE
	}
      }
      if (verboseLevel >= SO_INFO) {
	extern int patchDebugCount;
	logPrintf("pcnt: %d #contacts: %d\n", patchDebugCount,
		  contacts.n);
      }
      cd->freeIntersectionList(oiList);
    }
  } else if (useEndPoints()) {
    for (int i = 0; i < pts.n; i++) {
      terrainContact *c = (terrainContact *)(pts.list[i]);
      if (c) {
	// check to see if existing contacts are broken
	if (!computeDisplacement(c->pt->xworld, &c->xdisp, &c->xcontact, 
				 &c->n, &c->depth)) {
	  // contact broken - remove contact
	  if (verboseLevel >= SO_DEBUG) logPrintf("contact %d broken\n", i);
	  breakContact(c);
	  contacts.removePtr(c);
	  pts.list[i] = NULL;
	  if (c->otherData) {
	    contactConstraint *cc = (contactConstraint *)(c->otherData);
	    delete cc;
	  }
	} 
	if (checkViolations && c->depth > tol) return -1;
      } else {
	// need to see if new contact has been made
	endPointRec *pt = cfg->getEndPoint(i);
	if (IS_OF_TYPE(pt->tool, locomotorModule, 1)) {
	  // use TCP as contact point
	  triple xc, n, xdisp;
	  double depth;
	  if (computeDisplacement(pt->xworld, &xdisp, &xc, &n, &depth)) {
	    if (checkViolations && depth > tol) return -1;
	    c = newContact();
	    c->pt = pt;
	    c->l = pt->l;
	    c->xcontact = xc;
	    c->xworld = pt->xworld;
	    c->xlink = pt->tool->xlink;
	    c->n = n;
	    c->xdisp = xdisp;
	    c->sliding = -1;  // don't know yet
	    c->maxDepth = c->depth = depth;

	    contacts.addPtr(c);
	    pts.list[i] = c;
	    makeContact(c);
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("contact %d made\n", i);
	      PRINT_TRIPLE(c->xcontact);
	      PRINT_TRIPLE(c->xworld);
	      PRINT_TRIPLE(c->xlink);
	      PRINT_TRIPLE(c->xdisp);
	      PRINT_TRIPLE(c->n);
	    }
	  }
	}
      }
    }
  } else {
    logError("terrainModel::computeContacts");
    logPrintf("  no collision detector, and useEndPoints() = 0\n");
    logPrintf("  perhaps %s should supply this function, or the\n",
	      className());
    logPrintf("  setup files should be changed.\n");
    return 0;
  }

  return retval;
}

int terrainModel::update(int &violated) {
  int lastContacts = numContacts();
  int retval = 1;


  int val = computeContacts();

  violated = 0;

  if (!val) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainModel::update");
      logPrintf("  %s::computeContacts failed.\n", className());
      retval = 0;
    }
  }
  if (val < 0) {
    // need to return early and back up simulation to a previous time step
    logPrintf("terrainModel: violated = -1\n");
    violated = -1;
    return 1;
  }

  if (numContacts() > 0 || lastContacts > 0) {
    if (hasConstraints() && !updateConstraints()) {
      if (verboseLevel >= SO_ERRORS) {
	logError("terrainModel::update");
	logPrintf("  %s::updateConstraints failed.\n", className());
	retval = 0;
      }
    }
    if (hasForceModel() && !updateContactForces()) {
      if (verboseLevel >= SO_ERRORS) {
	logError("terrainModel::update");
	logPrintf("  %s::updateContactForces failed.\n", className());
	retval = 0;
      }
    }
  }

  return retval;
}


//////////////////////////////////////////////////////////////////////
//
// methods for compliantTerrain
//
//////////////////////////////////////////////////////////////////////

compliantTerrain::compliantTerrain(void) {
  // 10kg mass sinks 1cm under 1g
  // -> 10*9.8/0.01
  kp = 9800;
  kv = 626;
  kd = 600;
  muS = 0.7;
  muD = 0.5;
}

compliantTerrain::~compliantTerrain(void) {
}

int compliantTerrain::readParams(paramParser *parser) {
  parser->QGET_DOUBLE(kp);
  parser->QGET_DOUBLE(kv);
  parser->QGET_DOUBLE(kd);
  parser->QGET_DOUBLE(muS);
  parser->QGET_DOUBLE(muD);

  return terrainModel::readParams(parser);
}

int compliantTerrain::getRange(triple &min, triple &max) {
  min = triple(-10, -10, 0);
  max = triple(10, 10, 0);
  return 1;
}

double compliantTerrain::getHeight(double x, double y) {
  return 0;
}

triple compliantTerrain::getNormal(const triple &pt) {
  return triple(0, 0, 1);
}

triple compliantTerrain::getClosestPoint(const triple &pt) {
  triple pt2(pt);
  
  pt2(2) = getHeight(pt(0), pt(1));
  return pt2;
}

int compliantTerrain::updateContactForces(void) {
  int i;

  // first, clear tool forces & torques
  for (int i = 0; i < numContacts(); i++) {
    terrainContact *c = (terrainContact *)(contacts(i));
    if (c->pt) {
      c->pt->tipForce = 0;
      c->pt->tipTorque = 0;
    }
  }

  cfg->computeLinkVelocities();

  for (int i = 0; i < numContacts(); i++) {
    terrainContact *c = (terrainContact *)(contacts(i));

    triple xn = -c->n*(c->n*c->xdisp);
    triple xp = -c->xdisp - xn;

    triple vel = c->l->v + 
      (c->l->omega ^ (c->xcontact - c->l->x));
    triple vn = (vel*c->n)*c->n;
    triple vp = vel-vn;
    
    triple fv = -kv*vn;
    triple fd = 0;
    if (abs(vn) > 1e-3) {
      fd = -kd*vn/abs(vn);
    }
    triple fn = -kp*xn*abs(xn) + fv + fd;

    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(c->n);
      PRINT_TRIPLE(c->l->v);
      PRINT_TRIPLE(c->l->omega);
      PRINT_TRIPLE(c->xdisp);
      PRINT_TRIPLE(xn);
      PRINT_TRIPLE(xp);
      PRINT_TRIPLE(vel);
      PRINT_TRIPLE(vn);
      PRINT_TRIPLE(vp);
      PRINT_TRIPLE(fn);
      PRINT_TRIPLE(fv);
      PRINT_TRIPLE(fd);
      logPrintf("depth: %.3f\n", c->depth);
    }

    if (c->sliding == -1) {
      // new contact; need to figure out if contact is sliding or not
      if (abs(vp) > 1e-3) c->sliding = 1;
      else c->sliding = 0;
    } 

    triple f;
    triple fp;

    if (c->sliding == 1) {
      if (abs(vp) < 1e-4) c->sliding = 0;
      else {
	// sliding
	fp = -abs(fn)*muD*vp;
      }
    }
    
    if (c->sliding == 0) {
      // not currently sliding
      triple fp = kp*xp;
      
      if (abs(fp) > muS*abs(fn)) {
	// parallel force is greater than maximum frictional force;
	// reduce it and set sliding flag
	fp = fp*muD*abs(fn)/abs(fp);
	c->sliding = 1;
      }
    } 
    f = -(fn + fp);
    c->pt->tipForce += f;
    if (IS_OF_TYPE(c->m, wheelModule, 1)) {
      // contact point isn't at TCP (TCP is on wheel axis), so we
      // need to add a torque component
      c->pt->tipTorque += (c->xcontact - c->pt->xworld) ^ f;
    }

    if (verboseLevel >= SO_DEBUG) {
      PRINT_TRIPLE(f);
      PRINT_TRIPLE(fn);
      PRINT_TRIPLE(fp);
      PRINT_TRIPLE(c->pt->tipForce);
      PRINT_TRIPLE(c->pt->tipTorque);
    }
  }
  return 1;
}



//////////////////////////////////////////////////////////////////////
//
// methods for rigidTerrain
//
//////////////////////////////////////////////////////////////////////

rigidTerrain::rigidTerrain(void) {
  // 10kg mass sinks 1cm under 1g
  // -> 10*9.8/0.01
  kr = 0.0;
  kp = -1;
  muS = 0.7;
  muD = 0.5;
  tol = 3e-3;
}

int rigidTerrain::readParams(paramParser *parser) {
  parser->QGET_DOUBLE(kr);
  parser->QGET_DOUBLE(kp);
  parser->QGET_DOUBLE(muS);
  parser->QGET_DOUBLE(muD);

  return terrainModel::readParams(parser);
}

int rigidTerrain::cleanup(void) {
  for (int i = 0; i < numConstraints(); i++) {
    delete getConstraint(i);
  }
  return terrainModel::cleanup();
}

int rigidTerrain::getRange(triple &min, triple &max) {
  min = triple(-10, -10, 0);
  max = triple(10, 10, 0);
  return 1;
}

double rigidTerrain::getHeight(double x, double y) {
  return 0;
}

triple rigidTerrain::getNormal(const triple &pt) {
  return triple(0, 0, 1);
}

triple rigidTerrain::getClosestPoint(const triple &pt) {
  triple pt2(pt);
  
  pt2(2) = getHeight(pt(0), pt(1));
  return pt2;
}

int rigidTerrain::makeContact(terrainContact *c) {
  contactConstraint *cc;
  
  if (muS <= 0) {
    cc = new contactConstraint(cfg, 
			       c->pt->c, c->pt->linkIndex,
			       c->xlink, c->xcontact,
			       c->n, tol);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("rigidTerrain::makeContact: adding contactConstraint %p\n", 
		cc);
    }
  } else {
    if (c->isWheel) {
      wheelContact *wc;
      wc = new wheelContact(cfg, 
			    c->pt->c, c->pt->linkIndex,
			    c->xlink, c->xcontact,
			    c->n, 
			    c->wm()->center(), c->wm()->omega(),
			    tol);
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("rigidTerrain::makeContact: adding wheelContact %p\n", 
		  wc);
      }
      wc->muS = muS;
      wc->muD = muD;
      cc = wc;
    } else {
      frictionContact *fc;
      fc = new frictionContact(cfg, 
			       c->pt->c, c->pt->linkIndex,
			       c->xlink, c->xcontact,
			       c->n, tol);
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("rigidTerrain::makeContact: adding frictionContact %p\n", 
		  fc);
      }
      fc->muS = muS;
      fc->muD = muD;
      cc = fc;
    }
  }
  if (kp > 0) {
    cc->allocatePosLimits();  
    cc->_hasPosLimit[0] = 1; 
    // we'll set the force later in updateConstraints(),
    // since that needs to be done for both new and old contacts
  }
  cc->verboseLevel = verboseLevel;   
  c->otherData = cc;
  constraints.addPtr(cc);
  return cfg->addConstraint(cc);
}

int rigidTerrain::breakContact(terrainContact *c) {
  contactConstraint *cc = (contactConstraint *)(c->otherData);
  constraints.removePtr(cc);
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("rigidTerrain::breakContact: removing constraint %p\n", cc);
  }
  return cfg->removeConstraint(cc);
}

int rigidTerrain::updateConstraints(void) {
  for (int i = 0; i < numContacts(); i++) {
    terrainContact *tc = getContact(i);
    contactConstraint *cc = (contactConstraint *)(tc->otherData);
    if (kp <= 0) {
      // active if below surface
      cc->active = (tc->depth >= -tol);
    } else {
      // active only if (roughly) as deep or deeper than max depth
      cc->active = 1;
      if (tc->depth < tc->maxDepth - CONSTRAINT_TOL) {
	cc->active = 0;
      } else if (tc->depth > tc->maxDepth + CONSTRAINT_TOL) {
	tc->maxDepth = tc->depth;
      }
      cc->active = (tc->depth >= -tol);
      cc->maxForce[0] = (tc->depth)*kp;
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("contact %d [%p] = %s\n", i, cc, cc->className());
      if (kp > 0) {
	logPrintf("  depth = %g\n", tc->depth);
	logPrintf("  max   = %g\n", tc->maxDepth);
	logPrintf("  maxForce = %g\n", cc->maxForce[0]);
      }
      logPrintf("  active: %d\n", cc->active);
    }
  }

  return 1;
}

