#include <dynoLocal.h>
#pragma hdrstop
#include <dynoCollision.h>
#include <dynoConstraint.h>
#include <intersect.h>
#include <patch.h>

DEFINE_CLASS_ID(dynoContactor);

class cdRecord {
public:
  link *l;
  cdPolyhedronObstacle *o;
  dynoContactor::contactType type;
  userContactCB *cb;
  void *userData;
  double muS, muD;
  double kp, kv;

  cdRecord(link *L, dynoContactor::contactType Type,
	   double MuS, double MuD,
	   userContactCB *CB = NULL, void *UserData = NULL) {
    l = L; type = Type; muS = MuS; muD = MuD; cb = CB; userData = UserData;
    kp = kv = -1;
    o = NULL;
  }

  cdRecord(cdPolyhedronObstacle *O, double MuS, double MuD) {
    o = O; muS = MuS; muD = MuD;
    l = NULL; type = dynoContactor::OBSTACLE; cb = NULL; userData = NULL;
    kp = kv = -1;
  }
};

//////////////////////////////////////////////////////////////////////
//
// dynoContactor::dynoContactor(dynamicSystem *DS)
//
//////////////////////////////////////////////////////////////////////
dynoContactor::dynoContactor(dynamicSystem *DS) : dynoComponent(DS) {
  cd = new dynoCollisionDetector;
  checkViolations = 0;
  tol = 5e-3;
}

//////////////////////////////////////////////////////////////////////
//
// dynoContactor::~dynoContactor(void)
//
//////////////////////////////////////////////////////////////////////
dynoContactor::~dynoContactor(void) {
  int i;

  // FINISH - ~dynoContactor - delete cdrs, cd, etc
  for (i = 0; i < contacts.n; i++) {
    // FINISH
  }
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::update(int &violated)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::update(int &violated, int shortCircuit) {
  int val;
  int retval = 1;

  val = computeContacts(checkViolations && shortCircuit);
  
  violated = 0;

  if (val == -1 && checkViolations) {
    violated = -1;
    if (shortCircuit) return 1;
  } else if (val == 0) {
    logError("dynoContactor::update");
    logPrintf("computeContacts failed\n");
    return 0;
  }

  if (!updateConstraints()) {
    logError("dynoContactor::update");
    logPrintf("  updateConstraints failed\n");
    retval = 0;
  }

  // FINISH

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::addLink(link *l, contactType type, double muS, 
//                            double muD, userContactCB *cb = NULL, 
//                            void *userData = NULL)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::addLink(link *l, contactType type, double muS, double muD,
			   ptrList *whichParts,
			   userContactCB *cb, void *userData) {
  if (type == CYLINDER || type == SPHERE) {
    logError("dynoContactor::addLink");
    logPrintf("  use addRollingLink for CYLINDER and SPHERE contacts.\n");
    return 0;
  }

  cdRecord *rec = new cdRecord(l, type, muS, muD, cb, userData);
  recs.addPtr(rec);

  if (!cd->addLinkModel(l, whichParts, rec)) {
    logError("dynoContactor::addLink");
    logPrintf("  dynoCollisionDetector::addLinkModel failed\n");
    return 0;
  }
  cd->createLinkObstaclePairs();

  return 1;
}

int dynoContactor::addRollingLink(link *l, contactType type, double muS, 
				  double muD, dynoWheelInfo *winfo,
				  ptrList *whichParts) {
  if (type != CYLINDER && type != SPHERE) {
    logError("dynoContactor::addRollingLink");
    logPrintf("  use addLink for non-CYLINDER/SPHERE contacts\n");
    return 0;
  }

  cdRecord *rec = new cdRecord(l, type, muS, muD, NULL, winfo);
  recs.addPtr(rec);

  if (!cd->addLinkModel(l, whichParts, rec)) {
    logError("dynoContactor::addLink");
    logPrintf("  dynoCollisionDetector::addLinkModel failed\n");
    return 0;
  }
  cd->createLinkObstaclePairs();

  return 1;

}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::addMechanism(mechanism *m, contactType type, 
//                                 double muS, double muD,
//                                 userContactCB *cb = NULL, 
//                                 void *userData = NULL)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::addMechanism(mechanism *m, contactType type, 
				double muS, double muD,
				userContactCB *cb = NULL, 
				void *userData = NULL) {
  int i;

  for (i = 0; i < m->numLinks(); i++) {
    if (!addLink(m->getLink(i), type, muS, muD, NULL, cb, userData)) {
      logError("dynoContactor::addMechanism");
      logPrintf("  addLink failed for link %d\n", i);
      return 0;
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::addFixedObject(mpoly *p, double muS, double muD)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::addFixedObject(mpoly *p, double muS, double muD) {
  cdPolyhedronObstacle *o = new cdPolyhedronObstacle;
  o->setObstacle(p, 1);
  cd->addObstacle(o);

  cdRecord *rec = new cdRecord(o, muS, muD);
  o->userData = rec;
  recs.addPtr(rec);
  cd->createLinkObstaclePairs();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::removeLink(link *l)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::removeLink(link *l) {
  int i;

  for (i = 0; i < recs.n; i++) {
    cdRecord *rec = (cdRecord *)(recs(i));
    if (rec->l == l) {
      if (!l->cdb) {
	logError("dynoContactor::removeLink");
	logPrintf("  link %p (%d) does not have a cdBody\n",
		  l, l->idx);
	return 0;
      }
      cd->removeObject(l->cdb);
      recs.removePtr(i);
      delete l->cdb;
      l->cdb = NULL;
      delete rec;
      return 1;
    }
  }

  logWarning("dynoContactor::removeLink");
  logPrintf("  link was not found in list of objects\n");
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::removeObject(mpoly *p)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::removeObject(mpoly *p) {
  int i;

  for (i = 0; i < recs.n; i++) {
    cdRecord *rec = (cdRecord *)(recs(i));
    if (rec->o && rec->o->p == p) {
      cd->removeObject(rec->o);
      delete rec->o;
      recs.removePtr(i);
      delete rec;
      return 1;
    }
  }

  logWarning("dynoContactor::removeObject");
  logPrintf("  object was not found in list of objects\n");
  return 1;
  
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::computeContacts(void)
//
//////////////////////////////////////////////////////////////////////

int dynoContactor::computeContacts(int shortCircuit) {
  int i, j, k;
  int retval = 1;
  ptrList *patches = NULL;

  if (cd) {
    // delete old contacts
    for (i = 0; i < contacts.n; i++) {
      dynoContact *dc = (dynoContact *)(contacts.list[i]);
      if (!breakContact(dc)) {
	logError("dynoContactor::computeContacts");
	logPrintf("  breakContact failed\n");
	return 0;
      }
      delete dc;
    }
    contacts.clear();

    // compute intersections btw objects
    ptrList *oiList = cd->computeIntersections();
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::computeContacts\n");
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

	cdRecord *cdr = (cdRecord *)(cdoi->o1->userData);
	cdRecord *cdr2 = (cdRecord *)(cdoi->o2->userData);
	if (!cdr->l) {
	  cdr2 = cdr;
	  cdr = (cdRecord *)(cdoi->o2->userData);
	  if (!cdr->l) {
	    logError("dynoContactor::computeContacts");
	    logPrintf("  neither cdObject's cdRecord has a link.\n");
	    retval = 0;
	    continue;
	  }
	}
	
	switch(cdr->type) {
	case OBSTACLE:
	  logError("dynoContactor::computeContacts");
	  logPrintf("  invalid type OBSTACLE for link!\n");
	  retval = 0;
	  break;

	case DETECT_ONLY:
	  if (verboseLevel >= SO_INFO) {
	    logPrintf("detected collision\n");
	    fflush(logFP);
	  }
	  if (cdr->cb) {
	    retval &= (*cdr->cb)(cdr->userData, cdoi);
	  }
	  break;


	case USER:
	  if (cdr->cb) {
	    retval &= (*cdr->cb)(cdr->userData, cdoi);
	  } else {
	    logError("dynoContactor::computeContacts");
	    logPrintf("  no callback function specified for USER contact\n");
	    retval = 0;
	  }
	  break;

	case FRICTIONLESS:
	case POINT:
	case SPHERE:
	case CYLINDER:

	  if (cdr->type == CYLINDER) {
	    dynoWheelInfo *winfo = (dynoWheelInfo *)(cdr->userData);
	    winfo->update();
	    patches = computeWheelContacts(winfo, cdoi);
	  } else {
	    patches = computeContactPatches(cdoi);
	  }

	  for (j = 0; j < patches->n; j++) {
	    contactPatch *patch = (contactPatch *)(patches->list[j]);
	    if (shortCircuit && 
		!(cdr->type & COMPLIANT) &&
		patch->depth > tol) {
	      if (verboseLevel >= SO_DEBUG) {
		logPrintf("dynoContactor: depth > tol; returning early\n");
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
	    dynoContact *dc = newContact(cdr, cdr2, patch);

	    contacts.addPtr(dc);
	    if (!makeContact(dc)) {
	      logError("dynoContactor::computeContacts");
	      logPrintf("  makeContact failed\n");
	      return 0;
	    }
	  }
	  delete patches;
	  break;
	}
      }

      if (verboseLevel >= SO_INFO) {
	logPrintf("pcnt: %d #contacts: %d\n", patchDebugCount,
		  contacts.n);
      }
      cd->freeIntersectionList(oiList);
    }
  }
  
  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContact::newContact
//
//////////////////////////////////////////////////////////////////////

dynoContact *dynoContactor::newContact(cdRecord *cdrLink, cdRecord *cdrOther, 
				       contactPatch *patch) {
  dynoContact *dc = new dynoContact;
  
  dc->l = cdrLink->l;
  dc->xcontact = patch->pt + patch->depth*patch->n;
  dc->xlink = cdrLink->l->Tinv(patch->pt);
  dc->xworld = patch->pt;
  dc->xdisp = dc->xcontact - dc->xworld;
  dc->n = patch->n;
  dc->sliding = -1;  // check
  dc->otherData = NULL;
  dc->depth = dc->maxDepth = patch->depth;
  dc->patch = patch;
  dc->cdr1 = cdrLink;
  dc->cdr2 = cdrOther;

  return dc;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::makeContact(dynoContact *c)
//
//////////////////////////////////////////////////////////////////////

int dynoContactor::makeContact(dynoContact *c) {
  contactConstraint *cc = NULL;
  // FINISH
  
  if (c->cdr1->type & COMPLIANT) {
    ////////////////////////////////////////
    // compliant contact
    ////////////////////////////////////////

    // create influence
    // FINISH
    //i->muS = c->cdr1->muS*c->cdr2->muS;
    //i->muD = c->cdr1->muD*c->cdr2->muD;
  } else if (c->cdr1->type & FRICTIONLESS) {
    ////////////////////////////////////////
    // frictionless contact
    ////////////////////////////////////////
    cc = new contactConstraint(c->l, c->xlink, c->xcontact, c->n, tol);
    cc->verboseLevel = constraintVerboseLevel;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding contactConstraint %p\n", 
		cc);
    }

  } else if (c->cdr1->type & (SPHERE | CYLINDER)) {
    ////////////////////////////////////////
    // rolling contact
    ////////////////////////////////////////
    rollingContact *wc;
    triple center, omega;
    wc = new rollingContact(c->l, c->xlink, c->xcontact,
			    c->n, center, omega,
			    tol);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding rollingContact %p\n", 
		wc);
    }
    wc->muS = c->cdr1->muS * c->cdr2->muS;
    wc->muD = c->cdr1->muD * c->cdr2->muD;
    cc = wc;
  } else {
    ////////////////////////////////////////
    // rolling contact
    ////////////////////////////////////////
    frictionContact *fc;
    fc = new frictionContact(c->l, c->xlink, c->xcontact, c->n, tol);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding frictionContact %p\n", 
		fc);
    }
    fc->muS = c->cdr1->muS * c->cdr2->muS;
    fc->muD = c->cdr1->muD * c->cdr2->muD;
    cc = fc;
  }
  if (cc) {
    cc->verboseLevel = verboseLevel;   
    c->otherData = cc;

    if (!cc->addToSystem()) {
      logError("dynoContactor::makeContact");
      logPrintf("  constraint::addToSystem() failed for constraint %p\n",
		cc);
      return 0;
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::breakContact(dynoContact *c)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::breakContact(dynoContact *c) {
  // FINISH
  contactConstraint *cc = (contactConstraint *)(c->otherData);
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynoContactor::breakContact: removing constraint %p\n", cc);
  }
  if (cc) {
    if (!cc->removeFromSystem()) {
      logError("dynoContactor::breakContact");
      logPrintf("%s %p->removeFromSystem() failed\n", cc, cc->className());
      return 0;
    }
    delete cc;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoContactor::updateConstraints(void)
//
//////////////////////////////////////////////////////////////////////
int dynoContactor::updateConstraints(void) {
  // FINISH
  for (int i = 0; i < numContacts(); i++) {
    dynoContact *dc = getContact(i);
    contactConstraint *cc = (contactConstraint *)(dc->otherData);
    if (1) {
      // active if below surface
      cc->active = (dc->depth >= -tol);
    } else {
      // for semi-compliant contacts
      // active only if (roughly) as deep or deeper than max depth
      cc->active = 1;
      if (dc->depth < dc->maxDepth - CONSTRAINT_TOL) {
	cc->active = 0;
      } else if (dc->depth > dc->maxDepth + CONSTRAINT_TOL) {
	dc->maxDepth = dc->depth;
      }
      cc->active = (dc->depth >= -tol);
      //cc->maxForce[0] = (dc->depth)*kp;
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("contact %d [%p] = %s\n", i, cc, cc->className());
      logPrintf("  depth = %g\n", dc->depth);
      logPrintf("  active: %d\n", cc->active);
    }
  }

  return 1;
}

void dynoWheelInfo::update(void) {
  // get pose of L using worldToWheel as a temp variable
  l->getOriginPose(worldToWheel);

  wheelToWorld = worldToWheel*wheelCoords;
  wheelToWorld.getInverse(worldToWheel);

  // get z axis into omega
  omega(0) = wheelToWorld.m[2];
  omega(1) = wheelToWorld.m[6];
  omega(2) = wheelToWorld.m[10];

  // project link omega onto axis
  omega *= (l->omega*omega);
  
  // get center
  center(0) = wheelToWorld.m[3];
  center(1) = wheelToWorld.m[7];
  center(2) = wheelToWorld.m[11];
}
