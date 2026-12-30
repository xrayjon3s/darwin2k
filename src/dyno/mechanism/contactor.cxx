#include <dynoLocal.h>
#pragma hdrstop
#include <dynoCollision.h>
#include <dynoInfluence.h>
#include <dynoConstraint.h>

DEFINE_CLASS_ID(dynoContactor);

dynoContact::~dynoContact(void) {
  if (patch) delete patch;
}

//######################################################################
//
// dynoContactor::dynoContactor(void)
//
//######################################################################
dynoContactor::dynoContactor(void) {
  cd = new dynoCollisionDetector;
  cd->verboseLevel = collisionVerboseLevel;
  checkViolations = 0;
  tol = 5e-3;
}

//######################################################################
//
// dynoContactor::~dynoContactor(void)
//
//######################################################################
dynoContactor::~dynoContactor(void) {
  int i;

  for (i = 0; i < isize(contacts); i++) {
    dynoContact *dc = getContact(i);
    if (!breakContact(dc, 1)) {
      logError("dynoContactor::~dynoContactor");
      logPrintf("  breakContact failed for contact %d\n", i);
    }
  }

  for (i = isize(recs) - 1; i >= 0; i--) {
    cdRecord *rec = recs[i];
    if (rec->l) {
      if (rec->l->cdb) {
        cd->removeObject(rec->l->cdb);
        delete rec->l->cdb;
        rec->l->cdb = NULL;
      }
    } else if (rec->o) {
      cd->removeObject(rec->o);
      delete rec->o;
    }
    removeAt(recs, i);
    delete rec;
  }

  delete cd;
  cd = NULL;
}

int dynoContactor::reset(void) {
  int i, retval = 1;
  dynoContact *dc;

  for (i = 0; i < isize(contacts); i++) {
    dc = getContact(i);
    dc->active = 0;

    if (dc->objectCB) {
      if (!(*dc->objectCB)(dc->objectCBdata, dc, DEACTIVATE)) {
        logError("dynoContactor::updateContacts");
        logPrintf("  failed to deactivate contact object\n");
        retval = 0;
      }
    }

    if (dc->contactObj) {
      dc->contactObj->active = 0;
    }
  }

  return retval;
}

//######################################################################
//
// int dynoContactor::update(int &violated)
//
//######################################################################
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

  val = updateContacts();
  if (!val) {
    logError("dynoContactor::update");
    logPrintf("  updateConstraints failed\n");
    return 0;
  }
  if (val == -1 && checkViolations) {
    violated = -1;
    if (shortCircuit) return 1;
  }

  return retval;
}

//######################################################################
//
// int dynoContactor::addLink(link *l, contactType type, double muS,
//                            double muD, userContactCB *cb = NULL,
//                            void *userData = NULL)
//
//######################################################################
cdRecord *dynoContactor::addLink(link *l, contactType type, double muS,
                                 double muD, int flags,
                                 std::vector<part *> *whichParts,
                                 userContactCB *cb, void *userData) {
  if ((type & CYLINDER) || (type & SPHERE)) {
    logError("dynoContactor::addLink");
    logPrintf("  use addRollingLink for CYLINDER and SPHERE contacts.\n");
    return 0;
  }

  cdRecord *rec = new cdRecord(l, type, muS, muD, cb, userData);
  recs.push_back(rec);

  if (!cd->addLinkModel(l, flags, whichParts, rec)) {
    logError("dynoContactor::addLink");
    logPrintf("  dynoCollisionDetector::addLinkModel failed\n");
    removeValue(recs, rec);
    delete rec;
    return NULL;
  }
  // cd->createLinkObstaclePairs();

  return rec;
}

cdRecord *dynoContactor::addRollingLink(link *l, contactType type, double muS,
                                        double muD, dynoWheelInfo *winfo,
                                        int flags,
                                        std::vector<part *> *whichParts) {
  if (!(type & CYLINDER) && !(type & SPHERE)) {
    logError("dynoContactor::addRollingLink");
    logPrintf("  use addLink for non-CYLINDER/SPHERE contacts\n");
    return 0;
  }

  cdRecord *rec = new cdRecord(l, type, muS, muD, NULL, winfo);
  recs.push_back(rec);

  if (!cd->addLinkModel(l, flags, whichParts, rec)) {
    logError("dynoContactor::addLink");
    logPrintf("  dynoCollisionDetector::addLinkModel failed\n");
    removeValue(recs, rec);
    delete rec;
    return NULL;
  }
  // cd->createLinkObstaclePairs();

  return rec;
}

//######################################################################
//
// int dynoContactor::addMechanism(mechanism *m, contactType type,
//                                 double muS, double muD,
//                                 userContactCB *cb = NULL,
//                                 void *userData = NULL)
//
//######################################################################
int dynoContactor::addMechanism(mechanism *m, contactType type, double muS,
                                double muD, int flags, userContactCB *cb,
                                void *userData) {
  int i;

  for (i = 0; i < m->numLinks(); i++) {
    if (!addLink(m->getLink(i), type, muS, muD, flags, NULL, cb, userData)) {
      logError("dynoContactor::addMechanism");
      logPrintf("  addLink failed for link %d\n", i);
      return 0;
    }
  }
  return 1;
}

//######################################################################
//
// int dynoContactor::addFixedObject(mpoly *p, double muS, double muD)
//
//######################################################################
cdRecord *dynoContactor::addFixedObject(std::unique_ptr<mpoly> p, double muS,
                                        double muD) {
  cdPolyhedronObstacle *o = new cdPolyhedronObstacle;
  o->setObstacle(std::move(p), 1);
  cd->addObstacle(o);

  cdRecord *rec = new cdRecord(o, muS, muD);
  o->userData = rec;
  recs.push_back(rec);
  // cd->createLinkObstaclePairs();

  return rec;
}

//######################################################################
//
// int dynoContactor::removeLink(link *l)
//
//######################################################################
int dynoContactor::removeLink(link *l) {
  int i;

  for (i = 0; i < isize(recs); i++) {
    cdRecord *rec = recs[i];
    if (rec->l == l) {
      if (!l->cdb) {
        logError("dynoContactor::removeLink");
        logPrintf("  link %p (%d) does not have a cdBody\n", l, l->idx);
        return 0;
      }

      // Release the link's contacts now.  Their constraints get deleted
      // along with the link's mechanism, which would leave the contacts
      // with dangling pointers.
      for (int j = isize(contacts) - 1; j >= 0; j--) {
        dynoContact *dc = getContact(j);
        if (dc->l != l && dc->l2 != l) continue;
        if (!breakContact(dc)) {
          logError("dynoContactor::removeLink");
          logPrintf("  breakContact failed for contact %d\n", j);
        }
        removeAt(contacts, j);
        delete dc;
      }

      cd->removeObject(l->cdb);
      removeAt(recs, i);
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

//######################################################################
//
// int dynoContactor::removeObject(mpoly *p)
//
//######################################################################
int dynoContactor::removeObject(mpoly *p) {
  int i;

  for (i = 0; i < isize(recs); i++) {
    cdRecord *rec = recs[i];
    if (rec->o && rec->o->p.get() == p) {
      cd->removeObject(rec->o);
      delete rec->o;
      removeAt(recs, i);
      delete rec;
      return 1;
    }
  }

  logWarning("dynoContactor::removeObject");
  logPrintf("  object was not found in list of objects\n");
  return 1;
}

//######################################################################
//
// int dynoContactor::removeObject(cdRecord *rec)
//
//######################################################################
int dynoContactor::removeObject(cdRecord *rec) {
  if (removeValue(recs, rec) < 0) {
    logError("dynoContactor::removeObject");
    logPrintf("  cdRecord %p was not found in list of cdRecords.\n", rec);
    return 0;
  }
  if (rec->o) {
    if (!cd->removeObject(rec->o)) {
      logError("dynoContactor::removeObject");
      logPrintf("  collisionDetector::removeObject() failed\n");
      delete rec->o;
      return 0;
    }
    delete rec->o;
  } else {
    logError("dynoContactor::removeObject");
    logPrintf("  rec->o is NULL.  rec->l = %p\n", rec->l);
    if (rec->l) {
      logPrintf("This function should only be used for objects, not links.\n");
      return 0;
    }
  }
  delete rec;
  return 1;
}

int dynoContactor::checkCollisions(int onlyFirst) {
  return cd->checkCollisions(onlyFirst);
}

//######################################################################
//
// int dynoContactor::computeContacts(void)
//
//######################################################################

int dynoContactor::computeContacts(int shortCircuit) {
  int i, j, k;
  int retval = 1;
  std::vector<contactPatch *> *patches = NULL;

  if (isize(newContacts) > 0) {
    logError("dynoContactor::computeContacts");
    logPrintf("  %d leftover contact(s) in newContacts!\n", isize(newContacts));
    logPrintf("  (internal error)\n");
    newContacts.clear();
    return 0;
  }

  // compute intersections btw objects
  std::vector<cdObjectIntersection *> *oiList = cd->computeIntersections();
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynoContactor::computeContacts\n");
    logPrintf("  oiList: %p  # cdois: %d\n", oiList,
              oiList ? isize(*oiList) : 0);
  }
  if (oiList) {
    // loop over all pairs of intersecting objects
    for (i = 0; i < isize(*oiList); i++) {
      cdObjectIntersection *cdoi = (*oiList)[i];

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("cdoi %d: %p   %d triIntersections\n", i, cdoi,
                  isize(cdoi->triIntersections));
      }

      cdRecord *cdr = (cdRecord *)(cdoi->o1->userData);
      cdRecord *cdr2 = (cdRecord *)(cdoi->o2->userData);
      if (!cdr->l ||
          (cdr2->l && ((cdr2->type & SPHERE) || (cdr2->type & CYLINDER)))) {
        cdr2 = cdr;
        cdr = (cdRecord *)(cdoi->o2->userData);
        if (!cdr->l) {
          logError("dynoContactor::computeContacts");
          logPrintf("  neither cdObject's cdRecord has a link.\n");
          retval = 0;
          continue;
        }
      }

      if (cdr->type == OBSTACLE) {
        logError("dynoContactor::computeContacts");
        logPrintf("  invalid type OBSTACLE for link!\n");
        retval = 0;
        break;
      } else if (cdr->type == DETECT_ONLY || cdr2->type == DETECT_ONLY) {
        if (verboseLevel >= SO_INFO) {
          logPrintf("detected collision\n");
          fflush(logFP);
        }
        if (cdr->contactCB) {
          retval &= (*cdr->contactCB)(cdr->contactCBdata, cdoi);
        }
        if (cdr2->contactCB) {
          retval &= (*cdr2->contactCB)(cdr2->contactCBdata, cdoi);
        }
        continue;
      } else if (cdr->type == USER || cdr2->type == USER) {
        if (cdr->contactCB) {
          retval &= (*cdr->contactCB)(cdr->contactCBdata, cdoi);
        }
        if (cdr2->contactCB) {
          retval &= (*cdr2->contactCB)(cdr2->contactCBdata, cdoi);
        }
        if (!cdr->contactCB && !cdr2->contactCB) {
          logError("dynoContactor::computeContacts");
          logPrintf("  no callback function specified for USER contact\n");
          retval = 0;
        }
        continue;
      } else {
        if (cdr->type & CYLINDER) {
          dynoWheelInfo *winfo = (dynoWheelInfo *)(cdr->contactCBdata);
          winfo->update();
          patches = computeWheelContacts(winfo, cdoi);
        } else if (cdr2->l && (cdr2->type & CYLINDER)) {
          dynoWheelInfo *winfo = (dynoWheelInfo *)(cdr2->contactCBdata);
          winfo->update();
          patches = computeWheelContacts(winfo, cdoi);
        } else {
          patches = computeContactPatches(cdoi);
        }

        for (j = 0; j < isize(*patches); j++) {
          contactPatch *patch = (*patches)[j];
          if (shortCircuit && !(cdr->type & COMPLIANT) &&
              !(cdr2->type & COMPLIANT) && patch->depth > tol) {
            if (verboseLevel >= SO_DEBUG) {
              logPrintf("dynoContactor: depth > tol; returning early\n");
            }
            for (k = 0; k < isize(*patches); k++) {
              contactPatch *patch = (*patches)[k];
              delete patch;
            }
            delete patches;
            for (k = 0; k < isize(newContacts); k++) {
              delete newContacts[k];
            }
            newContacts.clear();
            cd->freeIntersectionList(oiList);
            return -1;
          }
        }

        for (j = 0; j < isize(*patches); j++) {
          contactPatch *patch = (*patches)[j];
          dynoContact *dc = newContact(cdr, cdr2, patch);

          if (dc) newContacts.push_back(dc);
        }
        delete patches;
      }
    }

    if (verboseLevel >= SO_INFO) {
      logPrintf("pcnt: %d #contacts: %d\n", patchDebugCount, isize(contacts));
    }
    cd->freeIntersectionList(oiList);
  }

  return retval;
}

//######################################################################
//
// int dynoContact::newContact
//
//######################################################################

dynoContact *dynoContactor::newContact(cdRecord *cdrLink, cdRecord *cdrOther,
                                       contactPatch *patch) {
  dynoContact *dc = new dynoContact;

  dc->l = cdrLink->l;
  dc->l2 = NULL;

  if (cdrOther->l) {
    dc->l2 = cdrOther->l;
  }

  if (dc->l2) {
    dc->xcontact = dc->l2->Tinv(patch->pt + patch->depth * patch->n);
  } else {
    dc->xcontact = patch->pt + patch->depth * patch->n;
  }
  dc->xlink = cdrLink->l->Tinv(patch->pt);
  dc->xworld = patch->pt;
  dc->xdisp = dc->xcontact - dc->xworld;
  dc->n = patch->n;
  dc->sliding = -1;  // check
  dc->contactObj = NULL;
  dc->depth = dc->maxDepth = patch->depth;
  dc->patch = patch;
  dc->cdr1 = cdrLink;
  dc->cdr2 = cdrOther;
  if (cdrLink->objectCB) {
    dc->objectCB = cdrLink->objectCB;
    dc->objectCBdata = cdrLink->objectCBdata;
  } else if (cdrOther->l && cdrOther->objectCB) {
    dc->objectCB = cdrOther->objectCB;
    dc->objectCBdata = cdrOther->objectCBdata;
  }

  return dc;
}

//######################################################################
//
// int dynoContactor::makeContact(dynoContact *dc)
//
//######################################################################

int dynoContactor::makeContact(dynoContact *dc) {
  int val = 0;
  std::unique_ptr<constraint> cc;

  dc->active = 1;
  dc->lastTimeActive = ds->currentTime();

  if (dc->objectCB) {
    val = (*dc->objectCB)(dc->objectCBdata, dc, CREATE);
    if (!val) {
      logError("dynoContactor::makeContact");
      logPrintf("  user callback failed\n");
      return 0;
    }
  } else if (dc->cdr1->type & COMPLIANT) {
    //###########################
    // compliant contact
    //###########################
    auto inf = std::make_unique<compliantContactForce>(
        dc->l, dc->l2, dc->xlink, dc->xcontact, dc->n, dc->cdr1->kp,
        dc->cdr1->kv);
    inf->muS = dc->cdr1->muS * dc->cdr2->muS;
    inf->muD = dc->cdr1->muD * dc->cdr2->muD;
    inf->verboseLevel = verboseLevel;
    dc->contactObj = ds->addObject(std::move(inf));

  } else if (dc->cdr1->type & FRICTIONLESS) {
    //###########################
    // frictionless contact
    //###########################
    if (dc->l2) {
      cc = std::make_unique<contactConstraint>(dc->l, dc->l2, dc->xlink,
                                               dc->xcontact, dc->n, tol);
    } else {
      cc = std::make_unique<contactConstraint>(dc->l, dc->xlink, dc->xcontact,
                                               dc->n, tol);
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding contactConstraint %p\n",
                cc.get());
    }

  } else if (dc->cdr1->type & (SPHERE | CYLINDER)) {
    //###########################
    // rolling contact
    //###########################
    dynoWheelInfo *winfo = (dynoWheelInfo *)(dc->cdr1->contactCBdata);
    auto wc =
        std::make_unique<rollingContact>(dc->l, dc->xlink, dc->xcontact, dc->n,
                                         winfo->center, winfo->omega, tol);
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding rollingContact %p\n",
                wc.get());
    }
    wc->muS = dc->cdr1->muS * dc->cdr2->muS;
    wc->muD = dc->cdr1->muD * dc->cdr2->muD;
    cc = std::move(wc);
  } else {
    //###########################
    // frictional contact
    //###########################
    std::unique_ptr<frictionContact> fc;
    if (dc->l2) {
      fc = std::make_unique<frictionContact>(dc->l, dc->l2, dc->xlink,
                                             dc->xcontact, dc->n, tol);
    } else {
      fc = std::make_unique<frictionContact>(dc->l, dc->xlink, dc->xcontact,
                                             dc->n, tol);
    }
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dynoContactor::makeContact: adding frictionContact %p\n",
                fc.get());
    }
    fc->muS = dc->cdr1->muS * dc->cdr2->muS;
    fc->muD = dc->cdr1->muD * dc->cdr2->muD;
    cc = std::move(fc);
  }

  if (cc) {
    cc->verboseLevel = constraintVerboseLevel;
    cc->active = 1;
    constraint *added = ds->addObject(std::move(cc));
    dc->contactObj = added;

    if (!added) {
      logError("dynoContactor::makeContact");
      logPrintf("  addObject() failed for a constraint\n");
      return 0;
    } else if (verboseLevel >= SO_DEBUG) {
      logPrintf("---added constraint %p (%s)---\n", added, added->className());
    }
  }

  contacts.push_back(dc);

  // add this contact to the hash
  const auto inserted = linkToContact.emplace(dc->l, dc);
  if (!inserted.second) {
    // already other contacts for this link; add it to the linked list
    dc->next = inserted.first->second;
    inserted.first->second = dc;
  }

  return 1;
}

//######################################################################
//
// int dynoContactor::breakContact(dynoContact *c)
//
//######################################################################
int dynoContactor::breakContact(dynoContact *c, int deleteContact) {
  int retval = 1;

  if (c->objectCB) {
    if (!(*c->objectCB)(c->objectCBdata, c, DELETE)) {
      logError("dynoContactor::makeContact");
      logPrintf("  user callback failed\n");
      return 0;
    }
  } else if (ds && c->contactObj && IS_OF_TYPE(c->contactObj, dynoObject, 1)) {
    // Without ds, this is being called from the destructor, and ds deletes
    // contactObj, or has done so already.
    ds->deleteObject((dynoObject *)(c->contactObj));
  }

  if (deleteContact) {
    delete c;
    return 1;
  }

  // need to remove this contact from the hash
  const auto first = linkToContact.find(c->l);

  if (first != linkToContact.end()) {
    // there may be other contacts for this link
    dynoContact *elem = first->second;
    dynoContact **elemPtr = &first->second;

    if (elem->next) {
      // need to look through the list to find the right one
      while (elem && elem != c) {
        elemPtr = &(elem->next);
        elem = elem->next;
      }
      if (elem) {
        *elemPtr = elem->next;
      } else {
        logError("dynoContactor::breakContact");
        logPrintf("  [1] couldn't find dynoContact %p in linkToContact!\n", c);
        retval = 0;
      }
    } else {
      // elem should be c, and we have to delete the object
      if (elem == c) {
        linkToContact.erase(first);
      } else {
        logError("dynoContactor::breakContact");
        logPrintf("  [2] couldn't find dynoContact %p in linkToContact!\n", c);
        retval = 0;
      }
    }
  } else {
    logError("dynoContactor::breakContact");
    logPrintf("  [3] couldn't find dynoContact %p in linkToContact!\n", c);
    retval = 0;
  }

  return retval;
}

//######################################################################
//
// int dynoContactor::findExistingContact(dynoContact *dc)
//  returns: 0 if error
//           1 if no matching contact was found
//           2 if a matching contact was found & reused
//
//######################################################################

int dynoContactor::findExistingContact(dynoContact *dc) {
  static std::vector<dynoContact *> matches;
  dynoContact *oldc;
  int i;

  matches.clear();

  const auto first = linkToContact.find(dc->l);
  if (first == linkToContact.end()) return 2;
  for (oldc = first->second; oldc; oldc = oldc->next) {
    if (oldc->active == 0 && oldc->cdr1 == dc->cdr1 && oldc->cdr2 == dc->cdr2) {
      matches.push_back(oldc);
    }
  }

  if (isize(matches) <= 0) {
    // didn't find any matches; return 1 indicating that there were
    // no matches found, but no errors occurred either.
    return 2;
  }

  if (isize(matches) == 1) {
    // only one contact; we know which one to use
    oldc = matches[0];

  } else {
    // look through all matches for closest one

    int closestIdx = 0;
    double closestDist = 1e12;

    for (i = 0; i < isize(matches); i++) {
      oldc = matches[i];
      double dist = sqr(oldc->xlink - dc->xlink);
      if (dist < closestDist) {
        closestDist = dist;
        closestIdx = i;
      }
    }
    oldc = matches[closestIdx];
  }

  //##############################
  // oldc is now the contact
  // we're going to use
  //##############################

  // copy some data from oldc to dc to save it
  dc->next = oldc->next;
  dc->contactObj = oldc->contactObj;

  // delete the old patch
  if (oldc->patch) delete oldc->patch;

  // copy new info to oldc
  *oldc = *dc;

  // ~dynoContact will delete the patch if there is one, so
  // we'd better set it to NULL here
  dc->patch = NULL;

  // update stuff
  oldc->active = 1;
  oldc->lastTimeActive = ds->currentTime();

  // activate the influence or constraint
  if (oldc->objectCB) {
    if (!(*oldc->objectCB)(oldc->objectCBdata, oldc, UPDATE)) {
      logError("dynoContactor::findExistingContact");
      logPrintf("  user callback failed\n");
      return 0;
    }
  } else if (!oldc->contactObj) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  --no influence or constraint for old contact\n");
    }
  } else if (IS_OF_TYPE(oldc->contactObj, compliantContactForce, 1)) {
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  set influence->active to 1.\n");
    }

    compliantContactForce *f = ((compliantContactForce *)(oldc->contactObj));
    f->active = 1;
    f->updateContact(dc->l, dc->l2, dc->xlink, dc->xcontact, dc->n,
                     dc->cdr1->kp, dc->cdr1->kv);
  } else if (IS_OF_TYPE(oldc->contactObj, constraint, 1)) {
    ((constraint *)(oldc->contactObj))->active = 1;
    if (verboseLevel >= SO_DEBUG) {
      logPrintf("  set constraint %p->active to 1.\n", oldc->contactObj);
      logPrintf("  findex = %d\n", ((constraint *)(oldc->contactObj))->index());
    }

    if (IS_OF_TYPE(oldc->contactObj, rollingContact, 1)) {
      // need to call rollingContact::updateConstants
      dynoWheelInfo *winfo = (dynoWheelInfo *)(dc->cdr1->contactCBdata);
      ((rollingContact *)(oldc->contactObj))
          ->updateConstants(dc->xlink, dc->xcontact, dc->n, winfo->center,
                            winfo->omega, tol);

    } else if (IS_OF_TYPE(oldc->contactObj, contactConstraint, 1)) {
      // need to call contactConstraint::updateConstants
      ((contactConstraint *)(oldc->contactObj))
          ->updateConstants(dc->xlink, dc->xcontact, dc->n, tol);
    }
  } else {
    logError("oldc->contactObj was not an influence or constraint!\n");
    return 0;
  }

  return 1;
}

//######################################################################
//
// int dynoContactor::updateContacts(void)
//
//######################################################################

int dynoContactor::updateContacts(void) {
  int retval = 1;
  dynoContact *dc;
  int i, flag;

  //########################################
  // go through existing contacts and
  // set active to 0
  //########################################

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("dynoContactor::updateContacts:  currentTime = %f",
              ds->currentTime());
    logPrintf(" %d old contacts, %d new contacts\n", isize(contacts),
              isize(newContacts));
  }

  for (i = 0; i < isize(contacts); i++) {
    dc = getContact(i);
    dc->active = 0;

    if (dc->objectCB) {
      if (!(*dc->objectCB)(dc->objectCBdata, dc, DEACTIVATE)) {
        logError("dynoContactor::updateContacts");
        logPrintf("  failed to deactivate contact object\n");
        retval = 0;
      }
    }

    if (dc->contactObj) {
      dc->contactObj->active = 0;
    }
  }

  //########################################
  // go through new contacts
  // and match them up with existing contacts.
  // if no match is found, create a new
  // contact.
  //########################################

  for (i = isize(newContacts) - 1; i >= 0; i--) {
    dc = newContacts[i];

    flag = findExistingContact(dc);

    if (flag == 0) {
      // findExistingContact() failed

      logError("dynoContactor::updateContacts");
      logPrintf("  findExistingContact() failed.\n");
      retval = 0;

      delete dc;

    } else if (flag == 1) {
      // found existing contact; don't need to do anything

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("updateContacts: found existing contact\n");
      }
      delete dc;

    } else if (flag == 2) {
      // no existing contact

      if (verboseLevel >= SO_DEBUG) {
        logPrintf("updateContacts: making new contact\n");
      }

      int val = makeContact(dc);

      if (!val) {
        logError("dynoContactor::computeContacts");
        logPrintf("  makeContact failed\n");
        return 0;
      }
      if (val == -1) retval = -1;
    }
    removeAt(newContacts, i);
  }

  //########################################
  // go through existing contacts and
  // remove any that haven't been active
  // in a while
  //########################################

  for (i = 0; i < numContacts(); i++) {
    dc = getContact(i);
    if (!dc->active) {
      if (dc->lastTimeActive < ds->currentTime() - 0.1) {
        // this contact hasn't been active in the last 0.1 seconds, so
        // get rid of it.

        if (verboseLevel >= SO_DEBUG) {
          logPrintf("  -->removing inactive contact %p (%s, %d), last = %f\n",
                    dc, dc->contactObj ? dc->contactObj->className() : "nil", i,
                    dc->lastTimeActive);
        }

        if (!breakContact(dc)) {
          logError("dynoContactor::computeContacts");
          logPrintf("  breakContact failed\n");
          retval = 0;
        }
        delete dc;
        removeAt(contacts, i);

        // visit this one again
        i--;
      }
    }
  }

  return retval;
}

//######################################################################
//
// void dynoWheelInfo::update(void)
//
//######################################################################
void dynoWheelInfo::update(void) {
  // get pose of L using worldToWheel as a temp variable
  l->getOriginPose(worldToWheel);

  wheelToWorld = worldToWheel * wheelCoords;
  wheelToWorld.getInverse(worldToWheel);

  // get z axis into omega
  omega(0) = wheelToWorld.data()[2];
  omega(1) = wheelToWorld.data()[6];
  omega(2) = wheelToWorld.data()[10];

  // project link omega onto axis
  omega *= (l->omega * omega);

  // get center
  center(0) = wheelToWorld.data()[3];
  center(1) = wheelToWorld.data()[7];
  center(2) = wheelToWorld.data()[11];
}
