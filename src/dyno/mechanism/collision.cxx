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
//   $Id: collision.cxx,v 1.25 2003/02/12 21:17:11 xrayjones Exp $
//
// Change history:
//   $Log: collision.cxx,v $
//   Revision 1.25  2003/02/12 21:17:11  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.24  2003/02/12 01:04:40  xrayjones
//   Added dependent include files
//
//   Revision 1.23  2003/01/08 23:49:24  xrayjones
//   fixed uninitialized value
//
//   Revision 1.22  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

#include <RAPID.h>
#include <dynoCollision.h>

#include <algorithm>

DEFINE_CLASS_ID(cdObject);
DEFINE_CLASS_ID(cdPolyhedronObstacle);
DEFINE_CLASS_ID(cdBody);
DEFINE_CLASS_ID(dynoCollisionDetector);

static thread_local int currentTriId = 0;

//////////////////////////////////////////////////////////////////////
//
// cdObject::cdObject(void);
//
//////////////////////////////////////////////////////////////////////
cdObject::cdObject(const std::string &Name) {
  fixed = 1;
  active = 1;
  index = -1;
  processed = 0;
  m = std::make_unique<RAPID_model>();
  name = Name;
  userData = NULL;
}

//////////////////////////////////////////////////////////////////////
//
// cdObject::~cdObject(void);
//
//////////////////////////////////////////////////////////////////////
cdObject::~cdObject(void) { cleanup(); }

void cdObject::cleanup(void) {
  m.reset();
  if (ignoreList) {
    ignoreList.reset();
  }
  deleteITris();
}

void cdObject::deleteITris(void) {
  iTris.reset();
  boundsRadius = -1;
}

//////////////////////////////////////////////////////////////////////
//
// void cdObject::growRapidModelFromPoly(RAPID_model *m, Poly3d *poly)
//
//   makes triangles from poly and adds them to m.  called
//   by cdObject::processMpolyGeometry
//
//////////////////////////////////////////////////////////////////////
void growRapidModelFromPoly(RAPID_model *m, polyhedronFace *poly,
                            std::vector<std::unique_ptr<iTri>> *iTris,
                            cdObject *o) {
  int i1, i2, i3;

  if (isize(poly->indices) < 3) return;

  i1 = 0;
  i2 = 1;
  i3 = isize(poly->indices) - 1;

  triple *t1 = &(poly->mp->pts[poly->indices[i1]]);
  triple *t2 = &(poly->mp->pts[poly->indices[i2]]);
  triple *t3 = &(poly->mp->pts[poly->indices[i3]]);

  while (i3 > i2) {
#if 0	
    logPrintf("  triangle %d: verts %d %d %d\n", currentTriId, i1, i2, i3);
    logPrintf("       (%g %g %g)\n", (*t1)(0), (*t1)(1), (*t1)(2));
    logPrintf("       (%g %g %g)\n", (*t2)(0), (*t2)(1), (*t2)(2));
    logPrintf("       (%g %g %g)\n", (*t3)(0), (*t3)(1), (*t3)(2));
#endif

    if (iTris) {
      m->AddTri(t1->data(), t2->data(), t3->data(), isize(*iTris));
      iTri *it = new iTri(*t1, *t2, *t3);
      it->id = isize(*iTris);
      it->cdo = o;
      iTris->emplace_back(it);
    } else {
      m->AddTri(t1->data(), t2->data(), t3->data(), currentTriId++);
    }

    i1 = i2;
    t1 = t2;
    i2++;
    t2 = &(poly->mp->pts[poly->indices[i2]]);

    if (i3 <= i2) break;

#if 0    
    logPrintf("  triangle %d: verts %d %d %d\n", currentTriId, i1, i2, i3);
    logPrintf("       (%g %g %g)\n", (*t1)(0), (*t1)(1), (*t1)(2));
    logPrintf("       (%g %g %g)\n", (*t2)(0), (*t2)(1), (*t2)(2));
    logPrintf("       (%g %g %g)\n", (*t3)(0), (*t3)(1), (*t3)(2));
#endif

    if (iTris) {
      m->AddTri(t1->data(), t2->data(), t3->data(), isize(*iTris));
      iTri *it = new iTri(*t1, *t2, *t3);
      it->id = isize(*iTris);
      it->cdo = o;
      iTris->emplace_back(it);
    } else {
      m->AddTri(t1->data(), t2->data(), t3->data(), currentTriId++);
    }

    i1 = i3;
    t1 = t3;
    i3--;
    t3 = &(poly->mp->pts[poly->indices[i3]]);
  }
}

//////////////////////////////////////////////////////////////////////
//
//  processMPolyGeometry()
//
//////////////////////////////////////////////////////////////////////
void processMPolyGeometry(RAPID_model *m, mpoly *mp,
                          std::vector<std::unique_ptr<iTri>> *iTris,
                          cdObject *o) {
  if (!mp->processed) mp->process();
  for (int j = 0; j < isize(mp->faces); j++) {
    growRapidModelFromPoly(m, &mp->faces[j], iTris, o);
  }
}

//////////////////////////////////////////////////////////////////////
//
// cdObject::getPose - copies identity matrix to r and t
//
//////////////////////////////////////////////////////////////////////

void cdObject::getPose(double r[3][3], double t[3]) {
  bzero(r, 9 * sizeof(double));
  bzero(t, 3 * sizeof(double));
  r[0][0] = r[1][1] = r[2][2] = 1.0;
}

void cdObject::getPose(matrix3 &r, triple &t) {
  t = 0;
  r.makeIdentity();
}

//////////////////////////////////////////////////////////////////////
//
//  cdObject::processLinkGeometry(link *l)
//
//////////////////////////////////////////////////////////////////////
void cdObject::processLinkGeometry(link *l, std::vector<part *> *whichParts,
                                   int createITris) {
  std::vector<mpoly *> *p;
  int i;
  int useLowDetail;

  if (l->bpolyList) {
    // link has low-detail polys
    p = l->bpolyList.get();
    useLowDetail = 1;
  } else {
    p = &l->mpolyList;
    useLowDetail = 0;
  }

  if (iTris) deleteITris();
  if (createITris) {
    if (!iTris) iTris = std::make_unique<std::vector<std::unique_ptr<iTri>>>();
  }

  if (whichParts) {
    // only add mpolys for the parts in whichParts
    for (i = 0; i < isize(*whichParts); i++) {
      part *pt = (*whichParts)[i];
      if (pt->l != l) continue;  // ignore parts from other links

      const auto &polys = useLowDetail ? pt->bpolyList : pt->mpolyList;
      if (!polys) continue;

      for (const auto &mp : *polys) {
        processMPolyGeometry(m.get(), mp.get(), iTris.get(), this);
      }
    }
  } else {
    for (i = 0; i < isize(*p); i++) {
      mpoly *mp = (*p)[i];
      processMPolyGeometry(m.get(), mp, iTris.get(), this);
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
//  cdPolyhedronObstacle::cdPolyhedronObstacle(polyhedronObstacle *o)
//
//////////////////////////////////////////////////////////////////////
cdPolyhedronObstacle::cdPolyhedronObstacle(const std::string &Name)
    : cdObject(Name) {}

//////////////////////////////////////////////////////////////////////
//
//  cdPolyhedronObstacle::cdPolyhedronObstacle(polyhedronObstacle *o)
//
//////////////////////////////////////////////////////////////////////
void cdPolyhedronObstacle::setObstacle(std::unique_ptr<mpoly> mp,
                                       int createITris) {
  p = std::move(mp);
  if (iTris) deleteITris();
  if (createITris) {
    if (!iTris) iTris = std::make_unique<std::vector<std::unique_ptr<iTri>>>();
  }

  m->BeginModel();
  processMPolyGeometry(m.get(), p.get(), iTris.get(), this);
  m->EndModel();
}

//////////////////////////////////////////////////////////////////////
//
// cdBody::cdBody - creates a new cdBody for an existing link and
//   generates RAPID_model object from the link's geometry
//
//////////////////////////////////////////////////////////////////////

cdBody::cdBody(const std::string &Name) : cdObject(Name) {
  l = NULL;
  flags = 0;
}

cdBody::~cdBody(void) {
  if (l && l->cdb == this) l->cdb = NULL;
}

void cdBody::setLink(link *L, std::vector<part *> *whichParts,
                     int createITris) {
  l = L;
  l->cdb = this;
  fixed = 0;

  m->BeginModel();
  processLinkGeometry(l, whichParts, createITris);
  m->EndModel();
}

void cdObject::updatePose(void) {
  matrix3 r;
  triple t;
  getPose(r, t);
  if (poseCount && r == poseR && t == poseT) return;
  poseR = r;
  poseT = t;
  poseCount++;
}

//////////////////////////////////////////////////////////////////////
//
// int cdObject::contains(const triple &p)
//
//////////////////////////////////////////////////////////////////////
int cdObject::contains(const triple &p) {
  if (!iTris || iTris->empty()) return 0;

  if (boundsRadius < 0) {
    triple low = (*iTris)[0]->bpt[0], high = low;
    for (const auto &tri : *iTris) {
      for (const triple &corner : tri->bpt) {
        for (int i = 0; i < 3; i++) {
          low(i) = std::min(low(i), corner(i));
          high(i) = std::max(high(i), corner(i));
        }
      }
    }
    boundsCenter = (low + high) / 2;
    boundsRadius = abs(high - low) / 2;
  }

  matrix3 r;
  triple t;
  getPose(r, t);
  const triple local = matrix3(r.transpose()) * (p - t);
  if (abs(local - boundsCenter) > boundsRadius) return 0;

  // Add up the solid angles of the triangles as seen from the point: they are
  // 4 pi for each polyhedron around the point, and 0 for all others.
  double angle = 0;
  for (const auto &tri : *iTris) {
    const triple a = tri->bpt[0] - local;
    const triple b = tri->bpt[1] - local;
    const triple c = tri->bpt[2] - local;
    const double la = abs(a), lb = abs(b), lc = abs(c);
    angle += 2 * atan2(a * (b ^ c), la * lb * lc + (a * b) * lc + (a * c) * lb +
                                        (b * c) * la);
  }
  return fabs(angle) > 2 * M_PI;
}

//////////////////////////////////////////////////////////////////////
//
// cdBody::getPose - copies pose info from link to r and t
//
//////////////////////////////////////////////////////////////////////

void cdBody::getPose(double r[3][3], double t[3]) {
  triple offset = l->x - l->r * l->com;

  bcopy(l->r.elem(), r, 9 * sizeof(double));
  t[0] = offset(0);
  t[1] = offset(1);
  t[2] = offset(2);
}

void cdBody::getPose(matrix3 &m, triple &t) {
  t = l->x - l->r * l->com;
  m = l->r;
}

//////////////////////////////////////////////////////////////////////
//
// dynoCollisionDetector::dynoCollisionDetector
//
//////////////////////////////////////////////////////////////////////

dynoCollisionDetector::dynoCollisionDetector(void) {
  checkSelfCollisions = DYNO_CD_IGNORE_JOINTS;
  createITris = 1;
  checkMultiLink = 0;
  pairsDirty = 0;
  countContactCollisions = 0;

  numCollisions = 0;
}

cdBody *dynoCollisionDetector::addLinkModel(link *l, int flags,
                                            std::vector<part *> *whichParts,
                                            void *userData) {
  cdBody *b;

  if (l->cdb) {
    // already have a cdBody; just set the flags
    l->cdb->flags |= flags;
    b = l->cdb;
    if (!b->userData) b->userData = userData;
  } else {
    links.push_back(std::make_unique<cdBody>());
    b = links.back().get();
    b->flags = flags;
    b->userData = userData;
    b->setLink(l, whichParts, createITris);
    addObject(b);
  }

  return b;
}

cdPolyhedronObstacle *dynoCollisionDetector::addObstacle(
    std::unique_ptr<cdPolyhedronObstacle> o) {
  obstacles.push_back(std::move(o));
  addObject(obstacles.back().get());
  return obstacles.back().get();
}

int dynoCollisionDetector::cleanup(void) {
  clearPairs();
  links.clear();

  // just clear the object list; we've deleted the cdBodies and we still
  // have the list of obstacles for next time.
  objects.clear();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// dynoCollisionDetector::addObject
//
//////////////////////////////////////////////////////////////////////

int dynoCollisionDetector::addObject(cdObject *o) {
  int retval = 1;

  objects.push_back(o);
  o->index = isize(objects) - 1;
  o->processed = 0;
  pairsDirty = 1;

  return retval;
}

static int computePairFlags(cdObject *o1, cdObject *o2) {
  int pairFlags = 0;

  if (IS_OF_TYPE(o1, cdBody, 1)) {
    cdBody *b = (cdBody *)o1;

    if (IS_OF_TYPE(o2, cdBody, 1)) {
      cdBody *b2 = (cdBody *)o2;

      if ((b->flags & DYNO_CHECK_LINK_COLLISIONS) ||
          (b2->flags & DYNO_CHECK_LINK_COLLISIONS)) {
        pairFlags |= (int)DYNO_CHECK_LINK_COLLISIONS;
      }

      if ((b->flags & DYNO_COMPUTE_LINK_CONTACTS) ||
          (b2->flags & DYNO_COMPUTE_LINK_CONTACTS)) {
        pairFlags |= (int)DYNO_COMPUTE_LINK_CONTACTS;
      }

    } else {
      // o2 is an obstacle
      if (b->flags & DYNO_CHECK_OBSTACLE_COLLISIONS) {
        pairFlags |= DYNO_CHECK_OBSTACLE_COLLISIONS;
      }
      if (b->flags & DYNO_COMPUTE_OBSTACLE_CONTACTS) {
        pairFlags |= DYNO_COMPUTE_OBSTACLE_CONTACTS;
      }
    }
  } else {
    // o1 is an obstacle

    if (IS_OF_TYPE(o2, cdBody, 1)) {
      cdBody *b2 = (cdBody *)o2;

      if (b2->flags & DYNO_CHECK_OBSTACLE_COLLISIONS) {
        pairFlags |= DYNO_CHECK_OBSTACLE_COLLISIONS;
      }
      if (b2->flags & DYNO_COMPUTE_OBSTACLE_CONTACTS) {
        pairFlags |= DYNO_COMPUTE_OBSTACLE_CONTACTS;
      }
    }
  }

  return pairFlags;
}

//////////////////////////////////////////////////////////////////////
//
// dynoCollisionDetector::createPairs() - for all pairs of objects, checks
//   to see if collision checking should be performed based on
//   each object's ignoredList and fixed fields.
//
//////////////////////////////////////////////////////////////////////
int dynoCollisionDetector::createPairs(void) {
  int i, j, k;
  cdObject *o1, *o2;
  int pairFlags = 0;

  for (i = 0; i < isize(objects); i++) {
    o1 = getObject(i);

    for (j = i + 1; j < isize(objects); j++) {
      o2 = getObject(j);
      pairFlags = 0;

      if (o2->processed) continue;
      if (o1->fixed && o2->fixed) continue;

      if (o1->ignoreList) {
        for (k = 0; k < isize(*o1->ignoreList); k++) {
          if ((*o1->ignoreList)[k] == o2) {
            pairFlags = 0;
            break;
          }
        }
      }
      pairFlags = computePairFlags(o1, o2);
      if (pairFlags && (!o1->ignoreList || k == isize(*o1->ignoreList))) {
        if ((pairFlags & DYNO_CHECK_OBSTACLE_COLLISIONS) ||
            (pairFlags & DYNO_CHECK_LINK_COLLISIONS)) {
          checkPairs.push_back(std::make_unique<cdPair>(o1, o2, pairFlags));
        }

        if ((pairFlags & DYNO_COMPUTE_OBSTACLE_CONTACTS) ||
            (pairFlags & DYNO_COMPUTE_LINK_CONTACTS)) {
          contactPairs.push_back(std::make_unique<cdPair>(o1, o2, pairFlags));
        }

        if (pairFlags && verboseLevel >= SO_DEBUG) {
          logPrintf("adding pair %s (%p) and %s (%p) (flags = %d)\n",
                    o1->name.c_str(), o1, o2->name.c_str(), o2, pairFlags);
        }
      }
    }
    o1->processed = 1;
  }

  return 1;
}

// in each pair, the first object will be for a link and the second
// for an obstacle
int dynoCollisionDetector::createLinkObstaclePairs(void) {
  for (int i = 0; i < isize(links); i++) {
    cdBody *b = links[i].get();
    for (int j = 0; j < isize(obstacles); j++) {
      cdObject *o = obstacles[j].get();

      if (b->processed && o->processed) continue;

      int k;
      if (!(b->flags & DYNO_CHECK_OBSTACLE_COLLISIONS) &&
          !(b->flags & DYNO_COMPUTE_OBSTACLE_CONTACTS)) {
        continue;
      }
      if (b->ignoreList) {
        for (k = 0; k < isize(*b->ignoreList); k++) {
          if ((*b->ignoreList)[k] == o) break;
        }
      }
      if (!b->ignoreList || k == isize(*b->ignoreList)) {
        if (b->flags & DYNO_CHECK_OBSTACLE_COLLISIONS) {
          checkPairs.push_back(
              std::make_unique<cdPair>(b, o, DYNO_CHECK_OBSTACLE_COLLISIONS));
        }
        if (b->flags & DYNO_COMPUTE_OBSTACLE_CONTACTS) {
          contactPairs.push_back(
              std::make_unique<cdPair>(b, o, DYNO_COMPUTE_OBSTACLE_CONTACTS));
        }
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("adding pair %s (%p) and %s (%p)\n", b->name.c_str(), b,
                    o->name.c_str(), o);
        }
      }
    }
    b->processed = 1;
  }

  for (int j = 0; j < isize(obstacles); j++) {
    cdObject *o = obstacles[j].get();
    o->processed = 1;
  }

  return 1;
}

int dynoCollisionDetector::clearPairs(void) {
  contactPairs.clear();
  checkPairs.clear();

  return 1;
}

int dynoCollisionDetector::checkCollisions(int onlyFirst) {
  int i;
  double r1[3][3], r2[3][3];
  double t1[3], t2[3];

  if (pairsDirty) {
    int retval = 1;
    if (checkMultiLink)
      retval &= createPairs();
    else
      retval &= createLinkObstaclePairs();
    if (!retval) {
      logError("dynoCollisionDetector::checkCollisions");
      logPrintf("  failed to create pairs\n");
      return -1;
    }
    pairsDirty = 0;
  }

  numCollisions = 0;

  for (i = 0; i < isize(checkPairs); i++) {
    cdPair *p = getCheckPair(i);

    if (!p->o1->active || !p->o2->active) continue;

    p->o1->getPose(r1, t1);
    p->o2->getPose(r2, t2);

    RAPID_Collide(r1, t1, p->o1->m.get(), r2, t2, p->o2->m.get(),
                  RAPID_FIRST_CONTACT);
    if (RAPID_num_contacts && verboseLevel >= SO_DEBUG) {
      logPrintf("collision:  %s and %s\n", p->o1->name.c_str(),
                p->o2->name.c_str());
      if (IS_OF_TYPE(p->o1, cdBody, 1)) {
        cdBody *b = (cdBody *)p->o1;
        logPrintf("  link %d\n", b->l->idx);
      }
      if (IS_OF_TYPE(p->o2, cdBody, 1)) {
        cdBody *b = (cdBody *)p->o2;
        logPrintf("  link %d\n", b->l->idx);
      }
    }
    numCollisions += RAPID_num_contacts;
    if (RAPID_num_contacts && onlyFirst) break;
  }

  return numCollisions;
}

//////////////////////////////////////////////////////////////////////
//
// int dynoCollisionDetector::removeObject(cdObject *o)
//   removes o from the list of objects and deletes all cdPairs
//   referencing o.
//   this should be called when removing an object (usually obstacle)
//   from the simulation.
//////////////////////////////////////////////////////////////////////
int dynoCollisionDetector::removeObject(cdObject *o) {
  const int index = indexOf(objects, o);
  if (index < 0) {
    logWarning("dynoCollisionDetector::removeObject");
    logPrintf("  object is not present.\n");
    return 0;
  }

  // first, remove all pairs referencing the object
  for (auto *pairs : {&checkPairs, &contactPairs}) {
    for (int i = isize(*pairs) - 1; i >= 0; i--) {
      const cdPair *p = (*pairs)[i].get();
      if (p->o1 == o || p->o2 == o) removeAt(*pairs, i);
    }
  }

  // next, move the last object in the object list into o's slot
  removeAt(objects, index);
  if (index < isize(objects)) objects[index]->index = index;

  // remove any references to o from the ignoreList of each object
  for (cdObject *oo : objects) {
    if (!oo->ignoreList) continue;
    auto &ignored = *oo->ignoreList;
    ignored.erase(std::remove(ignored.begin(), ignored.end(), o),
                  ignored.end());
  }

  // finally, delete it
  removeValue(obstacles, o);
  removeValue(links, o);
  return 1;
}

//////////////////////////////////////////////////////////////////////
// dynoCollisionDetector::computeIntersections(void)
//   returns the intersections of all pairs of objects that intersect
//////////////////////////////////////////////////////////////////////
std::vector<cdObjectIntersection> dynoCollisionDetector::computeIntersections(
    void) {
  int i;
  double r1[3][3], r2[3][3];
  matrix3 r;
  triple t;
  double t1[3], t2[3];
  std::vector<cdObjectIntersection> allIntersections;

  if (countContactCollisions) numCollisions = 0;

  if (pairsDirty) {
    int retval = 1;
    if (checkMultiLink)
      retval &= createPairs();
    else
      retval &= createLinkObstaclePairs();
    if (!retval) {
      logError("dynoCollisionDetector::checkCollisions");
      logPrintf("  failed to create pairs\n");
      return {};
    }
    pairsDirty = 0;
  }

  for (i = 0; i < isize(contactPairs); i++) {
    cdPair *p = getContactPair(i);

    if (!p->o1->active || !p->o2->active) continue;

    // note: when using pairs created by createLinkObstacle pairs,
    // o1 is the robot's link and o2 is the obstacle object
    p->o1->getPose(r1, t1);
    p->o2->getPose(r2, t2);

    RAPID_Collide(r1, t1, p->o1->m.get(), r2, t2, p->o2->m.get(),
                  RAPID_ALL_CONTACTS);
    if (RAPID_num_contacts) {
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("collision: %s and %s\n", p->o1->name.c_str(),
                  p->o2->name.c_str());
      }

      cdObjectIntersection cdoi(p->o1, p->o2);
      p->o1->updatePose();
      p->o2->updatePose();

      for (int j = 0; j < RAPID_num_contacts; j++) {
        iTri *tri1, *tri2;
        if (!p->o1->iTris) {
          if (verboseLevel >= SO_ERRORS) {
            logError("dynoCollisionDetector::computeIntersections");
            logPrintf(" %s %p (name = %s) has no iTris!\n", p->o1->className(),
                      p->o1, p->o1->name.c_str());
          }
          return {};
        }
        if (!p->o2->iTris) {
          if (verboseLevel >= SO_ERRORS) {
            logError("dynoCollisionDetector::computeIntersections");
            logPrintf(" %s %p (name = %s) has no iTris!\n", p->o2->className(),
                      p->o2, p->o2->name.c_str());
          }
          return {};
        }
        tri1 = (*p->o1->iTris)[RAPID_contact[j].id1].get();
        tri2 = (*p->o2->iTris)[RAPID_contact[j].id2].get();

        // compute world coords for iTris
        tri1->prepare(p->o1->poseR, p->o1->poseT, p->o1->poseCount);
        tri2->prepare(p->o2->poseR, p->o2->poseT, p->o2->poseCount);

        // compute intersections between iTris
        intersectionList ilist = computeTriangleIntersection(tri1, tri2);
        if (!ilist.empty()) {
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("%d intersections (tri %d, %d)\n", isize(ilist), tri1->id,
                      tri2->id);
          }
          cdoi.triIntersections.push_back(std::move(ilist));
        }
      }

      if (!cdoi.triIntersections.empty()) {
        allIntersections.push_back(std::move(cdoi));
      }
    }
    if (countContactCollisions) numCollisions += RAPID_num_contacts;
  }
  if (verboseLevel >= SO_DEBUG) {
    logPrintf("%d cdois\n", isize(allIntersections));
  }
  return allIntersections;
}
