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

#include <ptrList.h>
#include <mechanism.h>
#include <configuration.h>
#include <obstacles.h>
#include <collision.h>
#include <RAPID.h>
#include <synDB.h>
#include <paramParser.h>
#include <intersect.h>

DEFINE_CLASS_ID(cdObject);
DEFINE_CLASS_ID(cdPolyhedronObstacle);
DEFINE_CLASS_ID(cdBody);
DEFINE_CLASS_ID(collisionDetector);

static int currentTriId = 0;
ptrList *createCDBodies(configuration *cfg, 
			int createITris,
			int selfCollisionMode,
			int verbose);
#if 0
ptrList *addCfgToCD(configuration *cfg, collisionDetector *cd,
		    int createITris,
		    int selfCollisionMode,
		    int verbose = 0);
#endif
int parseObstacleFile(const char *filename, ptrList *objects, 
		      int createITris, int verbose);

//////////////////////////////////////////////////////////////////////
//
// cdObject::cdObject(void);
//
//////////////////////////////////////////////////////////////////////
cdObject::cdObject(const char *Name) { 
  fixed = 1; 
  index = -1; 
  processed = 0;
  m = new RAPID_model; 
  ignoreList = NULL; 
  name = Name;
  iTris = NULL;
  userData = NULL;
}
  
//////////////////////////////////////////////////////////////////////
//
// cdObject::~cdObject(void);
//
//////////////////////////////////////////////////////////////////////
cdObject::~cdObject(void) { 
  cleanup();
}

void cdObject::cleanup(void) {
  delete m; m = NULL;
  if (ignoreList) {
    delete ignoreList; 
    ignoreList = NULL;
  }
  deleteITris();
}

void cdObject::deleteITris(void) {
  if (!iTris) return;
  for (int i = 0; i < iTris->n; i++) {
    delete (iTri *)(iTris->list[i]);
  }
  delete iTris;
  iTris = 0;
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
			    ptrList *iTris, cdObject *o) {
  int i1, i2, i3;

  if (poly->npts < 3) return;

  i1 = 0; i2 = 1; i3 = poly->npts-1;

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
      m->AddTri(t1->v, t2->v, t3->v, iTris->n);
      iTri *it = new iTri(*t1, *t2, *t3);
      it->id = iTris->n;
      it->cdo = o;
      iTris->addPtr(it);
    } else {
      m->AddTri(t1->v, t2->v, t3->v, currentTriId++);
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
      m->AddTri(t1->v, t2->v, t3->v, iTris->n);
      iTri *it = new iTri(*t1, *t2, *t3);
      it->id = iTris->n;
      iTris->addPtr(it);
    } else {
      m->AddTri(t1->v, t2->v, t3->v, currentTriId++);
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
void processMPolyGeometry(RAPID_model *m, mpoly *mp, ptrList *iTris,
			  cdObject *o) {
  for (int j = 0; j < mp->nfaces; j++) {
    growRapidModelFromPoly(m, &mp->faces[j], iTris, o);
  }
}

//////////////////////////////////////////////////////////////////////
//
// cdObject::getPose - copies identity matrix to r and t
//
//////////////////////////////////////////////////////////////////////

void cdObject::getPose(double r[3][3], double t[3]) {
  bzero(r, 9*sizeof(double));
  bzero(t, 3*sizeof(double));
  r[0][0] = r[1][1] = r[2][2] = 1.0;
}

void cdObject::getPose(matrix &r, triple &t) {
  t = 0;
  r.makeIdentity();
}


//////////////////////////////////////////////////////////////////////
//
//  cdObject::processLinkGeometry(link *l)
//
//////////////////////////////////////////////////////////////////////
void cdObject::processLinkGeometry(link *l, int createITris) {
  ptrList *p;

  if (l->lpolyList) {
    // link has low-detail polys
    p = l->lpolyList;
  } else {
    p = l->mpolyList;
  }

  if (iTris) deleteITris();
  if (createITris) {
    if (!iTris) iTris = new ptrList(40);
  }

  for (int i = 0; i < p->n; i++) {
    mpoly *mp = (mpoly *)(p->list[i]);
    processMPolyGeometry(m, mp, iTris, this);
  }
}

//////////////////////////////////////////////////////////////////////
//
//  cdPolyhedronObstacle::cdPolyhedronObstacle(polyhedronObstacle *o)
//
//////////////////////////////////////////////////////////////////////
cdPolyhedronObstacle::cdPolyhedronObstacle(const char *Name) : cdObject(Name) {
  o = NULL;
}

//////////////////////////////////////////////////////////////////////
//
//  cdPolyhedronObstacle::cdPolyhedronObstacle(polyhedronObstacle *o)
//
//////////////////////////////////////////////////////////////////////
void cdPolyhedronObstacle::setObstacle(polyhedronObstacle *O,
				       int createITris) {
  o = O;
  if (iTris) deleteITris();
  if (createITris) {
    if (!iTris) iTris = new ptrList(40);
  }

  m->BeginModel();
  processMPolyGeometry(m, o->p, iTris, this);
  m->EndModel();
}

cdPolyhedronObstacle::~cdPolyhedronObstacle(void) {
  if (o) delete o;
}



//////////////////////////////////////////////////////////////////////
//
// cdBody::cdBody - creates a new cdBody for an existing link and
//   generates RAPID_model object from the link's geometry
//
//////////////////////////////////////////////////////////////////////

cdBody::cdBody(const char *Name) : cdObject(Name) {
  l = NULL;
}


void cdBody::setLink(link *L, int createITris) {
  l = L;
  l->cdb = this;
  fixed = 0;

  if (iTris) deleteITris();

  m->BeginModel();
  processLinkGeometry(l, createITris);
  m->EndModel();
}


//////////////////////////////////////////////////////////////////////
//
// cdBody::getPose - copies pose info from link to r and t
//
//////////////////////////////////////////////////////////////////////

void cdBody::getPose(double r[3][3], double t[3]) {
  triple offset = l->x - l->r*l->com;

  bcopy(l->r.elem(), r, 9*sizeof(double));
  t[0] = offset(0);
  t[1] = offset(1);
  t[2] = offset(2);
}

void cdBody::getPose(matrix &m, triple &t) {
  t = l->x - l->r*l->com;
  m = l->r;
}





//////////////////////////////////////////////////////////////////////
//
// collisionDetector::collisionDetector
//
//////////////////////////////////////////////////////////////////////

collisionDetector::collisionDetector(void) {
  objects = new ptrList;
  obstacles = new ptrList;
  cfgObjects = NULL;
  checkJointLimits = 0;
  checkSelfCollisions = CD_ALL;
  addCfgLinks = 1;
  createITris = 0;
  
  pairs = NULL;
}

collisionDetector::~collisionDetector(void) {
  for (int i = 0; i < obstacles->n; i++) {
    delete (cdObject *)(obstacles->list[i]);
  }
  delete obstacles;
  delete objects;

  // cleanup() will be called by ~evComponent
}

void collisionDetector::freeIntersectionList(ptrList *oiList) {
  for (int i = 0; i < oiList->n; i++) {
    cdObjectIntersection *cdoi = (cdObjectIntersection *)(oiList->list[i]);
    delete cdoi;
  }
  delete oiList;
}

int collisionDetector::init(configuration *Cfg) {
  cfg = Cfg;  
  if (addCfgLinks) {
    cfgObjects = createCDBodies(cfg, checkSelfCollisions, 
				createITris, verboseLevel);
    addObjects(obstacles);
    addObjects(cfgObjects);
    createPairs();
  }
  return evComponent::init(Cfg);
}

int collisionDetector::addLinkModel(link *l, void *userData) {
  if (!cfgObjects) cfgObjects = new ptrList();
  //
  // first, create cdBodies for the root
  //
  cdBody *b = new cdBody;
  b->userData = userData;
  b->setLink(l, createITris);
  cfgObjects->addPtr(b);
  return 1;
}

int collisionDetector::cleanup(void) {
  if (!cfg) return 1;

  clearPairs();
  if (cfgObjects) {
    for (int i = 0; i < cfgObjects->n; i++) {
      cdBody *b = (cdBody *)(cfgObjects->list[i]);
      if (verboseLevel && b->name) delete [] b->name;
      delete b;
    }
    delete cfgObjects;
  }
  cfgObjects = NULL;

  // just clear the object list; we've deleted the cdBodies and we still
  // have the list of obstacles for next time.
  objects->clear();

  return evComponent::cleanup();
}

int collisionDetector::readParams(paramParser *p) {
  int readObstacles;
  const char *obstacleFilename;
  p->GET_ENUM(checkSelfCollisions); 
  p->GET_INT(readObstacles);
  p->GET_INT(checkJointLimits);
  p->QGET_INT(verboseLevel);
  p->QGET_INT(createITris);
  p->QGET_INT(addCfgLinks);
  if (readObstacles) {
    if (!p->GET_STRING(obstacleFilename)) {
      if (verboseLevel > SO_ERRORS) {
	logError("collisionDetector::readParams()");
	logPrintf("  no obstacleFilename specified, but readObstacles = 1.\n");
      }
      return 0;
    }
  }
  
  if (readObstacles && !parseObstacleFile(obstacleFilename, obstacles,
					  createITris, verboseLevel)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("collisionDetector::readParams()");
      logPrintf("  couldn't parse obstacle file %s\n", obstacleFilename);
    }
    return 0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// collisionDetector::addObject
//
//////////////////////////////////////////////////////////////////////

void collisionDetector::addObject(cdObject *o) {
  objects->addPtr(o);
  o->index = objects->n-1;
  o->processed = 0;
  if (pairs) {
    //only call createPairs here if we need to update
    createPairs();  
  }
}

void collisionDetector::addObjects(ptrList *p) {
  for (int i = 0; i < p->n; i++) {
    cdObject *o = (cdObject *)(p->list[i]);
    objects->addPtr(o);
    o->index = objects->n-1;
    o->processed = 0;
  }
  if (pairs) { 
    //only call createPairs here if we need to update
    createPairs();  
  }
}

//////////////////////////////////////////////////////////////////////
//
// collisionDetector::createPairs() - for all pairs of objects, checks
//   to see if collision checking should be performed based on 
//   each object's ignoredList and fixed fields.
//
//////////////////////////////////////////////////////////////////////
void collisionDetector::createPairs(void) {
  int i, j, k;
  cdObject *o1, *o2;
  int updating = 0;

  if (pairs) {
    updating = 1;
  } else {
    pairs = new ptrList;
  }

  for (i = 0; i < objects->n; i++) {
    o1 = getObject(i);

    for (j = i+1; j < objects->n; j++) {
      o2 = getObject(j);

      if (updating && o2->processed) continue;
      if (o1->fixed && o2->fixed) continue;

      if (o1->ignoreList) {
	for (k = 0; k < o1->ignoreList->n; k++) {
	  if (o1->ignoreList->list[k] == o2) break;
	}
      } 
      if (!o1->ignoreList || k == o1->ignoreList->n) {
	cdPair *pair = new cdPair(o1, o2);
	pairs->addPtr(pair);
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("adding pair %s (%p) and %s (%p)\n",
		    pair->o1->name, pair->o1,
		    pair->o2->name, pair->o2);
	}
      }
    }
    o1->processed = 1;
  }
}

// in each pair, the first object will be for a link and the second
// for an obstacle
int collisionDetector::createLinkObstaclePairs(void) {
  addObjects(obstacles);
  addObjects(cfgObjects);
  
  int updating = 0;

  if (pairs) {
    updating = 1;
  } else {
    pairs = new ptrList;
  }

  for (int i = 0; i < cfgObjects->n; i++) {
    cdBody *b = (cdBody *)(cfgObjects->list[i]);
    for (int j = 0; j < obstacles->n; j++) {
      cdObject *o = (cdObject *)(obstacles->list[j]);

      if (updating && b->processed) continue;

      int k;
      if (b->ignoreList) {
	for (k = 0; k < b->ignoreList->n; k++) {
	  if (b->ignoreList->list[k] == o) break;
	}
      } 
      if (!b->ignoreList || k == b->ignoreList->n) {
	cdPair *pair = new cdPair(b, o);
	pairs->addPtr(pair);
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("adding pair %s (%p) and %s (%p)\n",
		    pair->o1->name, pair->o1,
		    pair->o2->name, pair->o2);
	}
      }
    }
    b->processed = 1;
  }
  return 1;
}

void collisionDetector::clearPairs(void) {
  if (!pairs) return;
  
  for (int i = 0; i < pairs->n; i++) {
    delete getPair(i);
  }

  delete pairs;
  pairs = NULL;
}

int collisionDetector::checkCollisions(void) {
  int i;
  double r1[3][3], r2[3][3];
  double t1[3], t2[3];

  numCollisions = 0;

  for (i = 0; i < pairs->n; i++) {
    cdPair *p = getPair(i);

    p->o1->getPose(r1, t1);
    p->o2->getPose(r2, t2);

    RAPID_Collide(r1, t1, p->o1->m, r2, t2, p->o2->m, RAPID_FIRST_CONTACT);
    if (RAPID_num_contacts && verboseLevel >= SO_DEBUG) {
      logPrintf("collision:  %s and %s\n", 
	     p->o1->name, p->o2->name);
    }
    numCollisions += RAPID_num_contacts;
  }

  if (checkJointLimits) {
    for (i = 0; i < cfg->mech->joints->n; i++) {
      joint *jt = cfg->mech->getJoint(i);
      if (jt->useLimits && (jt->val < jt->min || jt->val > jt->max)) {
	if (verboseLevel >= SO_DEBUG) {
	  logPrintf("joint limit: joint %d = %.3f [%.3f -> %.3f]\n", i,
		 jt->val, jt->min, jt->max);
	}
	numCollisions++;
      }
    }
  }

  return numCollisions;
}

//////////////////////////////////////////////////////////////////////
//
// int collisionDetector::removeObject(cdObject *o)
//   removes o from the list of objects and deletes all cdPairs 
//   referencing o.
//   this should be called when removing an object (usually obstacle) 
//   from the simulation.  
//////////////////////////////////////////////////////////////////////
int collisionDetector::removeObject(cdObject *o) {
  int i;

  // first, remove all pairs referencing the object
  for (i = 0; i < pairs->n; i++) {
    cdPair *p = getPair(i);
    if (p->o1 == o || p->o2 == o) {
      delete p;
    }
    pairs->removePtr(i);
    i--;
  }

  // next, move the last object in the object list into o's slot
  // (which is recorded in o->index)
  objects->list[o->index] = objects->list[objects->n-1];
  getObject(o->index)->index = o->index;
  objects->n--;

  // look through the ignoredList for each object and
  // remove any references to o
  for (i = 0; i < objects->n; i++) {
    cdObject *oo = getObject(i);
    if (oo->ignoreList) {
      for (int j = 0; j < oo->ignoreList->n; j++) {
	if (oo->ignoreList->list[j] == o) {
	  oo->ignoreList->removePtr(j);
	  j--;
	}
      }
    }
  }

  // also remove o from the obstacle list, if present
  obstacles->removePtr(o);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// ptrList *collisionDetector::computeIntersections(void)
//   returns a ptrList of cdObjectIntersections.
//   caller should destroy the returned ptrList and its
//   contents when done with it.
//////////////////////////////////////////////////////////////////////
ptrList *collisionDetector::computeIntersections(void) {
  int i;
  double r1[3][3], r2[3][3];
  matrix r(3, 3);
  triple t;
  double t1[3], t2[3];
  ptrList *allIntersections = NULL;

  numCollisions = 0;

  for (i = 0; i < pairs->n; i++) {
    cdPair *p = getPair(i);

    // note: when using pairs created by createLinkObstacle pairs,
    // o1 is the robot's link and o2 is the obstacle object
    p->o1->getPose(r1, t1);
    p->o2->getPose(r2, t2);

    RAPID_Collide(r1, t1, p->o1->m, r2, t2, p->o2->m, RAPID_ALL_CONTACTS);
    if (RAPID_num_contacts) {
      if (verboseLevel >= SO_DEBUG) {
	logPrintf("collision: %s and %s\n", 
		  p->o1->name, p->o2->name);
      }

      cdObjectIntersection *cdoi = NULL;

      for (int j = 0; j < RAPID_num_contacts; j++) {
	iTri *tri1, *tri2;
	if (!p->o1->iTris) {
	  if (verboseLevel >= SO_ERRORS) {
	    logError("collisionDetector::computeIntersections");
	    logPrintf(" %s %p (name = %s) has no iTris!\n",
		      p->o1->className(), p->o1, p->o1->name);
	  }
	  return NULL;
	}
	if (!p->o2->iTris) {
	  if (verboseLevel >= SO_ERRORS) {
	    logError("collisionDetector::computeIntersections");
	    logPrintf(" %s %p (name = %s) has no iTris!\n",
		      p->o2->className(), p->o2, p->o2->name);
	  }
	  return NULL;
	}
	tri1 = (iTri *)(p->o1->iTris->list[RAPID_contact[j].id1]);
	tri2 = (iTri *)(p->o2->iTris->list[RAPID_contact[j].id2]);

	// compute world coords for iTris
	p->o1->getPose(r, t);
	tri1->computeWorldCoords(r, t);
	p->o2->getPose(r, t);
	tri2->computeWorldCoords(r, t);

	// compute intersections between iTris
	ptrList *ilist = computeTriangleIntersection(tri1, tri2);
	if (ilist) {
	  if (!cdoi) {
	    cdoi = new cdObjectIntersection(p->o1, p->o2);
	    if (verboseLevel >= SO_DEBUG) {
	      logPrintf("creating cdoi %p for objects %s (%d) and %s (%d)\n",
			cdoi,
			p->o1->name, p->o1->index, 
			p->o2->name, p->o2->index);
	    }
	  }
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("%d intersections (tri %d, %d)\n",
		      ilist->n, tri1->id, tri2->id);
	  }
	  cdoi->triIntersections.addPtr(ilist);
	}
      }

      if (cdoi) {
	if (!allIntersections) allIntersections = new ptrList(10);
	allIntersections->addPtr(cdoi);
      }
    }
    numCollisions += RAPID_num_contacts;
  }
  if (verboseLevel >= SO_DEBUG) {
    if (allIntersections) {
      logPrintf("%d cdois\n", allIntersections->n);
    } else {
      logPrintf("no intersections\n");
    }
  }
  return allIntersections;
}

ptrList *createCDBodies(configuration *cfg, int mode, int createITris,
			int verboseLevel) {
  int i, j;
  mechanism *mech = cfg->mech;
  ptrList *cdbList = new ptrList(mech->links->n);
  char *name = NULL;

  //
  // first, create cdBodies for the root
  //
  link *l = cfg->mech->root;
  if (verboseLevel >= SO_DEBUG) {
    name = new char[40];
    sprintf(name, "root");
  }
  cdBody *b = new cdBody(name);
  b->setLink(l, createITris);
  cdbList->addPtr(b);


  //
  // create cdBodies for remaining links
  //
  for (i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);
    // link 0 of each chain is done by parent (or base)
    for (j = 1; j < c->numLinks(); j++) {
      if (verboseLevel == SO_DEBUG) {
	name = new char[40];
	sprintf(name, "chain%d_link%d", i, j);
      } else name = NULL;
      l = c->getLink(j);
      cdBody *b = new cdBody(name);
      b->setLink(l, createITris);
      cdbList->addPtr(b);
    }
  }

  switch(mode) {
  case CD_ALL:
    for (i = 0; i < cfg->numModules(); i++) {
      module *m = cfg->getModule(i);
      
      m->addAdditionalIgnoredCDPairs();
    }
    break;

  case CD_IGNORE_JOINTS:
    //
    // just disable checking for links attached to the same joint
    //	 
    for (i = 0; i < mech->joints->n; i++) {
      joint *jt = mech->getJoint(i);
      link *l1 = jt->l[0];
      link *l2 = jt->l[1];
      
      l1->cdb->addIgnoredObject(l2->cdb);
      l2->cdb->addIgnoredObject(l1->cdb);
    }

    for (i = 0; i < cfg->numModules(); i++) {
      module *m = cfg->getModule(i);
      
      m->addAdditionalIgnoredCDPairs();
    }
    break;

  case CD_NONE:
    // 
    // disable checking for all pairs of links
    //

    for (i = 0; i < mech->links->n-1; i++) {
      link *l1 = mech->getLink(i);

      for (int j = i+1; j < mech->links->n; j++) {
	link *l2 = mech->getLink(j);

	l1->cdb->addIgnoredObject(l2->cdb);
	l2->cdb->addIgnoredObject(l1->cdb);
      }
    }
    break;
  }

  return cdbList;
} 

#if 0
ptrList *addCfgToCD(configuration *cfg, collisionDetector *cd, int mode,
		    int createITris, int verboseLevel) {
  ptrList *p = createCDBodies(cfg, mode, createITris, verboseLevel);
  cd->addObjects(p);
  return p;
}
#endif

int parseObstacleFile(const char *filename, ptrList *objects, 
		      int createITris, int verboseLevel) {
  FILE *fp = fopen(filename, "r");
  char obsType[200];
  int obsId;

  if (!fp) {
    if (verboseLevel >= SO_ERRORS) {
      logError("parseObstacleFile");
      logPrintf("  Couldn't open obstacle file %s\n", filename);
    }
    return 0;
  }

  while (fscanf(fp, "%s %d", obsType, &obsId) == 2) {
    obstacle3 *obs = createObstacle3ByName(obsType);
    
    if (!obs) {
      if (verboseLevel >= SO_ERRORS) {
	logError("parseObstacleFile");
	logPrintf("  Bad obstacle type: %s\n", obsType); 
      }
      return 0;
    }

    obs->id = obsId;
    obs->initFromFile(fp);

    if (IS_OF_TYPE(obs, polyhedronObstacle, 1)) {
      char *name = NULL;
      if (verboseLevel) {
	name = new char[40];
	sprintf(name, "polyhedronObstacle%d", obsId);
	logPrintf("collisionDetector: added object %s\n", name);
      }
      cdPolyhedronObstacle *o = new cdPolyhedronObstacle(name);
      o->setObstacle((polyhedronObstacle *)obs, createITris);
      objects->addPtr(o);
    } else {
      if (verboseLevel >= SO_ERRORS) {
	logError("parseObstacleFile");
	logPrintf("  collision detection not supported for obstacle type %s\n",
		  obs->className());
      }
    }
  }

  return 1;
}
