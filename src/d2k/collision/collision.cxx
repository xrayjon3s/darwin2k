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
#include <dyno.h>
#include <dynoCollision.h>
#include <dynoAux.h>
#include <configuration.h>
#include <collision.h>
#include <synDB.h>
#include <paramParser.h>

DEFINE_CLASS_ID(collisionDetector);

static int currentTriId = 0;

int parseObstacleFile(const char *filename, ptrList *objects, 
		      int createITris, int verboseLevel);

//////////////////////////////////////////////////////////////////////
//
// collisionDetector::collisionDetector
//
//////////////////////////////////////////////////////////////////////

collisionDetector::collisionDetector(void) {
  cd = NULL;
  addCfgLinks = 1;
  checkJointLimits = 0;
  createITris = 0;
}

collisionDetector::~collisionDetector(void) {
  delete cd;
}

int collisionDetector::init(configuration *Cfg) {
  int i;

  cfg = Cfg;  

  if (!cd) cd = new dynoCollisionDetector;

  if (addCfgLinks) {
    for (i = 0; i < cfg->mech->numLinks(); i++) {
      cd->addLinkModel(cfg->mech->getLink(i));
    }
  }

  return evComponent::init(Cfg);
}

int collisionDetector::cleanup(void) {
  if (!cfg) return 1;
  if (cd) delete cd;
  cd = NULL;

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

  if (cd) delete cd;
  
  if (readObstacles) {
    cd = new dynoCollisionDetector;

    if (!parseObstacleFile(obstacleFilename, &obstacles, createITris,
			   verboseLevel)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("collisionDetector::readParams");
	logPrintf("  couldn't parse obstacle file %s\n", obstacleFilename);
      }
      return 0;
    }
    for (int i = 0; i < obstacles.n; i++) {
      if (!cd->addObstacle((cdPolyhedronObstacle *)obstacles(i))) {
	logError("collisionDetector::readParams");
	logPrintf("  dynoCollisionDetector::addObstacle failed\n");
	return 0;
      }
    }
  }

  return 1;
}

int collisionDetector::checkCollisions(void) {
  int i, j;

  numCollisions = 0;

  if (cd) numCollisions = cd->checkCollisions();
  else {
    logError("collisionDetector::checkCollisions");
    logPrintf("  no dynoCollisionDetector!\n");
    return 0;
  }

  if (checkJointLimits) {
    for (i = 0; i < cfg->mech->numJoints(); i++) {
      joint *jt = cfg->mech->getJoint(i);
      
      if (!jt->limits) continue;
      for (j = 0; j < jt->dim(); j++) {
	if (!jt->limits[j]) continue;
	if ((jt->pos(j) < jt->min(j) || jt->pos(j) > jt->max(j))) {
	  if (verboseLevel >= SO_DEBUG) {
	    logPrintf("joint limit: joint %d:%d = %.3f [%.3f -> %.3f]\n", i,
		      j, jt->pos(j), jt->min(j), jt->max(j));
	  }
	  numCollisions++;
	}
      }
    }
  }

  return numCollisions;
}

//////////////////////////////////////////////////////////////////////
// ptrList *collisionDetector::computeIntersections(void)
//   returns a ptrList of cdObjectIntersections.
//   caller should destroy the returned ptrList and its
//   contents when done with it.
//////////////////////////////////////////////////////////////////////
ptrList *collisionDetector::computeIntersections(void) {
  if (!cd) {
    logError("collisionDetector::computeIntersections");
    logPrintf("  no dynoCollisionDetector!\n");
    return NULL;
  }
  return cd->computeIntersections();
}

int parseObstacleFile(const char *filename, ptrList *objects, 
		      int createITris, int verboseLevel) {
  FILE *fp = fopen(filename, "r");
  char obsType[200];
  int obsId;
  int numRead = 0;

  if (!fp) {
    if (verboseLevel >= SO_ERRORS) {
      logError("parseObstacleFile");
      logPrintf("  Couldn't open obstacle file %s\n", filename);
    }
    return 0;
  }

  while (fscanf(fp, "%s %d", obsType, &obsId) == 2) {
    if (strcmp(obsType, "polyhedronObstacle")) {
      logError("parseObstacleFile");
      logPrintf("  obstacle type %s not supported for collision detection\n", 
		obsType); 
      return 0;
    }

    mpoly *mp = readMPoly(fp);
    if (!mp) {
      logError("parseObstacleFile");
      logPrintf("  couldn't read obstacle from file %s\n", filename);
      logPrintf("  obstacle type = %s, id = %d\n", obsType, obsId);
      logPrintf("  (successfully read %d obstacles before this one)\n",
		numRead);
      return 0;
    }
    char *name = NULL;

    if (verboseLevel) {
      name = new char[40];
      sprintf(name, "polyhedronObstacle%d", obsId);
      logPrintf("collisionDetector: added object %s\n", name);
    }
    cdPolyhedronObstacle *o = new cdPolyhedronObstacle(name);
    o->setObstacle(mp, createITris);
    objects->addPtr(o);
    numRead++;
  }

  return 1;
}
