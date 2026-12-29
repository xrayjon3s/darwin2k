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
//   $Id: collision.cxx,v 1.17 2003/01/07 22:08:02 xrayjones Exp $
//
// Change history:
//   $Log: collision.cxx,v $
//   Revision 1.17  2003/01/07 22:08:02  xrayjones
//   Fixed bug
//
//   Revision 1.16  2002/01/29 06:22:45  xrayjones
//   Reorganizing
//
//   Revision 1.15  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.14  2002/01/27 17:02:20  xrayjones
//   Fixed collisionDetector bug
//
//   Revision 1.13  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <paramParser.h>
#include <dynoUser.h>
#include <dynoAux.h>
#include <darwin2k.h>
#include <collision.h>

DEFINE_CLASS_ID(collisionDetector);

static int currentTriId = 0;

//////////////////////////////////////////////////////////////////////
//
// collisionDetector::collisionDetector
//
//////////////////////////////////////////////////////////////////////

collisionDetector::collisionDetector(void) {
  dc = NULL;
  addCfgLinks = 1;
  checkJointLimits = 0;
  onlyFirst = 1;
  linkMode = 0;
  toolMode = 0;
  defaultMuS = 1.0;
  defaultMuD = 1.0;
  obstacleFilename = NULL;
}

collisionDetector::~collisionDetector(void) {
  if (obstacleFilename) delete[] obstacleFilename;
}

int collisionDetector::cleanup(void) {
  int i, j;

  if (!cfg) {
    dc = NULL;
    return 1;
  }

  if (dc) {
    for (j = 0; j < isize(cfgs); j++) {
      configuration *c = getCfg(j);

      for (i = 0; i < c->mech->numLinks(); i++) {
        link *l = c->mech->getLink(i);
        if (l->cdb) {
          dc->removeLink(c->mech->getLink(i));
        }
      }
    }
  }

  return d2kComponent::cleanup();
}

int collisionDetector::readParams(paramParser *p) {
  int readObstacles = 0;
  int readSelfCollisions = 0;
  int checkSelfCollisions = 0;

  if (p->GET_INT(checkSelfCollisions)) {
    readSelfCollisions = 1;
    linkMode = DYNO_CHECK_LINK_COLLISIONS | DYNO_CHECK_OBSTACLE_COLLISIONS;
  } else {
    linkMode = DYNO_CHECK_OBSTACLE_COLLISIONS;
  }
  toolMode = linkMode;

  if (p->QGET_INT(linkMode) && readSelfCollisions) {
    logWarning("collisionDetector::readParams");
    logPrintf("  overriding value of checkSelfCollisions with linkMode = %d\n",
              linkMode);
  }
  if (p->QGET_INT(toolMode) && readSelfCollisions) {
    logWarning("collisionDetector::readParams");
    logPrintf("  overriding value of checkSelfCollisions with toolMode = %d\n",
              toolMode);
  }
  p->GET_INT(readObstacles);
  p->GET_INT(checkJointLimits);
  p->QGET_INT(verboseLevel);
  p->QGET_INT(addCfgLinks);
  p->QGET_INT(onlyFirst);
  p->QGET_DOUBLE(defaultMuS);
  p->QGET_DOUBLE(defaultMuD);

  if (readObstacles) {
    if (p->GET_STRING(obstacleFilename)) {
      obstacleFilename = copyString(obstacleFilename);
    } else {
      if (verboseLevel > SO_ERRORS) {
        logError("collisionDetector::readParams()");
        logPrintf("  no obstacleFilename specified, but readObstacles = 1.\n");
      }
      return 0;
    }
  }

  return 1;
}

int collisionDetector::init(std::vector<configuration *> *Cfgs) {
  int i, j;
  std::vector<part *> contactParts;

  if (!d2kComponent::init(Cfgs)) {
    logError("terrainModel::init");
    logPrintf("  d2kComponent::init failed\n");
  }

  if (obstacleFilename) {
    dc = daInitializeObstacles(sim->ds, obstacleFilename);
    if (!dc) {
      if (verboseLevel >= SO_ERRORS) {
        logError("collisionDetector::readParams");
        logPrintf("  couldn't parse obstacle file %s\n", obstacleFilename);
      }
      return 0;
    }
    if (dc->verboseLevel < verboseLevel) dc->verboseLevel = verboseLevel;
  } else {
    dc = daAddContactor(sim->ds);
  }

  for (j = 0; j < isize(cfgs); j++) {
    configuration *c = getCfg(j);

    if (addCfgLinks) {
      // first, add links w/ tools
      for (i = 0; i < c->numEndPoints(); i++) {
        if (IS_OF_TYPE(c->getEndPoint(i)->tool, toolModule, 1)) {
          toolModule *tm = c->getEndPoint(i)->tool;
          if (!tm->addContactInfo(dc, toolMode)) {
            logError("terrainModel::init");
            logPrintf("  failed to add contact info for module %d (%s)\n",
                      tm->ref, tm->className());
            return 0;
          }
        }
      }

      for (i = 0; i < c->mech->numLinks(); i++) {
        contactParts.clear();
        if (c->mech->getLink(i)->cdb) {
          // link has already been added above
          continue;
        }
        if (!dc->addLink(c->mech->getLink(i), dynoContactor::POINT, defaultMuS,
                         defaultMuD, linkMode)) {
          logError("collisionDetector::init");
          logPrintf("  dynoContactor::addLink failed for cfg %d, link %d\n", j,
                    i);
          return 0;
        }
      }
    }
  }

  return 1;
}

int collisionDetector::checkCollisions(void) {
  int i, j, k;

  numCollisions = 0;

  if (dc)
    numCollisions = dc->checkCollisions(onlyFirst);
  else {
    logError("collisionDetector::checkCollisions");
    logPrintf("  no dynoCollisionDetector!\n");
    return 0;
  }

  if (checkJointLimits) {
    for (k = 0; k < isize(cfgs); k++) {
      configuration *c = getCfg(k);

      for (i = 0; i < c->mech->numJoints(); i++) {
        joint *jt = c->mech->getJoint(i);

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
  }

  return numCollisions;
}
