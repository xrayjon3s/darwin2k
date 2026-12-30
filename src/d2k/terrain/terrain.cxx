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
//   $Id: terrain.cxx,v 1.39 2002/02/02 06:58:13 xrayjones Exp $
//
// Change history:
//   $Log: terrain.cxx,v $
//   Revision 1.39  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.38  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.37  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.36  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.35  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dynoUser.h>
#include <dynoAux.h>
#include <darwin2k.h>
#include <paramParser.h>
#include <terrain.h>
#include <locomotion.h>
#include <collision.h>

DEFINE_CLASS_ID(terrainModel);
DEFINE_CLASS_ID(terrainMaterial);

//######################################################################
// methods for terrainModel
//######################################################################

//######################################################################
//
// terrainModel::terrainModel(void)
//
//######################################################################
terrainModel::terrainModel(void) {
  defaultRock = NULL;
  defaultSoil = NULL;
  dc = NULL;
  tol = 1e-3;
  terrainFilename[0] = 0;
  checkLinkCollisions = 0;
}

//######################################################################
//
// terrainModel::~terrainModel(void)
//
//######################################################################
terrainModel::~terrainModel(void) {
  if (defaultRock) delete defaultRock;
  if (defaultSoil) delete defaultSoil;
}

//######################################################################
//
// int terrainModel::simInit(d2kSimulator *Ev)
//
//######################################################################

int terrainModel::simInit(d2kSimulator *Ev) {
  int retval = d2kComponent::simInit(Ev);

  cd = getD2kComponentByType(sim, collisionDetector, 1);

  if (verboseLevel >= SO_INFO) {
    if (cd) {
      logPrintf("terrainModel: found collisionDetector; using it.\n");
      cd->toolMode |= DYNO_COMPUTE_OBSTACLE_CONTACTS;
    } else {
      logPrintf("terrainModel: directly using dynoContactor\n");
    }
  }

  if (cd && cd->active) cd->toolMode |= DYNO_COMPUTE_OBSTACLE_CONTACTS;

  return retval;
}

//######################################################################
//
// int terrainModel::init(std::vector<configuration *> *Cfgs)
//
//######################################################################

int terrainModel::init(std::vector<configuration *> *Cfgs) {
  int i, j;
  int retval = 1;

  if (!d2kComponent::init(Cfgs)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainModel::init()");
      logPrintf("  d2kComponent::init() returned 0\n");
    }
    return 0;
  }

  if (terrainFilename[0]) {
    dc = daAddContactor(sim->ds);
    if (!addTerrainFromFile(terrainFilename, defaultSoil)) {
      logError("terrainModel::init");
      logPrintf("  error while adding terrain from file %s\n", terrainFilename);
      return 0;
    }
  } else {
    dc = daAddContactor(sim->ds);
  }

  if (!dc) {
    logError("terrainModel::init");
    logPrintf("  failed to create dynoContactor (see above).\n");
    return 0;
  }
  dc->verboseLevel = verboseLevel;
  dc->tol = tol;

  terrainRecs.clear();

  for (i = 0; i < isize(*dc->cd->obstacles); i++) {
    cdObject *obj = (*dc->cd->obstacles)[i];
    if (IS_OF_TYPE(obj, cdPolyhedronObstacle, 1)) {
      for (int j = 0; j < dc->numRecords(); j++) {
        cdRecord *cdr = dc->getRecord(i);
        if (cdr->o == obj) {
          terrainRecs.push_back(cdr);
        }
      }
    }
  }

  if (!cd || !cd->active) {
    // no collision detector; need to manually add objects to dynoContactor

    int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS;
    if (checkLinkCollisions) {
      flags |= DYNO_CHECK_LINK_COLLISIONS;
    }

    for (j = 0; j < isize(cfgs); j++) {
      configuration *c = getCfg(j);

      for (i = 0; i < c->numEndPoints(); i++) {
        if (IS_OF_TYPE(c->getEndPoint(i)->tool, locomotorModule, 1)) {
          locomotorModule *lm = (locomotorModule *)(c->getEndPoint(i)->tool);
          if (!lm->addContactInfo(dc, flags)) {
            logError("terrainModel::init");
            logPrintf("  failed to add contact info for module %d (%s)\n",
                      lm->ref, lm->className());
            retval = 0;
          }
        }
      }
    }
  }

  return retval;
}

//######################################################################
//
// int terrainModel::cleanup(void)
//
//######################################################################
int terrainModel::cleanup(void) {
  int i;

  if (dc) {
    for (i = 0; i < isize(*dc->cd->obstacles); i++) {
      if (IS_OF_TYPE(dc->cd->getObstacle(i), cdPolyhedronObstacle, 1)) {
        cdPolyhedronObstacle *o =
            (cdPolyhedronObstacle *)dc->cd->getObstacle(i);
        if (o->p) delete o->p;
        o->p = NULL;
      }
    }

    if (dc->ds) dc->ds->deleteObject(dc);
  }
  dc = NULL;
  return d2kComponent::cleanup();
}

//######################################################################
//
// int terrainModel::readParams(paramParser *parser)
//
//######################################################################
int terrainModel::readParams(paramParser *parser) {
  const char *temp = NULL;
  char temp2[200];

  parser->QGET_DOUBLE(tol);
  parser->QGET_INT(verboseLevel);
  parser->QGET_INT(checkLinkCollisions);

  if (parser->getString("terrainFilename", temp)) {
    strncpy(terrainFilename, temp, 200);
  } else
    terrainFilename[0] = 0;

  if (parser->getString("defaultSoil", temp, 1)) {
    strncpy(temp2, temp, 200);
    if (!parser->pushContext(temp2)) {
      logError("terrainModel::readParams");
      logPrintf("  couldn't find context for terrainMaterail %s\n", temp2);
      return 0;
    }
    defaultSoil = new terrainMaterial;
    if (!defaultSoil->readParams(parser)) {
      logError("terrainModel::readParams");
      logPrintf("  error reading parameters for terrain material %s\n", temp2);
      return 0;
    }
    parser->popContext();
  }

  temp = NULL;

  if (parser->getString("defaultRock", temp, 1)) {
    strncpy(temp2, temp, 200);
    if (!parser->pushContext(temp2)) {
      logError("terrainModel::readParams");
      logPrintf("  couldn't find context for terrainMaterail %s\n", temp2);
      return 0;
    }
    defaultRock = new terrainMaterial;
    if (!defaultRock->readParams(parser)) {
      logError("terrainModel::readParams");
      logPrintf("  error reading parameters for terrain material %s\n", temp2);
      return 0;
    }
    parser->popContext();
  }

  return d2kComponent::readParams(parser);
}

//######################################################################
//
// int terrainModel::clearTerrain(void)
//
//######################################################################
int terrainModel::clearTerrain(void) {
  int retval = 1;
  int i;

  if (dc) {
    for (i = isize(terrainRecs) - 1; i >= 0; i--) {
      cdRecord *rec = getTerrainRec(i);
      if (rec->o && rec->o->p) {
        delete rec->o->p;
      }
      if (!dc->removeObject(getTerrainRec(i))) {
        logError("terrainModel::clearTerrain");
        logPrintf("  dynoContactor::removeObject() failed for record %d\n", i);
        retval = 0;
      }
    }
  }
  terrainRecs.clear();

  return retval;
}

//######################################################################
//
// int terrainModel::addTerrainFromFile(const char *fname)
//
//######################################################################
int terrainModel::addTerrainFromFile(const char *fname, terrainMaterial *mat) {
  cdRecord *cdr;
  int i, error = 0;

  std::vector<daObsStruct *> *newObjects = daReadObstacles(fname, error);

  if (!newObjects || error) {
    logError("terrainModel::addTerrainFromFile");
    logPrintf("  failed to read obstacles from file %s\n", fname);
    return 0;
  }

  for (i = 0; i < isize(*newObjects); i++) {
    daObsStruct *o = (*newObjects)[i];

    cdr = dc->addFixedObject(o->mp, o->muS, o->muD);
    if (!cdr) {
      logError("terrainModel::addTerrainFromFile");
      logPrintf("  failed to add object %d to dynoContactor\n", i);
      return 0;
    }
    cdr->objectCBdata = mat;
    cdr->owner = this;
    delete o;
  }

  delete newObjects;
  return 1;
}

//######################################################################
//
// int terrainModel::addTerrainShape(mpoly *mp, double muS, double muD)
//
//######################################################################
int terrainModel::addTerrainShape(mpoly *mp, double muS, double muD,
                                  terrainMaterial *m) {
  cdRecord *cdr;

  mp->process();

  cdr = dc->addFixedObject(mp, muS, muD);
  if (!cdr) {
    logError("terrainModel::addTerrainShape");
    logPrintf("  dynoCollisionDetector::addFixedObject() failed\n");
    return 0;
  }
  cdr->objectCBdata = m;
  cdr->owner = this;

  terrainRecs.push_back(cdr);
  return 1;
}

//######################################################################
//
// int terrainModel::removeTerrainShape(mpoly *mp)
//
//######################################################################
int terrainModel::removeTerrainShape(mpoly *mp) {
  int i;

  for (i = 0; i < isize(terrainRecs); i++) {
    cdRecord *rec = getTerrainRec(i);
    if (rec->o && rec->o->p == mp) {
      if (!dc->removeObject(rec)) {
        logError("terrainModel::removeTerrainShape");
        logPrintf("  dynoContactor::removeObject() failed for mpoly %p\n", mp);
        return 0;
      }
      removeValue(terrainRecs, rec);
    }
  }

  return 1;
}
