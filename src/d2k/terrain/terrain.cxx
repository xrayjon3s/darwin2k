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
#include <dyno.h>
#include <dynoAux.h>
#include <configuration.h>
#include <mathClasses.h>
#include <d2kSimulator.h>
#include <paramParser.h>
#include <terrain.h>
#include <locomotion.h>
#include <dynoConstraint.h>
#include <intersect.h>
#include <collision.h>
#include <patch.h>

DEFINE_CLASS_ID(terrainModel);

//######################################################################
// methods for terrainModel
//######################################################################


//######################################################################
//
// int terrainModel::simInit(d2kSimulator *Ev)
//
//######################################################################

int terrainModel::simInit(d2kSimulator *Ev) {
  int retval = d2kComponent::simInit(Ev);

  return retval;
}

//######################################################################
//
// int terrainModel::init(configuration *Cfg)
//
//######################################################################

int terrainModel::init(configuration *Cfg) {
  int i;
  int retval = 1;

  if (!d2kComponent::init(Cfg)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("terrainModel::init()");
      logPrintf("  d2kComponent::init() returned 0\n");
    }
    return 0;
  }

  if (terrainFilename[0]) {
    dc = daInitializeObstacles(sim->ds, terrainFilename);
  } else {
    dc = new dynoContactor;
    sim->ds->addObject(dc);
  }

  if (!dc) {
    logError("terrainModel::init");
    logPrintf("  failed to create dynoContactor (see above).\n");
    return 0;
  }
  dc->verboseLevel = verboseLevel;
  dc->tol = tol;

  terrainRecs.clear();

  for (i = 0; i < dc->cd->obstacles->n; i++) {
    cdObject *obj = (cdObject *)(dc->cd->obstacles->list[i]);
    if (IS_OF_TYPE(obj, cdPolyhedronObstacle, 1)) {
      for (int j = 0; j < dc->numRecords(); j++) {
	cdRecord *cdr = dc->getRecord(i);
	if (cdr->o == obj) {
	  terrainRecs.addPtr(cdr);
	}
      }
    }
  }

  for (i = 0; i < cfg->numEndPoints(); i++) {
    if (IS_OF_TYPE(cfg->getEndPoint(i)->tool, locomotorModule, 1)) {
      locomotorModule *lm = (locomotorModule *)(cfg->getEndPoint(i)->tool);
      if (!lm->addContactInfo(dc)) {
	logError("terrainModel::init");
	logPrintf("  failed to add contact info for module %d (%s)\n",
		  lm->ref, lm->className());
	retval = 0;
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
    for (i = 0; i < dc->cd->obstacles->n; i++) {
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

  parser->QGET_DOUBLE(tol);
  parser->QGET_INT(verboseLevel);

  if (parser->getString("terrainFilename", temp)) {
    strncpy(terrainFilename, temp, 200);
  } else terrainFilename[0] = 0;
  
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
    for (i = terrainRecs.n-1; i >= 0; i--) {
      cdRecord *rec = getTerrainRec(i);
      if (rec->o && rec->o->p) {
	delete rec->o->p;
      }
      if (!dc->removeObject(getTerrainRec(i))) {
	logError("terrainModel::clearTerrain");
	logPrintf("  dynoContactor::removeObject() failed for record %d\n",
		  i);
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
int terrainModel::addTerrainFromFile(const char *fname) {
  int i, error = 0;

  ptrList *newObjects = daReadObstacles(fname, error);

  if (!newObjects || error) {
    logError("terrainModel::addTerrainFromFile");
    logPrintf("  failed to read obstacles from file %s\n", fname);
    return 0;
  }

  for (i = 0; i < newObjects->n; i++) {
    daObsStruct *o = (daObsStruct *)(newObjects->list[i]);

    if (!dc->addFixedObject(o->mp, o->muS, o->muD)) {
      logError("terrainModel::addTerrainFromFile");
      logPrintf("  failed to add object %d to dynoContactor\n", i);
      return 0;
    }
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
int terrainModel::addTerrainShape(mpoly *mp, double muS, double muD) {
  cdRecord *cdr;

  mp->process();

  cdr = dc->addFixedObject(mp, muS, muD);
  if (!cdr) {
    logError("terrainModel::addTerrainShape");
    logPrintf("  dynoCollisionDetector::addFixedObject() failed\n");
    return 0;
  }

  terrainRecs.addPtr(cdr);
  
}

//######################################################################
//
// int terrainModel::removeTerrainShape(mpoly *mp)
//
//######################################################################
int terrainModel::removeTerrainShape(mpoly *mp) {
  int i;

  for (i = 0; i < terrainRecs.n; i++) {
    cdRecord *rec = getTerrainRec(i);
    if (rec->o && rec->o->p == mp) {
      if (!dc->removeObject(rec)) {
	logError("terrainModel::removeTerrainShape");
	logPrintf("  dynoContactor::removeObject() failed for mpoly %p\n",
		  mp);
	return 0;
      }
      terrainRecs.removePtr(rec);
    }
  }


  return 1;
}


//////////////////////////////////////////////////////////////////////
// terrainMaterial
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// 
// int terrainMaterial::readParams(paramParser *p)
// 
//////////////////////////////////////////////////////////////////////

int terrainMaterial::readParams(paramParser *p) {
  int retval = 1;

  retval &= p->GET_ENUM(materialType);
  retval &= p->GET_DOUBLE(grainSize);
  retval &= p->GET_DOUBLE(bulkDensity);
  retval &= p->GET_DOUBLE(cohesion);
  retval &= p->GET_DOUBLE(internalFriction);
  
  if (!retval) {
    logError("terrainMaterial::readParams");
    logPrintf("  one or more required parameters was missing\n");
    return 0;
  }
  
  if (materialType != terrainMaterial::ROCK) {
    retval &= p->GET_DOUBLE(Nc);
    retval &= p->GET_DOUBLE(Ng);
    retval &= p->GET_DOUBLE(Nq);
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
// 
// terrainMaterial::computeDerivedConstants(double gravity)
// 
//////////////////////////////////////////////////////////////////////

void terrainMaterial::computeDerivedConstants(double gravity) {
  cNc = cohesion*1000*Nc;
  gamma = bulkDensity*gravity;
}

//////////////////////////////////////////////////////////////////////
// 
// double terrainMaterial::computeSinkage(double force, double width, 
//                                        double area)
// 
//////////////////////////////////////////////////////////////////////

double terrainMaterial::computeSinkage(double force, double width, 
				       double area) {
  // p = c*Nc + (gamma*zw)*Nq + 0.5*width*gamma*Ng

  double zw = (force/area - cNc - 0.5*width*gamma*Ng)/(gamma*Nq);
  if (zw < 0) zw = 0;

  return zw;
}




