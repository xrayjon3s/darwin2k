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

#include <dynoLocal.h> 
#pragma hdrstop
#include <dynoAux.h>
#include <dynoCollision.h>

ptrList *daReadObstacles(FILE *fp, int &error) {
  ptrList *p = NULL;
  int failed = 0;
  int numMPolys = 0;
  double muS, muD;
  int i;

  error = 0;

  mpoly *mp = NULL;
  daObsStruct *obs = NULL;

  if (fscanf(fp, "%d", &numMPolys) != 1) {
    logError("daReadObstacles");
    logPrintf("  couldn't read number of obstacles");
    error = 1;
    return NULL;
  }

  for (i = 0; i < numMPolys; i++) {
    if (fscanf(fp, "%lf %lf", &muS, &muD) != 2) {
      logError("daReadObstacles");
      logPrintf("  couldn't read static & dynamic friction coefficients\n");
      logPrintf("  for obstacle %d\n", i);
      error = 1;
      break;
    }

    mp = readMPoly(fp);
    if (mp) {
      obs = new daObsStruct(mp, muS, muD);
      if (!p) p = new ptrList(numMPolys);
      p->addPtr(obs);
    } else {
      logError("daReadObstacles");
      logPrintf("  failed to read mpoly %d of %d\n", i+1, numMPolys);
      error = 1;
      break;
    }
  }

  return p;
}

ptrList *daReadObstacles(const char *filename, int &error) {
  error = 0;

  if (!filename) {
    logError("daReadObstacles");
    logPrintf("  NULL filename supplied!\n");
    return NULL;
  }
  FILE *fp = fopen(filename, "r");
  if (!fp) {
    logError("daReadObstacles");
    logPrintf("  couldn't open file %s\n", filename);
    return NULL;
  }
  
  ptrList *p = daReadObstacles(fp, error);
  fclose(fp);

  if (!p || error) {
    logError("daReadObstacles");
    logPrintf("  error(s) reading obstacles from file %s\n", filename);
  }

  return p;
}

dynoContactor *daInitializeObstacles(dynamicSystem *ds, const char *filename) {
  int error = 0;
  int i;

  ptrList *obstacles = daReadObstacles(filename, error);

  if (error) {
    logError("daInitializeObstacles");
    logPrintf("  failed to read obstacles from file %s\n", filename);
    return 0;
  }

  dynoContactor *dc = new dynoContactor(ds);

  if (obstacles && obstacles->n) {
    for (i = 0; i < obstacles->n; i++) {
      daObsStruct *o = (daObsStruct *)(obstacles->list[i]);

      if (!dc->addFixedObject(o->mp, o->muS, o->muD)) {
	logError("daInitializeObstacles");
	logPrintf("  failed to add object %d to dynoContactor\n", i);
	error = 1;
	break;
      }
      delete o;
    }
  }

  if (error) {
    delete dc;
    dc = NULL;

    for (i = 0; i < obstacles->n; i++) {
      daObsStruct *o = (daObsStruct *)(obstacles->list[i]);
      delete o->mp;
      delete o;
    }
  }

  if (obstacles) delete obstacles;

  return dc;
}


