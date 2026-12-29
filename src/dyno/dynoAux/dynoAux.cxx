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
//   $Id: dynoAux.cxx,v 1.11 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: dynoAux.cxx,v $
//   Revision 1.11  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <dynoAux.h>
#include <dynoCollision.h>

dynoContactor *daAddContactor(dynamicSystem *ds) {
  int i;

  if (!ds) {
    logError("daAddContactor");
    logPrintf("  NULL dynamicSystem\n");
    return NULL;
  }

  for (i = 0; i < ds->numObjects(); i++) {
    dynoObject *obj = ds->getObject(i);
    if (IS_OF_TYPE(obj, dynoContactor, 1)) {
      return (dynoContactor *)obj;
    }
  }

  logPrintf("daAddContactor(): adding dynoContactor\n");
  dynoContactor *dc = new dynoContactor();
  ds->addObject(dc);

  return dc;
}

std::vector<daObsStruct *> *daReadObstacles(FILE *fp, int &error) {
  std::vector<daObsStruct *> *p = NULL;
  int failed = 0;
  int numMPolys = 0;
  double muS, muD;
  int i;
  int nx, ny;
  double xs, ys, xo, yo;
  char obstacleType[200];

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
    if (fscanf(fp, "%s", obstacleType) != 1) {
      logError("daReadObstacles");
      logPrintf("  couldn't read obstacle type for obstacle %d\n", i);
      error = 1;
      break;
    }

    if (!strcmp(obstacleType, "polyhedron")) {
      if (fscanf(fp, "%lf %lf", &muS, &muD) != 2) {
        logError("daReadObstacles");
        logPrintf("  couldn't read static & dynamic friction coefficients\n");
        logPrintf("  for obstacle %d\n", i);
        error = 1;
        break;
      }
      mp = readMPoly(fp);

    } else if (!strcmp(obstacleType, "elevationMap")) {
      if (fscanf(fp, "%lf %lf", &muS, &muD) != 2) {
        logError("daReadObstacles");
        logPrintf("  couldn't read static & dynamic friction coefficients\n");
        logPrintf("  for obstacle %d\n", i);
        error = 1;
        break;
      }
      if (fscanf(fp, "%d %d", &nx, &ny) != 2) {
        logError("daReadObstacles");
        logPrintf("  couldn't read nx and ny for elevationMap (obstacle %d)\n",
                  i);
        error = 1;
        break;
      }
      if (fscanf(fp, "%lf %lf", &xs, &ys) != 2) {
        logError("daReadObstacles");
        logPrintf("  couldn't read xs and ys for elevationMap (obstacle %d)\n",
                  i);
        error = 1;
        break;
      }
      if (fscanf(fp, "%lf %lf", &xo, &yo) != 2) {
        logError("daReadObstacles");
        logPrintf("  couldn't read xo and yo for elevationMap (obstacle %d)\n",
                  i);
        error = 1;
        break;
      }
      if (!(mp = daReadElevationMap(fp, nx, ny, xs, ys, xo, yo))) {
        logError("daReadObstacles");
        logPrintf("  daReadElevationMap failed for obstacle %d\n", i);
        error = 1;
        break;
      }
    } else {
      logError("daReadObstacles");
      logPrintf("  unknown obstacle type %s\n", obstacleType);
      error = 1;
      break;
    }
    if (mp) {
      obs = new daObsStruct(mp, muS, muD);
      if (!p) p = new std::vector<daObsStruct *>;
      p->push_back(obs);
    } else {
      logError("daReadObstacles");
      logPrintf("  failed to read obstacle %d of %d\n", i + 1, numMPolys);
      error = 1;
      break;
    }
  }

  return p;
}

std::vector<daObsStruct *> *daReadObstacles(const char *filename, int &error) {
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

  std::vector<daObsStruct *> *p = daReadObstacles(fp, error);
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

  std::vector<daObsStruct *> *obstacles = daReadObstacles(filename, error);

  if (error) {
    logError("daInitializeObstacles");
    logPrintf("  failed to read obstacles from file %s\n", filename);
    return 0;
  }

  dynoContactor *dc = daAddContactor(ds);

  if (obstacles && isize(*obstacles)) {
    for (i = 0; i < isize(*obstacles); i++) {
      daObsStruct *o = (*obstacles)[i];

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

    for (i = 0; i < isize(*obstacles); i++) {
      daObsStruct *o = (*obstacles)[i];
      delete o->mp;
      delete o;
    }
  }

  if (obstacles) delete obstacles;

  return dc;
}

mpoly *daReadElevationMap(FILE *fp, int nx, int ny, double xs, double ys,
                          double xo, double yo, float *color,
                          int averageNormals) {
  int xi, yi, i;
  mpoly *p = new mpoly;
  int error = 0;
  float defaultTerrainColor[3] = {0.7, 0.5, 0.2};

  p->density = 1;
  p->npts = nx * ny;
  p->nfaces = (nx - 1) * (ny - 1) * 2;

  p->pts = new triple[p->npts];
  p->faces = new polyhedronFace[p->nfaces];

  // read the points
  i = 0;
  for (yi = 0; yi < ny && !error; yi++) {
    for (xi = 0; xi < nx && !error; xi++, i++) {
      if (fscanf(fp, "%lf", &p->pts[i](2)) != 1) {
        logError("readElevationMap");
        logPrintf("couldn't read point %d, %d\n", xi, yi);
        error = 1;
      }
      p->pts[i](0) = xi * xs + xo;
      p->pts[i](1) = yi * ys + yo;
    }
  }

  if (error) {
    delete p;
    return NULL;
  }

  // create the faces
  i = 0;
  for (yi = 0; yi < ny - 1; yi++) {
    for (xi = 0; xi < nx - 1; xi++, i += 2) {
      polyhedronFace *face = &(p->faces[i]);
      face->npts = 3;
      face->indices = new int[3];
      face->indices[0] = yi * nx + xi;
      face->indices[1] = yi * nx + xi + 1;
      face->indices[2] = (yi + 1) * nx + xi;

      face = &(p->faces[i + 1]);
      face->npts = 3;
      face->indices = new int[3];
      face->indices[0] = (yi + 1) * nx + xi;
      face->indices[1] = yi * nx + xi + 1;
      face->indices[2] = (yi + 1) * nx + xi + 1;
    }
  }

  if (color)
    p->setColor(color);
  else
    p->setColor(defaultTerrainColor);
  p->process();

  return p;
}

static void writeTriple(FILE *fp, const char *label, const triple &t) {
  fprintf(fp, " %s %.10g %.10g %.10g", label, t(0), t(1), t(2));
}

void daWriteState(const dynamicSystem *ds, FILE *fp) {
  fprintf(fp, "time %.10g mechs %d\n", ds->currentTime(), ds->numMechs());
  for (int i = 0; i < ds->numMechs(); i++) {
    const mechanism *m = ds->getMech(i);
    fprintf(fp, "mech %d dofs %d links %d joints %d\n", i, m->numDOFs,
            m->numLinks(), m->numJoints());
    for (int j = 0; j < m->numLinks(); j++) {
      const link *l = m->getLink(j);
      fprintf(fp, "link %d mass %.10g", j, l->mass);
      writeTriple(fp, "x", l->x);
      // A rotation has two quaternions, so write what they do to the axes.
      writeTriple(fp, "X", l->Q * triple(1, 0, 0) * ~l->Q);
      writeTriple(fp, "Y", l->Q * triple(0, 1, 0) * ~l->Q);
      writeTriple(fp, "v", l->v);
      writeTriple(fp, "omega", l->omega);
      fprintf(fp, "\n");
    }
    for (int j = 0; j < m->numJoints(); j++) {
      const joint *jt = m->getJoint(j);
      fprintf(fp, "joint %d", j);
      for (int k = 0; k < jt->dim(); k++) {
        fprintf(fp, " pos %.10g vel %.10g", jt->pos(k), jt->vel(k));
      }
      if (m->recordLinkForces) {
        writeTriple(fp, "fc", jt->fc);
        writeTriple(fp, "nc", jt->nc);
      }
      fprintf(fp, "\n");
    }
  }
}
