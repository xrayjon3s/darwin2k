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
//   $Id: motionPlanner.cxx,v 1.8 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: motionPlanner.cxx,v $
//   Revision 1.8  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <dyno.h>
#include <configuration.h>
#include <motionPlanner.h>
#include <obstacles.h>
#include <paramParser.h>
#include "splayTree.h"

DEFINE_CLASS_ID(motionPlanner);

inline int motionPlanner::stateToCoord(double *state, int *coord) {
  for (int i = 0; i < dim; i++) {
    coord[i] = (int)((state[i] - min[i]) * scale[i]);
    if (coord[i] < 0 || coord[i] >= mapSize[i]) {
      if ((i < 2) || (dim == 6 && i == 2)) return 0;
      coord[i] &= mapSize[i] - 1;
    }
  }
  return 1;
}

inline plannerCell *motionPlanner::getCell(int *coord) {
  int addr = coord[0];
  for (int i = 1; i < dim; i++) {
    addr <<= mapBits[i];
    addr += coord[i];
  }
  return &cellArr[addr];
}

inline int motionPlanner::stateToWsCoord(double *state, int *coord) {
  int temp = base->isPlanar() ? 2 : 3;
  for (int i = 0; i < temp; i++) {
    coord[i] = (int)((state[i] - min[i]) * scale[i]);
    if (coord[i] < 0 || coord[i] >= mapSize[i]) return 0;
  }
  return 1;
}

inline int *motionPlanner::getWsCell(int *coord, int whichPt) {
  int temp = base->isPlanar() ? 2 : 3;
  int addr = coord[0];
  for (int i = 1; i < temp; i++) {
    addr <<= mapBits[i];
    addr += coord[i];
  }
  return &wspArr[whichPt][addr];
}

inline int *motionPlanner::getWsCell(int x, int y, int whichPt) {
  if (x >= 0 && x < mapSize[0] && y >= 0 && y < mapSize[1]) {
    return &wspArr[whichPt][(x << mapBits[1]) + y];
  }

  return NULL;
}

motionPlanner::motionPlanner(void) {
  cfg = NULL;

  center = triple(10.0, 10.0, 10.0);
  size = 12.0;
  res = 0.25;
  angleRes = 12.0 * M_PI / 180.0;

  nmwt = pwt = 1;
  cmds = NULL;
  obstacles = new ptrList();
}

motionPlanner::~motionPlanner(void) {
  for (int i = 0; i < obstacles->n; i++) {
    delete (planarObstacle *)(obstacles->list[i]);
  }
  delete obstacles;
}

int motionPlanner::cleanup(void) {
  freeMaps();

  return 1;
}

int motionPlanner::init(ptrList *cfgs) {
  d2kComponent::init(cfgs);

  base = cfg->getBase();
  if (!base) {
    fprintf(stderr, "No base module.\n");
    exit(-1);
  }
  allocateMaps();

  return 1;
}

int motionPlanner::readParams(paramParser *p) {
  int i, j;
  const char *obstacleFilename;
  double centerX, centerY, centerZ;

  p->GET_DOUBLE(centerX);
  p->GET_DOUBLE(centerY);
  p->GET_DOUBLE(centerZ);
  center = triple(centerX, centerY, centerZ);

  p->GET_DOUBLE(size);
  p->getDouble("resolution", res);
  p->getDouble("angularResolution", angleRes);

  if (!p->GET_STRING(obstacleFilename)) {
    printf("Couldn't read planner obstacle filename from file %s\n",
           obstacleFilename);
    return 0;
  }

  printf("using obstacle file %s\n", obstacleFilename);
  FILE *fp = fopen(obstacleFilename, "r");
  int numObs = 0;

  if (fp) {
    if (fscanf(fp, "%d", &numObs) != 1) {
      printf("Couldn't read number of obstacles from file %s\n",
             obstacleFilename);
      return 0;
    }

    for (i = 0; i < numObs; i++) {
      planarObstacle *obs = new planarObstacle;
      obstacles->addPtr(obs);

      fscanf(fp, "%d %lf\n", &obs->np, &obs->h);

      for (j = 0; j < obs->np; j++) {
        if (fscanf(fp, "%lf %lf %lf", &obs->pts[j](0), &obs->pts[j](1),
                   &obs->pts[j](2)) != 3) {
          printf("Couldn't read obstacle %d from file %s\n", i,
                 obstacleFilename);
          return 0;
        }
      }
    }
  } else {
    printf("Couldn't open obstacle file %s\n", obstacleFilename);
    return 0;
  }

  return 1;
}

void motionPlanner::allocateMaps(void) {
  int cartesianSize, angularSize, i;
  double desiredSize;

  //
  // allocate map size array
  //
  if (((baseModule *)(cfg->base))->isPlanar())
    dim = 3;
  else
    dim = 6;
  mapSize = new int[dim];
  mapBits = new int[dim];
  scale = new double[dim];
  min = new double[dim];

  //
  // compute desired and actual translational map size - max = 512
  //
  desiredSize = size / res;

  // grow cartesianSize by powers of 2 til it's bigger than desiredSize
  for (i = 0, cartesianSize = 1; i < 9 && cartesianSize < desiredSize;
       i++, cartesianSize <<= 1)
    ;

  printf("Desired size: %d  actual: %d\n", (int)(desiredSize), cartesianSize);
  if (dim == 3) {
    mapBits[0] = mapBits[1] = i;
    mapSize[0] = mapSize[1] = cartesianSize;
    scale[0] = scale[1] = cartesianSize / size;
    for (i = 0; i < 2; i++) {
      min[i] = center(i) - size / 2.0;
    }
  } else {
    mapBits[0] = mapBits[1] = mapBits[2] = i;
    mapSize[0] = mapSize[1] = mapSize[2] = cartesianSize;
    scale[0] = scale[1] = scale[2] = cartesianSize / size;
    for (i = 0; i < 3; i++) {
      min[i] = center(i) - size / 2.0;
    }
  }
  res = size / cartesianSize;

  //
  // compute desired and actual rotational map size - max = 256
  //
  desiredSize = 2.0 * M_PI / angleRes;

  // grow angularSize by powers of 2 til it's bigger than desiredSize
  for (i = 0, angularSize = 1; i < 8 && angularSize < desiredSize;
       i++, angularSize <<= 1)
    ;

  if (dim == 3) {
    mapBits[2] = i;
    mapSize[2] = angularSize;
    scale[2] = angularSize / (2.0 * M_PI);
    min[2] = 0;
  } else {
    mapBits[3] = mapBits[4] = mapBits[5] = i;
    mapSize[3] = mapSize[4] = mapSize[5] = angularSize;
    scale[3] = scale[4] = scale[5] = angularSize / (2.0 * M_PI);
    min[3] = min[4] = min[5] = 0;
  }
  angleRes = 2.0 * M_PI / angularSize;

  printf("Desired angle size: %d  actual: %d\n", (int)(desiredSize),
         angularSize);

  int memSize = 1;
  for (i = 0; i < dim; i++) {
    memSize *= mapSize[i];
  }

  for (i = 0; i < dim; i++) {
    printf("[%d] bits = %d  size = %d  scale = %.3f  min = %.3f\n", i,
           mapBits[i], mapSize[i], scale[i], min[i]);
  }
  printf("Memory size: %d\n", memSize);

  cellArr = new plannerCell[memSize];
  bzero(cellArr, memSize * sizeof(plannerCell));

  cmds = new ptrList;

  goalControlPts = new triple[isize(base->controlPts)];

  numWsp = isize(base->controlPts) < 2 ? 3 : isize(base->controlPts) + 1;
  wspArr = new int *[isize(base->controlPts) + 1];

  for (i = 0; i < numWsp; i++) {
    if (base->isPlanar()) {
      wspArr[i] = new int[mapSize[0] * mapSize[1]];
    } else {
      wspArr[i] = new int[mapSize[0] * mapSize[1] * mapSize[2]];
    }
  }
}

void motionPlanner::freeMaps(void) {
  delete[] cellArr;
  delete[] mapBits;
  delete[] mapSize;
  delete[] scale;
  delete[] min;

  for (int i = 0; i < numWsp; i++) {
    delete[] wspArr[i];
  }
  delete[] wspArr;

  delete goalControlPts;
  delete cmds;
}

int isInside(triple &p, int nv, triple *pts) {
  int i;
  double t1, t2, sum;

  t1 = atan2(pts[0](1) - p(1), pts[0](0) - p(0)) * 180.0 / M_PI;
  sum = 0;
  for (i = 1; i <= nv; i++) {
    if (i < nv) {
      t2 = atan2(pts[i](1) - p(1), pts[i](0) - p(0)) * 180.0 / M_PI;
    } else {
      t2 = atan2(pts[0](1) - p(1), pts[0](0) - p(0)) * 180.0 / M_PI;
    }
    if (t1 - t2 > 180.0) {
      sum += t1 - t2 - 360.0;
    } else if (t1 - t2 < -180.0) {
      sum += t1 - t2 + 360.0;
    } else {
      sum += t1 - t2;
    }
    t1 = t2;
  }
  if (abs(sum) < 0.05) {
    return 0;
  }

  return 1;
}

int motionPlanner::checkIntersections(void) {
  int i, j;
  planarObstacle *ob;
  static triple *basePts = NULL;
  static int numBasePts = -1;

  base->computeBoundingPoints();

  if (numBasePts != isize(base->boundingPts)) {
    if (basePts) delete basePts;
    basePts = new triple[isize(base->boundingPts)];
    numBasePts = isize(base->boundingPts);
  }
  for (i = 0; i < isize(base->boundingPts); i++) {
    basePts[i] = base->boundingPts[i].xworld;
  }

  for (i = 0; i < obstacles->n; i++) {
    ob = (planarObstacle *)(obstacles->list[i]);

    // check to see if base pts are inside obstacle
    for (j = 0; j < isize(base->boundingPts); j++) {
      if (isInside(basePts[j], ob->np, ob->pts)) {
        return 1;
      }
    }

    // check to see if obstacle pts are inside base
    for (j = 0; j < ob->np; j++) {
      if (isInside(ob->pts[j], isize(base->boundingPts), basePts)) {
        return 1;
      }
    }
  }

  return 0;
}

void motionPlanner::floodFill(int x, int y, int whichMap) {
  int dx, dy;
  int *cell;

  for (dx = -1; dx <= 1; dx++) {
    for (dy = -1; dy <= 1; dy++) {
      if (!dx && !dy || dx && dy) continue;
      if ((cell = getWsCell(x + dx, y + dy, whichMap)) && *cell != 1) {
        *cell = 1;
        floodFill(x + dx, y + dy, whichMap);
      }
    }
  }
}

wspNode *motionPlanner::drawObstacles(int whichMap, int fill) {
  int coord[2];
  double x[2];

  wspNode *head = NULL;

  int i;
  for (i = 0; i < obstacles->n; i++) {
    planarObstacle *o = (planarObstacle *)(obstacles->list[i]);

    triple fillPt(0, 0, 0);

    for (int j = 0; j < o->np; j++) {
      triple pt1 = o->pts[j];
      triple pt2 = o->pts[(j + 1) % o->np];

      double dx = pt2(0) - pt1(0);
      double dy = pt2(1) - pt1(1);
      double d;

      fillPt += pt1;

      if (fabs(dx) > fabs(dy)) {
        if (dx < 0) {
          triple temp = pt1;
          pt1 = pt2;
          pt2 = temp;
          dx = -dx;
          dy = -dy;
        }
        d = res * dy / dx;

        for (x[0] = pt1(0), x[1] = pt1(1); x[0] <= pt2(0);
             x[0] += res, x[1] += d) {
          if (stateToWsCoord(x, coord)) {
            wspNode *n = new wspNode;
            n->x = coord[0];
            n->y = coord[1];
            n->next = head;
            *getWsCell(n->x, n->y, whichMap) = 1;
            if (whichMap == 0) {
              *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
            }
            head = n;
          }
        }
      } else {
        if (dy < 0) {
          triple temp = pt1;
          pt1 = pt2;
          pt2 = temp;
          dx = -dx;
          dy = -dy;
        }
        d = res * dx / dy;

        for (x[0] = pt1(0), x[1] = pt1(1); x[1] <= pt2(1);
             x[0] += d, x[1] += res) {
          if (stateToWsCoord(x, coord)) {
            wspNode *n = new wspNode;
            n->x = coord[0];
            n->y = coord[1];
            n->next = head;
            *getWsCell(n->x, n->y, whichMap) = 1;
            if (whichMap == 0) {
              *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
            }
            head = n;
          }
        }
      }
    }

    if (fill) {
      fillPt /= o->np;
      x[0] = fillPt(0);
      x[1] = fillPt(1);

      if (stateToWsCoord(x, coord)) {
        floodFill(coord[0], coord[1], whichMap);
      }
    }
  }

  for (i = 0; i < mapSize[0]; i++) {
    wspNode *n = new wspNode;
    n->x = i;
    n->y = 0;
    n->next = head;
    *getWsCell(n->x, n->y, whichMap) = 1;
    if (whichMap == 0) {
      *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
    }
    head = n;
  }
  for (i = 0; i < mapSize[0]; i++) {
    wspNode *n = new wspNode;
    n->x = i;
    n->y = mapSize[1] - 1;
    n->next = head;
    *getWsCell(n->x, n->y, whichMap) = 1;
    if (whichMap == 0) {
      *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
    }
    head = n;
  }
  for (i = 0; i < mapSize[1]; i++) {
    wspNode *n = new wspNode;
    n->x = 0;
    n->y = i;
    n->next = head;
    *getWsCell(n->x, n->y, whichMap) = 1;
    if (whichMap == 0) {
      *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
    }
    head = n;
  }
  for (i = 0; i < mapSize[1]; i++) {
    wspNode *n = new wspNode;
    n->x = mapSize[0] - 1;
    n->y = i;
    n->next = head;
    *getWsCell(n->x, n->y, whichMap) = 1;
    if (whichMap == 0) {
      *getWsCell(n->x, n->y, 2) = n->x * mapSize[1] + n->y;
    }
    head = n;
  }

  return head;
}

void motionPlanner::writeMaps(int fileIndex) {
  char str[200];
  int x, y;

  sprintf(str, "voronoi%d.m", fileIndex);

  FILE *fp = fopen(str, "w");
  if (fp) {
    fprintf(fp, "vor = [");
    for (y = 0; y < mapSize[1]; y++) {
      for (x = 0; x < mapSize[0]; x++) {
        fprintf(fp, "%d ", *getWsCell(x, y, fileIndex));
      }
      if (y != mapSize[1] - 1) fprintf(fp, ",\n");
    }
    fprintf(fp, "];\n");
    /*
    fprintf(fp, "pot = [");
    for (y = 0; y < mapSize[1]; y++) {
      for (x = 0; x < mapSize[0]; x++) {
        fprintf(fp, "%d ", *getWsCell(x, y, 0));
      }
      if (y != mapSize[1]-1) fprintf(fp, ",\n");
    }
    fprintf(fp, "];\n");
    fprintf(fp, "image(pot);\n");
    fprintf(fp, "figure;\n");
    */
    fprintf(fp, "image(vor);\n");
    fclose(fp);
    printf("wrote file %s\n", str);
    fflush(stdout);
  } else {
    printf("Couldn't open file %s\n", str);
  }
}

int computeDistFromKey(int key1, int key2, int size) {
  int x1 = key1 / size;
  int y1 = key1 % size;

  int x2 = key2 / size;
  int y2 = key2 % size;
  x2 -= x1;
  y2 -= y1;
  return (int)(sqrt(x2 * x2 + y2 * y2));
}

void motionPlanner::computeVoronoiDiagram(void) {
  wspNode **expList = new wspNode *[mapSize[0]];
  int x, y;

  for (int i = 0; i < numWsp; i++) {
    bzero(wspArr[i], mapSize[0] * mapSize[1] * sizeof(int));
  }
  bzero(expList, mapSize[0] * sizeof(wspNode *));

  expList[0] = drawObstacles(0, 0);

  for (int j = 0; j < mapSize[0]; j++) {
    if (!expList[j]) break;
    wspNode *n;
    while ((n = expList[j])) {
      expList[j] = n->next;
      int cost = *getWsCell(n->x, n->y, 0);

      for (x = -1; x <= 1; x++) {
        for (y = -1; y <= 1; y++) {
          int *cell;
          if (x != 0 && y != 0) continue;
          if ((cell = getWsCell(n->x + x, n->y + y, 0))) {
            if (*cell == 0) {
              *cell = cost + 1;
              wspNode *n2 = new wspNode;
              n2->x = n->x + x;
              n2->y = n->y + y;
              n2->next = expList[cost];
              *getWsCell(n2->x, n2->y, 0) = cost + 1;
              *getWsCell(n2->x, n2->y, 2) = *getWsCell(n->x, n->y, 2);
              expList[cost] = n2;
            } else if (*cell == cost + 1 || (*cell == cost && cost > 1)) {
              // found a point on the skeleton
              if (computeDistFromKey(*getWsCell(n->x, n->y, 2),
                                     *getWsCell(n->x + x, n->y + y, 2),
                                     mapSize[1]) > 5) {
                if (*getWsCell(n->x, n->y, 1) == 0) {
                  *getWsCell(n->x + x, n->y + y, 1) = -1;
                }
              }
            }
          }
        }
      }
      delete n;
    }
  }

  delete[] expList;
}

int motionPlanner::connectGoalToSkeleton(int whichMap) {
  int x, y, dx, dy, mx, my, max;
  double temp;
  int *cell;
  int coord[2];
  double state[2];
  double cost;

  state[0] = goalControlPts[whichMap - 1](0);
  state[1] = goalControlPts[whichMap - 1](1);
  if (!stateToWsCoord(state, coord)) {
    printf("bad coord: %d %d\n", coord[0], coord[1]);
    fflush(stdout);
    return 0;
  }

  x = coord[0];
  y = coord[1];

  while (*getWsCell(x, y, whichMap) == 0) {
    *getWsCell(x, y, whichMap) = -1;
    max = -1;
    cost = *getWsCell(x, y, 0);
    for (dx = -1; dx <= 1; dx++) {
      for (dy = -1; dy <= 1; dy++) {
        if (dx == 0 && dy == 0) continue;
        cell = getWsCell(x + dx, y + dy, 0);
        if (!cell) continue;
        temp = (*cell - cost + 0.001) / sqrt(dx * dx + dy * dy);
        if (temp > max) {
          max = (int)temp;
          mx = dx;
          my = dy;
        }
      }
    }
    x += mx;
    y += my;
  }

  return 1;
}

wspNode **motionPlanner::computeSkeletonPotential(int whichMap) {
  int dx, dy;
  int coord[2];
  double state[2];
  int cost;
  wspNode *head, *tail, *n;
  int *cell;
  wspNode **expList = new wspNode *[mapSize[0] * 2];

  bzero(expList, mapSize[0] * sizeof(wspNode *) * 2);

  state[0] = goalControlPts[whichMap - 1](0);
  state[1] = goalControlPts[whichMap - 1](1);
  stateToWsCoord(state, coord);

  *getWsCell(coord[0], coord[1], whichMap) = 0;
  head = new wspNode;
  head->x = coord[0];
  head->y = coord[1];
  head->next = NULL;
  tail = head;

  while (head) {
    cost = *getWsCell(head->x, head->y, whichMap);
    for (dx = -1; dx <= 1; dx++) {
      for (dy = -1; dy <= 1; dy++) {
        if (dx == 0 && dy == 0) continue;
        cell = getWsCell(head->x + dx, head->y + dy, whichMap);
        if (!cell) continue;
        if (*cell == -1) {
          // found unlabelled neighbor in skeleton
          *cell = cost + 1;
          n = new wspNode;
          n->x = head->x + dx;
          n->y = head->y + dy;
          n->next = NULL;
          tail->next = n;
          tail = n;

          // enter cell into expansion list
          n = new wspNode(*n);
          n->next = expList[cost + 1];
          expList[cost + 1] = n;
        }
      }
    }
    n = head->next;
    delete head;
    head = n;
  }

  return expList;
}

void motionPlanner::expandSkeleton(int whichMap, wspNode **expList1) {
  int dx, dy, gx, gy;
  int coord[2];
  double state[2];
  int cost;
  wspNode *head, *n;
  int *cell;
  int whichList = 0;
  wspNode **currentList;
  wspNode **nextList;
  int changed = 0;
  int start;

  state[0] = goalControlPts[whichMap - 1](0);
  state[1] = goalControlPts[whichMap - 1](1);
  stateToWsCoord(state, coord);

  wspNode **expList2 = new wspNode *[mapSize[0] * 2];
  bzero(expList2, mapSize[0] * sizeof(wspNode *) * 2);

  // set goal cell potential to -1 for now to distinguish it from unset
  // cells
  gx = coord[0];
  gy = coord[1];
  *getWsCell(gx, gy, whichMap) = -1;

  currentList = expList1;
  nextList = expList2;

  for (start = 0, changed = 1; changed; start++) {
    changed = 0;
    for (int i = 0; i < mapSize[0] * 2; i++) {
      while ((head = currentList[i])) {
        cost = *getWsCell(head->x, head->y, whichMap);
        if (cost < 0) cost = 0;

        for (dx = -1; dx <= 1; dx++) {
          for (dy = -1; dy <= 1; dy++) {
            if (dx && dy || !dx && !dy) continue;
            cell = getWsCell(head->x + dx, head->y + dy, whichMap);
            if (cell && *cell == 0) {
              // found unlabeled neighbor
              *cell = cost + 1;
              n = new wspNode;
              n->x = head->x + dx;
              n->y = head->y + dy;
              n->next = nextList[cost + 1];
              nextList[cost + 1] = n;
              changed = 1;
            }
          }
        }
        currentList[i] = head->next;
        delete head;
      }
    }
    whichList = 1 - whichList;
    if (whichList == 0) {
      currentList = expList1;
      nextList = expList2;
    } else {
      currentList = expList2;
      nextList = expList1;
    }
  }
  *getWsCell(gx, gy, whichMap) = 0;

  // writeMaps(whichMap);

  delete expList1;
  delete expList2;
}

int motionPlanner::computeWorkspacePotentials(void) {
  computeVoronoiDiagram();

  // copy voronoi diagram to each workspace map
  int i;
  for (i = 2; i < numWsp; i++) {
    bcopy(wspArr[1], wspArr[i], mapSize[0] * mapSize[1] * sizeof(int));
  }

  for (i = 1; i < isize(base->controlPts) + 1; i++) {
    if (!connectGoalToSkeleton(i)) return 0;
    wspNode **expList = computeSkeletonPotential(i);
    expandSkeleton(i, expList);
  }

  return 1;
}

double motionPlanner::computePotential(void) {
  double potential = 0;
  triple dx;
  double min, max;
  double state[2];
  int coord[2];
  int *cell;

  base->computeControlPoints();

  min = 1e6;
  max = -1;
  if (obstacles->n > 0) {
    for (int i = 0; i < isize(base->controlPts); i++) {
      state[0] = base->controlPts[i].xworld(0);
      state[1] = base->controlPts[i].xworld(1);
      if (stateToWsCoord(state, coord) &&
          (cell = getWsCell(coord[0], coord[1], i + 1))) {
        if (*cell < min) min = *cell;
        if (*cell > max) max = *cell;
      }
    }
    return (min + 0.1 * max) * res;
  } else {
    for (int i = 0; i < isize(base->controlPts); i++) {
      dx = goalControlPts[i] - base->controlPts[i].xworld;
      potential += dx * dx;
    }
    potential /= isize(base->controlPts);
    return sqrt(potential);
  }
}

inline void motionPlanner::computeCost(searchNode *n) {
  n->cost = n->dist * pwt + n->nm * nmwt;
}

inline void floatStateToDouble(float *f, double *d, int dim) {
  d[0] = f[0];
  d[1] = f[1];
  d[2] = f[2];
  if (dim == 6) {
    d[3] = f[3];
    d[4] = f[4];
    d[5] = f[5];
  }
}

inline void doubleStateToFloat(double *d, float *f, int dim) {
  f[0] = d[0];
  f[1] = d[1];
  f[2] = d[2];
  if (dim == 6) {
    f[3] = d[3];
    f[4] = d[4];
    f[5] = d[5];
  }
}

ptrList *motionPlanner::planPath(double *start, double *goal) {
  goalState = goal;
  startState = start;
  double saveState[6];
  double state[6], tempState[6];
  int i, nm;
  int coord[6];
  double cmd[6];
  int foundGoal;
  searchNode *current, *next;
  splayTree *priQ = new splayTree;
  ptrList *pathCmds = NULL;
  plannerCell *cell;
  ptrList *closed = new ptrList;

  if (stateToCoord(start, coord)) {
    cell = getCell(coord);
    cell->flag = plannerCell::VISITED;
    printf("starting coords: %d %d %d\n", coord[0], coord[1], coord[2]);
  } else {
    fprintf(stderr, "Bad starting state.\n");
    return NULL;
  }

  if (stateToCoord(goal, coord)) {
    getCell(coord)->flag = plannerCell::GOAL;
    printf("goal coords: %d %d %d\n", coord[0], coord[1], coord[2]);
  } else {
    fprintf(stderr, "Bad goal state.\n");
    return NULL;
  }

  base->setCommandDistance(res, angleRes);

  // save state and compute goal control points
  base->getKinematicState(saveState);
  base->setKinematicState(goal);
  base->computeControlPoints();
  if (checkIntersections()) {
    fprintf(stderr, "Goal state has intersection with obstacle.\n");
    return NULL;
  }

  for (i = 0; i < isize(base->controlPts); i++) {
    goalControlPts[i] = base->controlPts[i].xworld;
    printf("goalControlPts[i] = %.3f %.3f %.3f\n", goalControlPts[i](0),
           goalControlPts[i](1), goalControlPts[i](2));
  }

  if (!computeWorkspacePotentials()) {
    return NULL;
  }

  bzero(cmd, 6 * sizeof(float));

  base->setKinematicState(start);
  current = new searchNode(computePotential(), 0, -1, NULL, cell, 0);
  doubleStateToFloat(start, current->state, dim);

  computeCost(current);
  priQ->insertItem(current->cost, current);

  if (base->isHolonomic()) {
    nmwt = 0.0;
    pwt = 1.0;
  }

  foundGoal = 0;
  while (!foundGoal && (current = priQ->popMin())) {
    if (!base->isHolonomic() &&
        (sqrt(current->dist) < base->maneuverRadius())) {
      pwt = 0.0;
    }
    closed->addPtr(current);
    for (i = 0; i < base->numCommands(); i++) {
      // printf("cmd: %d\n", i);
      base->getCommand(i, cmd);
      floatStateToDouble(current->state, tempState, dim);
      base->integrateCommand(cmd, tempState, state);
      if (stateToCoord(state, coord)) {
        cell = getCell(coord);
        if (cell->flag == plannerCell::OPEN ||
            (cell == current->cell && !current->sameCell)) {
          // printf("open\n");
          cell->flag = plannerCell::VISITED;
          base->setKinematicState(state);
          if (!checkIntersections()) {
            if (i != current->whichCmd)
              nm = current->nm + 1;
            else
              nm = current->nm;
            next = new searchNode(computePotential(), nm, i, current, cell,
                                  cell == current->cell ? 1 : 0);
            doubleStateToFloat(state, next->state, dim);
            computeCost(next);
            priQ->insertItem(next->cost, next);
          }
        } else if (cell->flag == plannerCell::VISITED) {
          // printf("visited\n");
          continue;
        } else {
          // plannerCell::GOAL
          next = new searchNode(computePotential(), 0, i, current, cell, 0);
          doubleStateToFloat(state, next->state, dim);
          foundGoal = 1;
          break;
        }
      } else {
        // printf("off map\n");
      }
    }
  }

  if (foundGoal) {
    pathCmds = new ptrList;
    current = next;

    while (current && current->prev) {
      pathCmds->addPtr((void *)current->whichCmd);
      current = current->prev;
    }
  }

  base->setKinematicState(saveState);
  base->cfg->updatePose();
  delete priQ;

  printf("closed: %d\n", closed->n);
  fflush(stdout);
  for (i = 0; i < closed->n; i++) {
    delete (searchNode *)(closed->list[i]);
  }
  delete closed;

  return pathCmds;
}
