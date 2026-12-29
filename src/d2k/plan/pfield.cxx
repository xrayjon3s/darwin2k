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
//   $Id: pfield.cxx,v 1.6 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: pfield.cxx,v $
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <dyno.h>
#include <configuration.h>
#include <obstacles.h>
#include <motionPlanner.h>

// used by findObstacleCells()
const int diffs[8][3] = {{0, 0, 0},  {0, 0, -1},  {0, -1, 0},  {0, -1, -1},
                         {-1, 0, 0}, {-1, 0, -1}, {-1, -1, 0}, {-1, -1, -1}};

//////////////////////////////////////////////////////////////////////
//
// pfield3::pfield3(...) - sets fields, allocates memory.  no error checks
//
//////////////////////////////////////////////////////////////////////
pfield3::pfield3(double Res, const triple &Min, int nx, int ny, int nz) {
  res = Res;
  min = Min;

  nc[0] = nx;
  nc[1] = ny;
  nc[2] = nz;

  arr = new pcell[nx * ny * nz];
  bzero(arr, nx * ny * nz * sizeof(pcell));
}

//////////////////////////////////////////////////////////////////////
//
// pfield3::~pfield3(void) - frees memory allocated by constructor
//
//////////////////////////////////////////////////////////////////////
pfield3::~pfield3(void) { delete arr; }

//////////////////////////////////////////////////////////////////////
//
// void pfield3::write(const char *fname, int lowThresh, int highThresh)
//   writes an Inventor file containing all points with value >= lowThresh
//   and <= highThresh.
//
//////////////////////////////////////////////////////////////////////
void pfield3::write(const char *fname, int lowThresh, int highThresh) {
  int xi, yi, zi;
  triple pt;
  FILE *fp = fopen(fname, "w");

  if (fp) {
    printf("writing log file %s...", fname);
    fflush(stdout);
  } else {
    printf("couldn't open log file %s\n", fname);
    fflush(stdout);
    return;
  }

  /*
   * write header stuff
   */
  fprintf(fp, "#Inventor V2.0 ascii\n");
  fprintf(fp, "Separator {\n");
  fprintf(fp, "\tShapeHints {\n");
  fprintf(fp, "\t\tvertexOrdering COUNTERCLOCKWISE\n");
  fprintf(fp, "\t\tshapeType UNKNOWN_SHAPE_TYPE\n");
  fprintf(fp, "\t\tfaceType CONVEX\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tMaterialBinding {\n");
  fprintf(fp, "\t\tvalue OVERALL\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tDrawStyle {\n");
  fprintf(fp, "\t\tstyle POINTS\n");
  fprintf(fp, "\t\tpointSize 2\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tCoordinate3 {\n");
  fprintf(fp, "\t\tpoint [\n");

  pt(2) = min(2);
  for (zi = 0; zi < nc[2]; zi++, pt(2) += res) {
    pt(1) = min(1);
    for (yi = 0; yi < nc[1]; yi++, pt(1) += res) {
      pt(0) = min(0);
      for (xi = 0; xi < nc[0]; xi++, pt(0) += res) {
        pcell *p = cell(xi, yi, zi);
        if (p->flag >= lowThresh && p->flag <= highThresh) {
          fprintf(fp, "\t\t\t%.4f %.4f %.4f,\n", pt(0), pt(1), pt(2));
        }
      }
    }
  }
  fprintf(fp, "\t\t]\n");
  fprintf(fp, "\t}\n");
  fprintf(fp, "\tPointSet { }\n");
  fprintf(fp, "}\n");

  fclose(fp);

  printf("done.\n");
  fflush(stdout);
}

class expNode {
 public:
  pcell *c;
  int x, y, z;
  expNode *next;
};

//////////////////////////////////////////////////////////////////////
//
// void fillObstacleCells(pfield3 *f, ptrList *obs) - sets all cells
//   in f that are inside an obstacle in obs to 1.
//
//////////////////////////////////////////////////////////////////////
expNode *fillObstacleCells(pfield3 *f, ptrList *obs) {
  int xi, yi, zi;
  int i, j;
  triple pt;
  expNode *head;

  head = NULL;

  pt(2) = f->min(2);
  for (zi = 1; zi < f->nc[2]; zi++, pt(2) += f->res) {
    pt(1) = f->min(1);
    for (yi = 1; yi < f->nc[1]; yi++, pt(1) += f->res) {
      pt(0) = f->min(0);
      for (xi = 1; xi < f->nc[0]; xi++, pt(0) += f->res) {
        for (i = 0; i < obs->n; i++) {
          obstacle3 *o = (obstacle3 *)(obs->list[i]);

          if (o->isInside(pt)) {
            for (j = 0; j < 8; j++) {
              pcell *p = f->cellCK(xi + diffs[j][0], yi + diffs[j][1],
                                   zi + diffs[j][2]);
              if (p) {
                p->flag = 1;
                expNode *n = new expNode;
                n->c = p;
                n->x = xi + diffs[j][0];
                n->y = yi + diffs[j][1];
                n->z = zi + diffs[j][2];
                n->next = head;
                head = n;
              }
            }
          }
        }
      }
    }
  }

  return head;
}

//////////////////////////////////////////////////////////////////////
//
// void computePotential(pfield3 *f, ptrList *obs)
//
//////////////////////////////////////////////////////////////////////
void computePotential(pfield3 *f, ptrList *obs) {
  int dx, dy, dz;
  expNode *currentList, *nextList;
  expNode *n;

  currentList = fillObstacleCells(f, obs);
  nextList = NULL;

  while (currentList) {
    // printf("\n\n----------------------------------------\n");
    do {
      // get head of list
      n = currentList;
      currentList = currentList->next;

      // get cell corresponding to node
      pcell *p = f->cell(n->x, n->y, n->z);
      // printf("expanding: (%d %d %d) = %d\n", n->x, n->y, n->z, p->flag);

      // check all neighbors for an unvisited cell
      int z2 = n->z - 1;
      for (dz = -1; dz <= 1; dz++, z2++) {
        if (z2 < 0)
          continue;
        else if (z2 >= f->nc[2])
          break;

        int y2 = n->y - 1;
        for (dy = -1; dy <= 1; dy++, y2++) {
          if (y2 < 0)
            continue;
          else if (y2 >= f->nc[1])
            break;

          int x2 = n->x - 1;
          for (dx = -1; dx <= 1; dx++, x2++) {
            if (!dx && !dy && !dz) continue;

            if (x2 < 0)
              continue;
            else if (x2 >= f->nc[0])
              break;

            pcell *p2 = f->cell(x2, y2, z2);

            if (!p2->flag) {
              // cell has not been visited, so set its flag now
              p2->flag = p->flag + 1;

              // create a node for the cell and add it to the list
              expNode *n2 = new expNode;
              n2->c = p2;
              n2->x = x2;
              n2->y = y2;
              n2->z = z2;
              n2->next = nextList;
              nextList = n2;

              // printf("  adding: (%d %d %d) = %d\n",
              // n2->x, n2->y, n2->z, p2->flag);
            }
          }
        }
      }

      delete n;

    } while (currentList);

    currentList = nextList;
    nextList = NULL;
  }
}

inline int computeNeighborIndex(int dx, int dy, int dz) {
  // return (dx+1) + 3*(dy+1) + 9*(dz+1);
  return dx + 3 * dy + 9 * dz + 13;
}

void computeNeighborDiff(int index, int &dx, int &dy, int &dz) {
  dx = (index % 3) - 1;
  dy = ((index / 3) % 3) - 1;
  dz = (index / 9) - 1;
}

#if 0

triple computeGradient(pfield3 *f, triple &pt) {
  int x, y, z;
  int dx, dy, dz;
  int max;
  int flag;
  double distsqInv;

  x = (pt(0) - f->min(0))/f->res;
  y = (pt(1) - f->min(1))/f->res;
  z = (pt(2) - f->min(2))/f->res;

  pcell *p = f->cellCK(x, y, z);
  if (!p) return triple(0);

  max = -1;

  int z2 = z-1;
  for (dz = -1; dz <= 1; dz++, z2++) {
    if (z2 < 0) continue;
    else if (z2 >= f->nc[2]) break;
    double dzsq = dz*dz;
    
    int y2 = y-1;
    for (dy = -1; dy <= 1; dy++, y2++) {
      if (y2 < 0) continue;
      else if (y2 >= f->nc[1]) break;
      double dysq = dzsq+dy*dy;
      
      int x2 = x-1;
      distsqInv = 1.0/(dysq + 1.0);  /* 1.0/(dy*dy + dx*dx) */
      for (dx = -1; dx <= 1; dx++, x2++) {
	if (!dx && !dy && !dz) continue;
	if (x2 < 0) continue;
	else if (x2 >= f->nc[0]) break;

	pcell *p2 = f->cell(x2, y2, z2);

	/*double g = (p2->flag - p->flag) / (dx*dx+dysq);*/
	double g = (p2->flag - p->flag) * distsqInv;
	if (g > max) {
	  distsqInv = 1.0/(dx*dx + dysq);
	  flag = p2->flag;
	}
      }
    }
  }

  if (max <= 0) return 0;

  double temp = flag*f->res;
  double temp2 = p->flag*f->res;

  return 1.0/(temp2*temp2) - 1.0/(temp*temp);

}
#endif

pfield3 *computeGradient(pfield3 *f) {
  int xi, yi, zi;
  int dx, dy, dz;
  triple pt;
  double max;
  int which;

  pfield3 *grad = new pfield3(f->res, f->min, f->nc[0], f->nc[1], f->nc[2]);

  pt(2) = f->min(2);
  for (zi = 0; zi < f->nc[2]; zi++, pt(2) += f->res) {
    pt(1) = f->min(1);
    for (yi = 0; yi < f->nc[1]; yi++, pt(1) += f->res) {
      pt(0) = f->min(0);
      for (xi = 0; xi < f->nc[0]; xi++, pt(0) += f->res) {
        pcell *p = f->cell(xi, yi, zi);

        max = 0;
        which = computeNeighborIndex(0, 0, 0);

        int z2 = zi - 1;
        for (dz = -1; dz <= 1; dz++, z2++) {
          if (z2 < 0)
            continue;
          else if (z2 >= f->nc[2])
            break;
          int dzsq = dz * dz;

          int y2 = yi - 1;
          for (dy = -1; dy <= 1; dy++, y2++) {
            if (y2 < 0)
              continue;
            else if (y2 >= f->nc[1])
              break;
            int dysq = dzsq + dy * dy;

            int x2 = xi - 1;
            for (dx = -1; dx <= 1; dx++, x2++) {
              if (!dx && !dy && !dz) continue;
              if (x2 < 0)
                continue;
              else if (x2 >= f->nc[0])
                break;

              pcell *p2 = f->cell(x2, y2, z2);
              if (p2) {
                double g = (p2->flag - p->flag) / (double)(dx * dx + dysq);
                if (g > max) {
                  max = g;
                  which = computeNeighborIndex(dx, dy, dz);
                }
              }
            }
          }
        }

        pcell *gc = grad->cell(xi, yi, zi);
        gc->flag = which;
      }
    }
  }

  return grad;
}

void writeGradientField(pfield3 *f, pfield3 *g, int lowThresh, int highThresh,
                        const char *fname) {
  int xi, yi, zi;
  int dx, dy, dz;
  int i;
  triple pt, pt2;
  int numLines;
  FILE *fp = fopen(fname, "w");

  if (fp) {
    printf("writing log file %s...", fname);
    fflush(stdout);
  } else {
    printf("couldn't open log file %s\n", fname);
    fflush(stdout);
    return;
  }

  /*
   * write header stuff
   */
  fprintf(fp, "#Inventor V2.0 ascii\n");
  fprintf(fp, "Separator {\n");
  fprintf(fp, "\tShapeHints {\n");
  fprintf(fp, "\t\tvertexOrdering COUNTERCLOCKWISE\n");
  fprintf(fp, "\t\tshapeType UNKNOWN_SHAPE_TYPE\n");
  fprintf(fp, "\t\tfaceType CONVEX\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tMaterialBinding {\n");
  fprintf(fp, "\t\tvalue OVERALL\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tCoordinate3 {\n");
  fprintf(fp, "\t\tpoint [\n");

  numLines = 0;

  pt(2) = f->min(2);
  for (zi = 0; zi < f->nc[2]; zi++, pt(2) += f->res) {
    pt(1) = f->min(1);
    for (yi = 0; yi < f->nc[1]; yi++, pt(1) += f->res) {
      pt(0) = f->min(0);
      for (xi = 0; xi < f->nc[0]; xi++, pt(0) += f->res) {
        pcell *p = f->cell(xi, yi, zi);
        if (p->flag >= lowThresh && p->flag <= highThresh) {
          pcell *gc = g->cell(xi, yi, zi);
          fprintf(fp, "\t\t\t%.4f %.4f %.4f,\n", pt(0), pt(1), pt(2));

          computeNeighborDiff(gc->flag, dx, dy, dz);
          triple pt2(dx * f->res / 2, dy * f->res / 2, dz * f->res / 2);
          pt2 += pt;

          fprintf(fp, "\t\t\t%.4f %.4f %.4f,\n", pt2(0), pt2(1), pt2(2));
          numLines++;
        }
      }
    }
  }
  fprintf(fp, "\t\t]\n");
  fprintf(fp, "\t}\n");
  fprintf(fp, "\tLineSet { \n");
  fprintf(fp, "\tnumVertices [\n");
  for (i = 0; i < numLines - 1; i++) {
    fprintf(fp, "\t\t2, ");
  }
  fprintf(fp, "2 ]\n");
  fprintf(fp, "\t}\n");
  fprintf(fp, "}\n");

  fclose(fp);

  printf("done.\n");
  fflush(stdout);
}
