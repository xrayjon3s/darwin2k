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

// Not built: a potential field in three dimensions. It needs obstacle3, which
// doesn't exist any more.
#ifndef INCpfield_h
#define INCpfield_h

class plannerCell {
 public:
  enum { OPEN = 0, VISITED = 1, GOAL = 2 };
  char flag;
};

typedef plannerCell pcell;

class pfield3 {
 public:
  int nc[3];
  double res;
  triple min;
  pcell *arr;

  pfield3(double Res, const triple &Min, int nx, int ny, int nz);
  ~pfield3(void);

  int isInside(int xi, int yi, int zi) {
    return (xi >= 0 && xi < nc[0] && yi >= 0 && yi < nc[1] && zi >= 0 &&
            zi < nc[2]);
  }

  pcell *cell(int xi, int yi, int zi) {
    return &arr[xi + nc[0] * (yi + nc[1] * zi)];
  }

  pcell *cellCK(int xi, int yi, int zi) {
    if (isInside(xi, yi, zi))
      return cell(xi, yi, zi);
    else
      return NULL;
  }

  pcell *cell(triple pt) {
    pt = (pt - min) / res;
    return cell(pt(0), pt(1), pt(2));
  }

  pcell *cellCK(triple pt) {
    pt = (pt - min) / res;
    return cellCK(pt(0), pt(1), pt(2));
  }

  double potentialCK(const triple &pt) {
    pcell *c = cellCK(pt);
    if (c) {
      double temp = c->flag * res;
      return 1.0 / (temp * temp);
    }
    return 0;
  }

  double potential(const triple &pt) {
    pcell *c = cell(pt);
    double temp = c->flag * res;
    return 1.0 / (temp * temp);
  }

  void write(const char *fname, int lowThresh, int highThresh);
};

inline int computeNeighborIndex(int dx, int dy, int dz);
inline void computeNeighborDiff(int index, int &dx, int &dy, int &dz);
void computePotential(pfield3 *f, ptrList *obs);
void writeGradientField(pfield3 *f, pfield3 *g, int lowThresh, int highThresh,
                        const char *fname);
pfield3 *computeGradient(pfield3 *f);
triple computeGradient(pfield3 *f, triple &pt);

#endif /* INCpfield_h */
