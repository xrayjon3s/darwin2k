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

#ifndef INCobstacles_h
#define INCobstacles_h

#ifdef D2K_INTERNAL
# include <mathClasses.h>
# include <mechanism.h>
#else
# include <darwin2k/mathClasses.h>
# include <darwin2k/mechanism.h>
#endif

class synObject;
class mpoly;

class planarObstacle : public synObject {
public:

  MAKE_COVER_FUNCTIONS(planarObstacle);
  DECLARE_PARENT_CLASS(synObject);

  int id;
  int np;
  double h;
  triple pts[10];
};

class obstacle3 : public synObject {
public:
  int id;

  MAKE_ABSTRACT_COVER_FUNCTIONS(obstacle3);
  DECLARE_PARENT_CLASS(synObject);

  virtual int isInside(const triple &pt) = 0;
  virtual int initFromFile(FILE *fp) = 0;
};

class sphereObstacle : public obstacle3 {
public:
  triple c;
  double r;

  MAKE_COVER_FUNCTIONS(sphereObstacle);
  DECLARE_PARENT_CLASS(obstacle3);

  sphereObstacle(void) { c = triple(0, 0, 0); r = 1.0; }
  sphereObstacle(const triple &C, double R) {
    c = C; r = R;
  }

  virtual int isInside(const triple &pt) {
    return (abs(pt-c) <= r);
  }

  virtual int initFromFile(FILE *fp);
};

class halfspace {
public:
  triple n;
  double d;

  int isInside(const triple &pt) {
    return (((pt*n) - d) <= 0);
  }
};

//
// NOTE: only represents convex polyhedra (really, just intersections of
//       halfspaces; the polyhedron can be open)
//
class polyhedronObstacle : public obstacle3 {
public:
  mpoly *p;
  halfspace *hs;
  int freePoly;

  MAKE_COVER_FUNCTIONS(polyhedronObstacle);
  DECLARE_PARENT_CLASS(obstacle3);

  polyhedronObstacle(void) { p = NULL; hs = NULL; }
  polyhedronObstacle(mpoly *Poly, int FreePoly);
  ~polyhedronObstacle(void);

  inline virtual int isInside(const triple &pt);
  void computeHalfspaces(void);
  virtual int initFromFile(FILE *fp);
};

#endif /* INCobstacles_h */
