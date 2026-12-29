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
//   $Id: motionPlanner.h,v 1.6 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: motionPlanner.h,v $
//   Revision 1.6  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCplan_h
#define INCplan_h

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#else
#include <darwin2k/d2kComponent.h>
#endif

class BodySystem;
class RigidBody;
class Polyhedron;
class matrix;
class mechanism;
class vector;
class triple;
class quaternion;
class configuration;
class ptrList;
class baseModule;
class searchNode;
class endPointRec;
class planarObstacle;
class obstacle3;
class payload;
class paramParser;

typedef void stateRestoreFunc(void *);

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

class wspNode {
 public:
  int x, y;
  wspNode *next;
};

class motionPlanner : public d2kComponent {
 public:
  baseModule *base;      // base module of cfg (used for convenience)
  int dim;               // dimensionality of map
  plannerCell *cellArr;  // map storage
  int **wspArr;          // workspace potential field storage
  int *mapBits;          // int [dim]; # bits of size of each map dimension
  int *mapSize;          // int [dim]; # cells in each map dimension
  double *scale;         // scale converting btw coordinate and index
  double *min;           // min coord for each dimension
  double *startState, *goalState;
  ptrList *obstacles;      // list of obstacles
  ptrList *cmds;           // list of possible commands
  double size;             // cartesian size of map
  triple center;           // center of cartesian map
  double res, angleRes;    // resolution of map
  double pwt;              // weight for potential
  double nmwt;             // weight for # maneuvers
  triple *goalControlPts;  // world locations of control points of goal
  int numWsp;              // # of entries in wspArr

  MAKE_COVER_FUNCTIONS(motionPlanner);
  DECLARE_PARENT_CLASS(d2kComponent);

  motionPlanner(void);
  ~motionPlanner(void);

  void allocateMaps(void);
  void freeMaps(void);

  ////////////////////////////////////////
  // inherited from d2kComponent
  ////////////////////////////////////////
  virtual int init(ptrList *Cfgs);
  virtual int cleanup(void);
  virtual int readParams(paramParser *p);

  //, const triple &mapCenter, double Size,
  // double resolution, double angularResolution);

  ////////////////////////////////////////
  // functions added by motionPlanner
  ////////////////////////////////////////
  inline plannerCell *getCell(int *coord);
  inline int stateToCoord(double *state, int *coord);
  inline int stateToWsCoord(double *state, int *coord);
  inline int *getWsCell(int *coord, int whichPt);
  inline int *getWsCell(int x, int y, int whichPt);
  int checkIntersections(void);
  double computePotential(void);
  inline void computeCost(searchNode *n);

  void writeMaps(int fileIndex);
  void floodFill(int x, int y, int whichMap);
  wspNode *drawObstacles(int whichMap, int fill);
  wspNode **computeSkeletonPotential(int whichMap);
  void expandSkeleton(int whichMap, wspNode **expList);
  int connectGoalToSkeleton(int whichMap);
  void computeVoronoiDiagram(void);
  int computeWorkspacePotentials(void);
  ptrList *planPath(double *start, double *goal);
};

/*
vector computeK(BodySystem *bs, mechanism *mech, double dt, int nsteps,
                vector &forces, RigidBody *rb, triple bp,
                vector &arest, vector &vo,
                vector &jointArest, vector &jointVo, vector &jointInvMass,
                int joint);
vector computeForces(BodySystem *bs, mechanism *mech, double dt, int nsteps,
                     double defaultForce, double minForce, double maxForce,
                     RigidBody *rb, triple bp,
                     vector &v, matrix **K, vector &jointArest,
                     stateRestoreFunc *restoreFunc,
                     void *restoreData = NULL,
                     vector *fixedForces = 0, int *useFixedForces = 0);

// jacobian-based stuff
void getJointState(mechanism *mech,
                   vector &vold, vector &arest, vector &c,
                   double prevDt, double minForce);
double computeC(BodySystem *bs, mechanism *mech, double dt,
                int nsteps, double force,
                vector &arest, vector &vo,
                int joint);
vector computeForcesJacobian(BodySystem *bs, mechanism *mech, double dt,
                             int nsteps, double defaultForce,
                             double minForce, double maxForce,
                             vector &vd, vector &vold, vector &arest,
                             vector &c,
                             matrix *jacobian,
                             stateRestoreFunc *restoreFunc,
                             void *restoreData = NULL);

                     */
// trajectory generation
triple findAccelerationVector(double mag, triple dir, triple v);
triple computeOmega(quaternion q0, quaternion q1, double dt);
vector computePotentialAcc(triple &goalPt, triple &currentPt, triple &vel,
                           quaternion &currentQ, quaternion &goalQ,
                           triple &omega, double ks, double kd, double qks,
                           double qkd, double maxV, double maxOmega, double dt);

vector computeSRIJointDiffs(matrix *J, vector &dx, double &lastOmega, double mu,
                            double lambda0, int &singular, int &hasNullspace,
                            matrix *nullSpace);

//////////////////////////////////////////////////////////////////////
//
// pfield.cxx
//
//////////////////////////////////////////////////////////////////////

inline int computeNeighborIndex(int dx, int dy, int dz);
inline void computeNeighborDiff(int index, int &dx, int &dy, int &dz);
void computePotential(pfield3 *f, ptrList *obs);
void writeGradientField(pfield3 *f, pfield3 *g, int lowThresh, int highThresh,
                        const char *fname);
pfield3 *computeGradient(pfield3 *f);
triple computeGradient(pfield3 *f, triple &pt);

#endif /* INCplan_h */
