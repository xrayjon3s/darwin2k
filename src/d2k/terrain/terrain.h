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

#ifndef INCterrain_h
#define INCterrain_h

class contactConstraint;
class collisionDetector;
class contactPatch;
class cdPolyhedronObstacle;
class module;
class footModule;
class wheelModule;

extern int patchVerboseLevel;    // in patch.cxx
extern int patchWriteFiles;      // in patch.cxx
extern int patchBreakpoint;      // in patch.cxx
extern int patchAverageNormals;  // in patch.cxx

class terrainContact {
public:
  endPointRec *pt;
  link *l;
  triple xcontact;
  triple xlink;
  triple xworld;
  triple n;
  triple xdisp;
  int sliding;
  int isWheel;
  module *m;
  double depth, maxDepth;
  contactPatch *patch;
  void *otherData;

  terrainContact(void) { 
    sliding = 0; isWheel = 0; l = NULL; pt = NULL; patch = NULL; 
    otherData = NULL; m = NULL;
  }
  virtual ~terrainContact(void);
  wheelModule *wm(void) {
    return (wheelModule *)m;
  }
  footModule *fm(void) {
    return (footModule *)m;
  }
};

//////////////////////////////////////////////////////////////////////
// terrainModel - virtual base class for models of terrain
//   interactions: looks for a collisionDetector with label
//                 "intersector" in evaluator's evComponents
//////////////////////////////////////////////////////////////////////
class terrainModel : public evComponent {
public:
  collisionDetector *cd;
  ptrList contacts;
  ptrList pts;
  double tol;
  int checkViolations;

  MAKE_ABSTRACT_COVER_FUNCTIONS(terrainModel);
  DECLARE_PARENT_CLASS(evComponent);

  ////////////////////////////////////////
  // new functions for terrain
  ////////////////////////////////////////
  virtual int hasConstraints(void) = 0;
  virtual int hasForceModel(void) = 0;
  virtual int useEndPoints(void) = 0;
  virtual int numConstraints(void) { return 0; }

  virtual int getRange(triple &min, triple &max) = 0;
  virtual double getHeight(double x, double y) = 0;
  virtual triple getClosestPoint(const triple &pt) = 0;
  virtual triple getNormal(const triple &pt) = 0;

  virtual int computeContacts(void);
  virtual int updateConstraints(void) { return 1; }
  virtual int updateContactForces(void) { return 1; }
  virtual terrainContact *newContact(void) { return new terrainContact; }
  virtual int makeContact(terrainContact *c) { return 1; }
  virtual int breakContact(terrainContact *c) { return 1; }
  virtual int computeDisplacement(const triple &pt, triple *Disp = NULL,
				  triple *xcontact = NULL, triple *N = NULL,
				  double *depth = NULL);

  ////////////////////////////////////////
  // other interaction should be done 
  // through evComponent::update()
  ////////////////////////////////////////
  virtual int evInit(evaluator *ev);
  virtual int update(int &violated);
  virtual int init(configuration *Cfg);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  ////////////////////////////////////////
  // non-virtual functions
  ////////////////////////////////////////
  int numContacts(void) { return contacts.n; }

  terrainContact *getContact(int i) {
    return (terrainContact *)(contacts.list[i]);
  }
  const terrainContact *getContact(int i) const {
    return (terrainContact *)(contacts.list[i]);
  }
};

class compliantTerrain : public terrainModel {
public:
  double kp;   // spring constant
  double kv;   // viscous damping
  double kd;   // dry friction
  double muS;
  double muD;

  MAKE_COVER_FUNCTIONS(compliantTerrain);
  DECLARE_PARENT_CLASS(terrainModel);

  compliantTerrain(void);
  ~compliantTerrain(void);

  ////////////////////////////////////////
  // functions from terrain
  ////////////////////////////////////////
  virtual int hasConstraints(void) { return 0; }
  virtual int hasForceModel(void) { return 1; }
  virtual int useEndPoints(void) { return 1; }

  virtual int getRange(triple &min, triple &max);
  virtual double getHeight(double x, double y);
  virtual triple getNormal(const triple &pt);
  virtual triple getClosestPoint(const triple &pt);

  virtual int updateContactForces(void);
  virtual int breakContact(terrainContact *c) {
    c->pt->tipForce = 0; return 1;
  }

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int readParams(paramParser *parser);
};

class rigidTerrain : public terrainModel {
public:
  double kr;
  double kp;
  double muS;
  double muD;

  ptrList constraints;

  MAKE_COVER_FUNCTIONS(rigidTerrain);
  DECLARE_PARENT_CLASS(terrainModel);

  rigidTerrain(void);

  ////////////////////////////////////////
  // functions from terrain
  ////////////////////////////////////////
  virtual int hasConstraints(void) { return 1; }
  virtual int hasForceModel(void) { return 0; }
  virtual int useEndPoints(void) { return 1; }

  virtual int getRange(triple &min, triple &max);
  virtual double getHeight(double x, double y);
  virtual triple getClosestPoint(const triple &pt);
  virtual triple getNormal(const triple &pt);

  virtual int updateConstraints(void);
  virtual int updateContactForces(void) { return 1; }
  virtual int makeContact(terrainContact *c);
  virtual int breakContact(terrainContact *c);

  ////////////////////////////////////////
  // functions from evComponent
  ////////////////////////////////////////
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  ////////////////////////////////////////
  // non-virtual functions
  ////////////////////////////////////////
  contactConstraint *getConstraint(int i) {
    return (contactConstraint *)(constraints.list[i]);
  }
  int numConstraints(void) { return constraints.n; }
};


//////////////////////////////////////////////////////////////////////
//
// terrainGenerator stuff
//
//////////////////////////////////////////////////////////////////////
class terrainGenerator : public evComponent {
public:
  MAKE_COVER_FUNCTIONS(terrainGenerator);
  DECLARE_PARENT_CLASS(evComponent);

  enum terrainMode { FROM_EVALUATOR = 0, FLAT, SINUSOID, RANDOM };

  collisionDetector *cd;
  terrainModel *tm;
  cdPolyhedronObstacle *o;

  int mode;
  int nx, ny;       // # cells in x, y direction
  triple origin;    // map origin
  double xs, ys;    // x, y cellsize
  double rz;        // orientation (rotation about z)
  quaternion q;
  double flatLength;   
  double flatHeight;
  double blendDist;
  
  //////////////////////////////	
  // new methods
  //////////////////////////////
  terrainGenerator(void) { cd = 0; tm = 0; o = 0; }

  int generateFlatTerrain(double h);
  int generateSinusoidalTerrain(double xWavelen, double xAmp, double xPhase,
				double yWavelen, double yAmp, double yPhase,
				int funcMode);
  int generateRandomTerrain(int nsamp, double exponent, double max);

  int deleteObstacle(void);

  triple toWorld(const triple &xmap) {
    return q*xmap*(~q) + origin;
  }
  
  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(paramParser *parser);

  virtual int setVariables(const ptrList *taskParamRecs) { return 1; }
  virtual int evInit(evaluator *Ev);
};

#endif /* INCterrain_h */

