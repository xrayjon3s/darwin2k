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

#ifndef INCcollision_h
#define INCcollision_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <evComponent.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/evComponent.h>
#endif

class Shape;
class link;
class configuration;
class RAPID_model;
class obstacle;
class polyhedronObstacle;
class iTri;

extern int intersectVerboseLevel;  // in intersect.cxx

//////////////////////////////////////////////////////////////////////
//
// collision detection stuff
//
//////////////////////////////////////////////////////////////////////

class cdObject : public synObject {
public:
  int index;
  int fixed;
  int processed;
  RAPID_model *m;
  ptrList *ignoreList;
  ptrList *iTris;
  const char *name;
  void *userData;

protected:
  cdObject(const char *Name = NULL);

public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(cdObject);
  DECLARE_PARENT_CLASS(synObject);

  virtual ~cdObject(void);
  void cleanup(void);      // this should be called in derived destructors
  void deleteITris(void);

  virtual void getPose(double r[3][3], double t[3]);
  virtual void getPose(matrix &r, triple &t);
  void addIgnoredObject(cdObject *o) {
    if (!ignoreList) ignoreList = new ptrList;
    ignoreList->addPtr(o);
  }

  void processLinkGeometry(link *l, int createITris);
};

class cdPolyhedronObstacle : public cdObject {
public:
  polyhedronObstacle *o;

  MAKE_COVER_FUNCTIONS(cdPolyhedronObstacle);
  DECLARE_PARENT_CLASS(cdObject);

  cdPolyhedronObstacle(const char *Name = NULL);
  void setObstacle(polyhedronObstacle *o, int createTris);
  ~cdPolyhedronObstacle(void);
};

class cdBody : public cdObject {
public:
  link *l;

  MAKE_COVER_FUNCTIONS(cdBody);
  DECLARE_PARENT_CLASS(cdObject);

  cdBody(const char *Name = NULL);

  void setLink(link *L, int createITris);


  virtual void getPose(double r[3][3], double t[3]);
  virtual void getPose(matrix &r, triple &t);
};

class cdPair {
public:
  cdObject *o1, *o2;

  cdPair(cdObject *O1 = NULL, cdObject *O2 = NULL) { o1 = O1; o2 = O2; }
};

class collisionDetector : public evComponent {
public:
  int currentTriId;
  int numCollisions;
  int checkSelfCollisions;
  int checkJointLimits;
  int createITris;
  int addCfgLinks;
  ptrList *cfgObjects;      // objects that are part of a cfg
  ptrList *obstacles;       // all other objects
  ptrList *objects;         // cfgObjects + obstacles
  ptrList *pairs;

  MAKE_COVER_FUNCTIONS(collisionDetector);
  DECLARE_PARENT_CLASS(evComponent);

  collisionDetector(void);
  ~collisionDetector(void);

  ////////////////////////////////////////
  // from evComponent
  ////////////////////////////////////////
  int readParams(paramParser *p);
  int init(configuration *cfg);
  int cleanup(void);

  ////////////////////////////////////////
  // new methods for collisionDetector
  ////////////////////////////////////////
  int checkCollisions(void);
  ptrList *computeIntersections(void);

  int addLinkModel(link *l, void *userData = NULL);
  int createLinkObstaclePairs(void); 

  void addObject(cdObject *o);
  void addObjects(ptrList *p);
  void addObstacle(cdPolyhedronObstacle *o) {
    obstacles->addPtr(o);
    addObject(o);
  }

  int removeObject(cdObject *o);

  cdPolyhedronObstacle *getObstacle(int i) { 
    return (cdPolyhedronObstacle *)(obstacles->list[i]);
  }
  cdObject *getObject(int i) { return (cdObject *)(objects->list[i]); }
  cdPair *getPair(int i) { return (cdPair *)(pairs->list[i]); }

  void freeIntersectionList(ptrList *oiList);

protected:
  void createPairs(void);
  void clearPairs(void);
};

//////////////////////////////////////////////////////////////////////
//
// public functions
//
//////////////////////////////////////////////////////////////////////

#define CD_ALL 0 
#define CD_IGNORE_JOINTS 1 
#define CD_NONE 2



#endif /* INCcollision_h */
