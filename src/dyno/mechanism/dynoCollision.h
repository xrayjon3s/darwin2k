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

/*MAKEDOC++ - this causes doc++ to process the file */

#ifndef INCdynoCollision_h
#define INCdynoCollision_h

class link;
class mechanism;
class RAPID_model;
class iTri;
class cdObjectIntersection;
class cdRecord;
class dynoContact;
class contactPatch;
class dynoWheelInfo;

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
  virtual void cleanup(void);
  void deleteITris(void);

  virtual void getPose(double r[3][3], double t[3]);
  virtual void getPose(matrix &r, triple &t);
  void addIgnoredObject(cdObject *o) {
    if (!ignoreList) ignoreList = new ptrList;
    ignoreList->addPtr(o);
  }

  void processLinkGeometry(link *l, ptrList *whichParts, int createITris);
};

class cdPolyhedronObstacle : public cdObject {
public:
  mpoly *p;

  MAKE_COVER_FUNCTIONS(cdPolyhedronObstacle);
  DECLARE_PARENT_CLASS(cdObject);

  cdPolyhedronObstacle(const char *Name = NULL);
  void setObstacle(mpoly *mp, int createTris);
  ~cdPolyhedronObstacle(void);
};

class cdBody : public cdObject {
public:
  link *l;

  MAKE_COVER_FUNCTIONS(cdBody);
  DECLARE_PARENT_CLASS(cdObject);

  cdBody(const char *Name = NULL);

  void setLink(link *L, ptrList *whichParts, int createITris);

  virtual void getPose(double r[3][3], double t[3]);
  virtual void getPose(matrix &r, triple &t);
};

class cdPair {
public:
  cdObject *o1, *o2;

  cdPair(cdObject *O1 = NULL, cdObject *O2 = NULL) { o1 = O1; o2 = O2; }
};

typedef enum { DYNO_CD_ALL = 0, 
	       DYNO_CD_IGNORE_JOINTS = 1, 
	       DYNO_CD_NONE = 2 } dynoSelfCollisionLevel;


//////////////////////////////////////////////////////////////////////
//
// class dynoCollisionDetector
//
//////////////////////////////////////////////////////////////////////
class dynoCollisionDetector : public synObject {
public:
  int currentTriId;
  int numCollisions;
  dynoSelfCollisionLevel checkSelfCollisions;
  int checkMultiLink;
  int createITris;
  ptrList *links;      // objects that are part of a cfg
  ptrList *obstacles;       // all other objects
  ptrList *objects;         // links + obstacles
  ptrList *pairs;

  MAKE_COVER_FUNCTIONS(dynoCollisionDetector);
  DECLARE_PARENT_CLASS(synObject);

  dynoCollisionDetector(void);
  ~dynoCollisionDetector(void);

  int cleanup(void);

  ////////////////////////////////////////
  // new methods for dynoCollisionDetector
  ////////////////////////////////////////
  int checkCollisions(void);
  ptrList *computeIntersections(void);

  cdBody *addLinkModel(link *l, ptrList *whichParts = NULL, 
		       void *userData = NULL);
  int createLinkObstaclePairs(void); 
  int createPairs(void);

  int addObstacle(cdPolyhedronObstacle *o) {
    obstacles->addPtr(o);
    return addObject(o);
  }

  int removeObject(cdObject *o);

  cdPolyhedronObstacle *getObstacle(int i) { 
    return (cdPolyhedronObstacle *)(obstacles->list[i]);
  }
  cdObject *getObject(int i) { return (cdObject *)(objects->list[i]); }
  cdPair *getPair(int i) { return (cdPair *)(pairs->list[i]); }

  void freeIntersectionList(ptrList *oiList);

protected:
  int clearPairs(void);

  int addObject(cdObject *o);
  int addObjects(ptrList *p);
};

typedef int (userContactCB)(void *userData, cdObjectIntersection *cdoi);

class dynoContactor : public dynoComponent {
public:
  MAKE_COVER_FUNCTIONS_NO_CONS(dynoContactor);
  DECLARE_PARENT_CLASS(dynoComponent);

  dynoContactor(dynamicSystem *ds);
  ~dynoContactor(void);

  ptrList contacts;
  ptrList recs;
  ptrList objects;
  dynoCollisionDetector *cd;
  int checkViolations;
  double tol;

  typedef enum { OBSTACLE = 0,
		 USER = 1, 
		 FRICTIONLESS = 2, 
		 POINT = 4,
		 CYLINDER = 8,
		 SPHERE = 16,
		 COMPLIANT = 32,
		 DETECT_ONLY = 64
  } contactType; 

  int update(int &violated, int shortCircuit);

  int addMechanism(mechanism *m, contactType type, double muS, double muD,
		   userContactCB *cb = NULL, void *userData = NULL);
  int addLink(link *l, contactType type, double muS, double muD,
	      ptrList *whichParts = NULL,
	      userContactCB *cb = NULL, void *userData = NULL);
  int addRollingLink(link *l, contactType type, double muS, double muD,
		     dynoWheelInfo *winfo,
		     ptrList *whichParts = NULL);
  int addFixedObject(mpoly *p, double muS, double muD);
  int removeLink(link *l);
  int removeObject(mpoly *p);

  int numContacts(void) const { return contacts.n; }
  dynoContact *getContact(int i) { return (dynoContact *)contacts(i); }
  
protected:
  virtual int computeContacts(int shortCircuit);
  virtual int updateConstraints(void);
  virtual dynoContact *newContact(cdRecord *cdrLink, cdRecord *cdrOther,
				  contactPatch *p);
  virtual int makeContact(dynoContact *c);
  virtual int breakContact(dynoContact *c);
};

class dynoContact {
public:
  link *l;
  triple xcontact;
  triple xlink;
  triple xworld;
  triple n;
  triple xdisp;
  int sliding;
  int isWheel;
  double depth, maxDepth;
  cdRecord *cdr1, *cdr2;
  contactPatch *patch;
  void *otherData;

  dynoContact(void) { 
    sliding = 0; isWheel = 0; l = NULL; ; patch = NULL; 
    otherData = NULL; cdr1 = cdr2 = NULL;
  }
  virtual ~dynoContact(void) {}

};


//######################################################################
//
// dynoWheelInfo
//
//######################################################################
/**  Stores wheel geometry information used when creating rolling contacts.
 *<ul>
 *   <li> wheel coordinates are defined with the origin at the
 *     center of the wheel's disc, along the 'inner' edge of
 *     the wheel, with z axis aligned w/ rotation axis and pointing
 *     towards the outer edge 
 *   <li> worldToWheel and wheelToWorld convert between world and
 *     wheel coordinates.  they are computed by computeWheelTransforms()
 * </ul>
 */
class dynoWheelInfo {
 public:
  /// the link 
  link *l;
  /// wheel-to-link coordinate transformation
  tmatrix wheelCoords;  

  /// width of the wheel, for cylindrical wheels
  double width;

  /// radius of the wheel
  double radius; 

  /// the world coordiantes of the origin of the wheel
  triple center;

  /** angular velocity due to the wheel's rotation about its axis. 
   * omega is in world coordinates and is computed by update() */
  triple omega;   

  /// converts world coordinates to wheel coordinates.  Computed by update()
  tmatrix worldToWheel;

  /// converts wheel coordinates to world coordinates.  Computed by update()
  tmatrix wheelToWorld;  

  /// constructor
  dynoWheelInfo(void) { }

  /// constructor
  dynoWheelInfo(link *L, const tmatrix &WheelCoords,
		double Width, double Radius) {
    l = L; wheelCoords = WheelCoords; width = Width; radius = Radius;
  }

  /// updates worldToWheel, wheelToWorld, center, and omega.
  void update(void);
};

#endif /* INCdynoCollision_h */
