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

#ifndef INCmechanism_h
#define INCmechanism_h

#include <synObject.h>
#include <ptrList.h>
#include <mathClasses.h>

#define DYNO_DEBUG 1

class dynamicSystem;
class sval;
class svScalar;
class svTriple;
class svScalarResult;
class svTripleResult;
class connector;
class connection;
class part;
class assembly;
class link;
class joint;
class ptrHash;
class moduleSegment;
class mechanism;

class mpoly;
class polyhedronFace;

//
// this variable is used for debugging output in many source files
//
extern double simTime;

//////////////////////////////////////////////////////////////////////
// connection class
//
// a connection between 2 connectors.  Connections can be fixed (jt = NULL)
// or moving (jt is non-NULL).  The frames on the two connectors are aligned
// initially. Note that a static function is used instead of a constructor to
// ensure that the connectors are non-null.
//////////////////////////////////////////////////////////////////////

class connection {
friend connector;
protected:
  connection(connector *c1, connector *c2, int id, joint *jt,
	     synObject *owner);

public:
  int processed;
  synObject *owner;
  int id;
  connector *c[2];
  joint *jt;

  static connection *makeConnection(connectorType t, connector *c1,
				    connector *c2, 
				    int id = -1, 
				    joint *jt = NULL,
				    synObject *owner = NULL);

};

// parts are the basic building blocks from which links and joints are made.
// a point on a part which can be connected to points on other parts.
class connector {
friend connection;
  connection *c;
  int setConnection(connection *C);

public:
  int id; 
  part *p;
  tmatrix frame;

  connector(void) {
    id = 0; c = NULL; p = NULL; 
  }
  connector(part *P, int ID = 0);
  ~connector(void);

  void translate(double x, double y, double z) {
    frame[0][3] += x;
    frame[1][3] += y;
    frame[2][3] += z;
  }

  void rotate(tmatrix::axis a, double angle) {
    frame = frame*tmatrix(a, angle);
  }
  void setFrame(tmatrix &m) {
    frame = m;
  }

  int used(void) { return (c ? 1 : 0); }
  void clearConnection(void);
  int wasProcessed(void) { return c->processed; }
  connection *getConnection(void) { return c; }
  connector *getOtherConnector(void) {
    if (c) {
      if (c->c[0] != this) return c->c[0];
      else return c->c[1];
    } else return NULL;
  }

  part *getOtherPart(void) {
    if (c) {
      if (c->c[0] != this) return c->c[0]->p;
      else return c->c[1]->p;
    } else return NULL;
  }

  inline triple computePosition(void);
};

class mpoly {
public:
  int npts;
  int nfaces;
  triple *pts;
  polyhedronFace *faces;
  double density;
  triple min, max;
  unsigned char processed;
  
  mpoly(void) {
    npts = nfaces = 0;
    pts = NULL;
    faces = NULL;
    processed = 0;
    appearance = NULL;
  }

  mpoly(const mpoly &other);

  ~mpoly(void);

  int process(void);
  void transform(const tmatrix &m);
};

class polyhedronFace {
public:
  triple min, max;
  triple n;
  double d;
  mpoly *mp;
  int npts;
  int *indices;
  triple *narr;
  double zinv;
  unsigned char noDisplay;
  float color[3];
  void *appearance;

  polyhedronFace(void) { 
    mp = NULL; indices = NULL; narr = NULL; noDisplay = 0;
  }
  ~polyhedronFace(void) { 
    if (indices) delete [] indices; 
    if (narr) delete [] narr;
  }
  int process(mpoly *MP);
  int computeIntersection(const double x, const double y,
			  double *z);
  void setColor(const float *Color) {
    bcopy(Color, color, 3*sizeof(float));
  }
};

// parts are the basic building blocks from which links and joints are made.
// each part has a number of connectors through which it can be connected 
// to other parts.  parts also contain descriptions of their geometry:
// a list of polyhedra objects is used for computing inertial
// properties and display geometry, and a separate list of Polyhedra are
// used for low-detail collision detection models.
// if hasLowDetailModel is 1, then lowDetailPolys is assumed to contain
// the appropriate representation.  lowDetailPolys can be NULL if the
// part should not have any geometry in a low-detail model, such as when
// the part represents an internal component such as a motor.

class part {
public:
  int numConnectors;               // number of connectors the part has
  part *root;                      // root of part tree
  part *parent;                    // parent part 
  ptrList *children;               // child parts
  connector *parentConnector;      // connector to parent
  ptrList *connectors;
  ptrList *mpolys;                 // list of polyhedra + materials 
  ptrList *boundingPolys;          // list of polyhedra for bounds checking
  ptrList *displayPolys;           // list of display polyhedra
  assembly *as;                    // assembly to which the part belongs
  link *l;                         // rigid body for the part
  tmatrix toOrigin;                // inverse of frame for connector to root
  const char *name;          
  synObject *owner;
                                    
  part(void);
  ~part(void);
  
  connector *getConnector(int n) { 
    return (connector *)(connectors->list[n]); 
  }

  connector *getConnectorById(int id) {
    for (int i = 0; i < connectors->n; i++) {
      if (((connector *)(connectors->list[i]))->id == id) {
	return (connector *)(connectors->list[i]);
      }
    }
    return NULL;
  }

  void addBoundingPoly(mpoly *mp) {
    if (!boundingPolys) boundingPolys = new ptrList;
    hasLowDetailModel = 1;
    boundingPolys->addPtr(mp);
  }

  void addLowDetailMPoly(mpoly *mp) {
    if (!boundingPolys) boundingPolys = new ptrList;
    hasLowDetailModel = 1;
    boundingPolys->addPtr(mp);
  }

  void addMPolyList(ptrList *p) {
    for (int i = 0; i < p->n; i++) {
      addMPoly((mpoly *)(p->list[i]));
    }
  }

  void addMPoly(mpoly *mp) {
    mpolys->addPtr(mp);
  }

  ////////////////////////////////////////
  // convenience functions
  ////////////////////////////////////////
  mpoly *getMPoly(int i) { return (mpoly *)(mpolys->list[i]); }

  // note: boundingPolys may be NULL; check first
  mpoly *getBoundingPoly(int i) { 
    return (mpoly *)(boundingPolys->list[i]); 
  }
  
  // note: displayPolys may be NULL; check first
  mpoly *getDisplayPoly(int i) { 
    return (mpoly *)(displayPolys->list[i]); 
  }
  
  triple convertToLinkCoords(const triple &partCoord) {
    return toOrigin*partCoord;
  }
  inline triple convertToWorldCoords(const triple &partCoord);
  quaternion convertToLinkCoords(quaternion &partQ);
};

// assemblies are groups of parts linked together by connections.  
// assemblies are used for representing both small pieces (such as joints
// and links) and complete mechanisms.  The assembly class is primarily 
// used as a temporary class for creating mechanisms.  When it is deleted,
// it does not delete any objects it references (such as parts, links, 
// or joints)
class assembly {
  friend part;

  ptrList *parts;  // force the use of addPart()
public:
  part *root;
  ptrList *connectors;

  assembly(void);
  ~assembly(void);

  void addPart(part *p) { parts->addPtr(p); p->as = this; }
  part *getPart(int i) { return (part *)(parts->list[i]); }
  part *getPart(const char *name);
  connector *getConnector(int i) { return (connector *)(connectors->list[i]); }
  mechanism *connectAndAddParts(void);
  void merge(assembly *other);
  int numParts(void) { return parts->n; }
};


typedef int (*svalCreationCallback)(synObject *owner, joint *jt);

//////////////////////////////////////////////////////////////////////
//
// joint class
//
//////////////////////////////////////////////////////////////////////

class joint {
public:
  typedef enum { FIXED, PRISMATIC, REVOLUTE, PLANAR, OTHER } jointType;

  tmatrix xform;
  synObject *owner;
  jointType type;
  connection *c;
  mechanism *mech;
  link *l[2];
  tmatrix bframe[2];
  svalCreationCallback svCallback;
  triple origin;
  triple *axis;

  char *limits;
  char *locked;
  vector min, max;        // joint limits
  vector pos;             // current position
  vector vel;             // current velocity
  vector acc;             // current velocity
  vector prevVel;         // previous velocity
  vector torque;          // current torque
  vector vtol;            // velocity < vtol considered to be 0

  int offset;                  // starting offset in dyn. eqns
  int ownerIdx;                // index for owner's use
  char matrixCurrent;

  union {
    {
      // for free joints
      svTripleResult *torqueT;              // torque sval; class-dependent
      svTriple *accT;                 // acceleration; class-dependent
    };
    {
      // for other types
      svScalarResult **torqueS;
      svScalar **accS;
    };
  };

  svTripleResult *Fj;  // force applied from parent to child
  svTripleResult *Nj;  // moment applied from parent to child
  triple p;            // vector from prev joint to this one
  triple pc;           // vector from joint origin to l1->x
  triple vDotTerms;
  triple vcDotTerms;
  

  joint(jointType t, int dim, link &l1, link &l2, tmatrix &m1, tmatrix &m2,
	synObject *owner, svCallback cb);
  ~joint(void);

  virtual void dim(void) const;
  virtual void swapLinks(void);
  virtual int updateMatrix(void);
  virtual const double *getCoefficients(int i);
  virtual int createEquations(void);
  virtual int resizeEquations(int newSize);
  virtual int updateFlags(void);
  virtual int eval(int onlyConst);
  virtual int setDynamicValues(void);
  virtual int updateWorldState(void);

  int useLimits(int i) {
    return limits ? limits[i] : 0;
  }

  inline int checkSignChanges(void) const;
  inline void saveSignState(void);
};

class moduleSegment {
public:
  synObject *m;
  ptrList connectors;

  moduleSegment(synObject *_m) { m = _m; }

  connector *getConnector(int i) { return (connector *)(connectors.list[i]); }
};


//////////////////////////////////////////////////////////////////////
//
// link class
//
//////////////////////////////////////////////////////////////////////
class link {
  friend mechanism;
  friend assembly;
  void recursePartGraph(part *p, moduleSegment *ms, ptrHash *v);
  void updateParentTransform(void);
  void setOriginPose(tmatrix &m);

public:
  triple x;
  quaternion Q;
  triple v;
  triple omega;
  triple vdot;
  triple omegaDot;
  matrix Ibody;
  matrix IbodyInv;
  triple com;
  matrix I;
  matrix r;
  matrix Iinv;
  double mass;
  const char *name;

  tmatrix toParent;
  int offset;
  int id;
  link *parent;
  mechanism *mech;
  joint *parentJoint;
  ptrList *children;
  ptrList *parts;
  ptrList *joints;
  ptrList *mpolyList;    // physical mpolys
  ptrList *bpolyList;    // bounding mpolys
  ptrList *dpolyList;    // display mpolys
  ptrList *msegs;     

  // dynamics stuff
  int useExternalForce;
  triple Fext, Next;     // external forces/moments

  svTripleResult *FS;
  svTripleResult *NS;
  svTripleResult *vcDotS;
  svTripleResult *vDotS;
  svTripleResult *omegaDotS;
  triple inertialGunk;
  triple vDotTerms, vcDotTerms, omegaDotTerms;
  triple p, pc;          

  link(void);
  ~link(void);

  void getOriginPose(tmatrix &m);
  int addMPoly(mpoly *mp, int whichType = 0);
  // note: modifies mp
  int addMPoly(mpoly *mp, const tmatrix &m, int whichType = 0); 

  void createGeometryFromParts();
  int processPolyGeometry(void);
  void groupModuleSegments(void);
  int computeInertials(void);

  int recurseDynamics(void);

  vector *allocateStateVector(void);
  void saveState(vector &state);
  void setState(const vector &state);

  void addForce(const triple &f, const triple &pt) {
    Fext += f;
    Next += (pt - x) ^ f;
  }

  void addForce(const triple &f, const triple &n, const triple &pt) {
    Fext += f;
    Next += n + ((pt - x) ^ f);
  }

  void addMoment(const triple &n) {
    Next += n;
  }

  triple T(const triple &pt) {
    return (Q*(pt-com)*~Q) + x;
  }

  triple Tinv(const triple &pt) {
    return (~Q*(pt-x)*Q) + com;
  }

  part *getPart(int i) { return (part *)(parts->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  link *getChild(int i) { return (link *)(children->list[i]); }

  mpoly *getMPoly(int i) { 
    return (mpoly *)(mpolyList->list[i]); 
  }
  mpoly *getBoundingPoly(int i) { 
    return (mpoly *)(bpolyList->list[i]); 
  }
  mpoly *getDisplayPoly(int i) { 
    return (mpoly *)(dpolyList->list[i]); 
  }
  moduleSegment *getModuleSegment(int i) { 
    return (moduleSegment *)(msegs->list[i]); 
  }

  int numPolys(void) { return mpolyList->n; }
};




//////////////////////////////////////////////////////////////////////
//
// mechanism class
//
//////////////////////////////////////////////////////////////////////
class mechanism {
  friend dynamicSystem;
  friend constraintSolver;
  friend assembly;

protected:
  ptrList *links;
  ptrList *joints;
  ptrList *children;     // child mechanisms
  ptrList *bconstraints;
  ptrList *uconstraints;

public:
  typedef enum { FIXED_BASE, PLANAR_BASE, FREE_BASE } baseMotionType;

  baseMotionType baseType;
  int offset;            // offset in dynamic eqns
  int numDOFs;           // DOFs in this mechanism
  int systemDOFs;        // DOFs in this mech & children
  int constraintDOFs;    // constraint DOFs in this mech & children
  int stateSize;         // size of state vector; maybe diff from numDOFs
  int verboseLevel;
  int dynamicsDirty;
  int dynamicsFlagsDirty;
  int inverseIsCurrent;

  mechanism *parent;     // parent mechanism, if any
  link *root;

  matrix *M, *Mc, *Ec, *Minv;
  vector *T, *V, *Vc, *accFCmd, *accCmd;
  int *locked;
  dynamicSystem *ds;
  constraintSolver *cs;

  mechanism(void);
  ~mechanism(void);

  // misc/kinematic stuff
  void init(void);
  void setPoseFromJoints(void);
  void setPoseFromJoints(const quaternion &q, const triple &t);
  void nameLinks(void);
  void print(link *n = NULL);
  void setRoot(link *m);
  void findRoot(void);
  void renumberLinksAndJoints(void);
  matrix *allocateJacobian(int makeSquare = 0);
  void computeJacobian(matrix &J, link *l, triple *pt = NULL);
  vector *allocateStateVector(void);
  void saveState(vector &v);
  void setState(const vector &v);
  void computeCG(double &m, triple &cg) const;
  double computeMass(void) const;

  void printPose(void);

  int join(link *l, mechanism *other, link *otherL, joint *newJoint);
  mechanism split(joint *jt, baseMotionType newBaseMotion);

  int getDynamicEquations(matrix &Mm, matrix &Vm);
  int limitTorques(int &limited);
  void printDynamics(int printValue);
  void printDynamicsFlags(void);
  void printDynamicsDirty(void);

  int checkViolations(void);
  void saveSignState(void);
  int checkSignChanges(void);
  inline int updateMassInverse(void);

  //////////////////////////////
  // convenience functions
  //////////////////////////////
  link *getLink(int i) { return (link *)(links->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  mechanism *getChild(int i) { return (mechanism *)(children->list[i]); }

  int numLinks(void) { return links->n; }
  int numJoints(void) { return joints->n; }
  int numChildren(void) { return children->n; }

protected:
  //////////////////////////////
  // dynamics stuff - used
  // by dynamicSystem
  //////////////////////////////
  int countDOFs(void);
  int allocateMatrices(void);
  int freeMatrices(void);
  int inheritMatrices(void);
  int createEquations(void);
  int updateAfterImpulse(vector *TmV);

  int addConstraint(constraint *c);
  int removeConstraint(constraint *c);

  static void setPoseDFS(link *root, triple *rootOffset = NULL);
};


//////////////////////////////////////////////////////////////////////
//
// dynamicSystem - container class for multiple mechanisms
//
//////////////////////////////////////////////////////////////////////
class dynamicSystem {
public:
  ptrList *rootJoints;
  ptrList *mechanisms;
  ptrList *parentMechanisms;

  dynamicSystem(void);
  ~dynamicSystem(void);

  int dynamicSystem::addMechanism(void);
  int dynamicSystem::removeMechanism(void);

  int addConstraint(constraint *c);
  int removeConstraint(constraint *c);

  int computeDynamics(void);

  void getState(double *state, int includeVel = 1);
  int setState(double *state, int includeVel = 1); 
  
  int computeAccelerationFromTorque(vector &Tcmd, double *state,
				    double *stateDot,
				    int &appliedImpulse);

  void setAccelerationFromCmd(vector &AccCmd, double *stateDot);
  void computeTorques(void);

  inline int updateMassInverse(void);
};

void computeWorldspaceInertia(matrix &r, matrix &I, matrix &Ibody);

inline triple part::convertToWorldCoords(const triple &partCoord) {
  return l->T(convertToLinkCoords(partCoord));
}

inline triple connector::computePosition(void) {
  return p->convertToWorldCoords(triple(frame[0][3], 
					frame[1][3], 
					frame[2][3]));
}

void rotateTree(link *m);
void rotateTree2(link *m);

DECLARE_PTR_LIST(Connector, connector)
DECLARE_PTR_LIST(Connection, connection)
DECLARE_PTR_LIST(Part, part)
DECLARE_PTR_LIST(Mlink, link)
DECLARE_PTR_LIST(Mechanism, mechanism)
DECLARE_PTR_LIST(Joint, joint)
DECLARE_PTR_LIST(Assembly, assembly)
DECLARE_PTR_LIST(Mpoly, mpoly)
inline void joint::saveSignState(void) {
  prevDval = dval;
}

inline int joint::checkSignChanges(void) const {
  if (fabs(dval) < vtol || fabs(prevDval) < 0) return 0;
  return dval*prevDval < 0 && (fabs(dval) > 0.2*fabs(prevDval));
}

inline int mechanism::updateMassInverse(void) {
  if (inverseIsCurrent) return 0;
  inverse(*Minv, *M);
  inverseIsCurrent = 1;
  return 1;
}


  

#endif /* INCmechanism_h */
