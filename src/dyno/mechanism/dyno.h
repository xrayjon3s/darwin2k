//////////////////////////////////////////////////////////////////////
//
// dyno - dynamic simulation for rigid bodies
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

#ifdef D2K_INTERNAL
# include <synObject.h>
# include <ptrList.h>
# include <mathClasses.h>
#else
# include <darwin2k/synObject.h>
# include <darwin2k/ptrList.h>
# include <darwin2k/mathClasses.h>
#endif

#define DYNO_DEBUG 1

#define HAS_DYNO_H

class dynamicSystem;
class dynoSolver;
class constraintSolver;
class constraint;
class bconstraint;
class uconstraint;
class cdBody;
class dynoCollisionDetector;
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
class ownerSegment;
class mechanism;
class influence;
class dynoComponent;
class dynoTimer;

class mpoly;
class polyhedronFace;

//
// this variable is used for debugging output in many source files
//
extern double simTime;

//////////////////////////////////////////////////////////////////////
// connection class
//
// a connection between 2 connectors.  Connections can be fixed 
// or moving.  When two parts are connected by a fixed connection,
// the parts get merged into the same link; when the parts are
// connected by a joint (a subclass of connection), the parts belong
// to separated links, connected by the joint.  Note that joints can
// be fixed, which later allows the joint to be broken (links cannot
// be broken up, but two links connected by a fixed joint can be)
//
// The frames on the two connectors are initially aligned when the
// mechanism is created.
//
//////////////////////////////////////////////////////////////////////

class connection {
public:
  int processed;
  synObject *owner;
  int id;
  connector *c0, *c1;

  connection(connector *c1, connector *c2, int id, int &error,
	     synObject *owner = NULL);
  virtual ~connection(void) {}
  
  virtual int isJoint(void) { return 0; }
};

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
      if (c->c0 != this) return c->c0;
      else return c->c1;
    } else return NULL;
  }

  part *getOtherPart(void) {
    if (c) {
      if (c->c0 != this) return c->c0->p;
      else return c->c1->p;
    } else return NULL;
  }

  inline triple computePosition(void);
};


//////////////////////////////////////////////////////////////////////
// 
// polyhedronFace - polygon + appearance properties; used by mpoly
//
//////////////////////////////////////////////////////////////////////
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
    appearance = NULL;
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


//////////////////////////////////////////////////////////////////////
// 
// mpoly - polyhedron + material properties
//
//////////////////////////////////////////////////////////////////////

/** 
 * The mpoly class represenents a polyhedra and its material properties.
 * The mpoly is organized as an indexed face set: there is an array
 * of vertices and an array of polyhedronFaces.  Each face contains
 * an array of indices indicating which vertices are used by the face.
 * The vertices for each face should be arranged in counter-clockwise
 * order when viewed from outside the mpoly.
 */
class mpoly {
public:
  /// the number of vertices
  int npts;

  /// the number of faces 
  int nfaces;

  /// an array of vertices
  triple *pts;

  /// an array of polyhedron faces
  polyhedronFace *faces;

  /// the density of the mpoly; used for inertial calculations
  double density;

  /// bounding information for the mpoly
  triple min, max;

  /// a flag indicating whether process() has been called yet
  unsigned char processed;
  
  /// constructor
  mpoly(void) {
    npts = nfaces = 0;
    pts = NULL;
    faces = NULL;
    processed = 0;
  }

  /// copy constructor - makes a copy of all of other's arrays
  mpoly(const mpoly &other);

  /// destructor
  ~mpoly(void);

  /// computes normals and other information for each polyhedronFace
  int process(void);

  /// transforms the mpoly's coordinates (both vertices and face normals)
  void transform(const tmatrix &m);

  /// sets polyhedronFace::appearance for each face 
  void setAppearance(void *app);

  /// set polyedronFace::color for each face, copying Color's contents.
  void setColor(const float *Color);
};

/// this enum is used by link::addMPoly
typedef enum { DEFAULT, BOUNDING, DISPLAY } mpolyType;


//////////////////////////////////////////////////////////////////////
//
// part class declaration
//
//////////////////////////////////////////////////////////////////////
/**
 * Parts are the basic building blocks from which links and joints are made.
 * each part has a number of connectors through which it can be connected 
 * to other parts.  Parts also contain descriptions of their geometry:
 * a list of mpoly objects (mpolyList) is used for computing inertial
 * properties, an optional list of mpolys for bounding geometry (bpolyList),
 * and an optional list of mpolys for display geometry (dpolyList).
 */

class part {
public:
  int numConnectors;               // number of connectors the part has
  part *root;                      // root of part tree
  part *parent;                    // parent part 
  ptrList *children;               // child parts
  connector *parentConnector;      // connector to parent
  ptrList *connectors;
  ptrList *mpolyList;                 // list of polyhedra + materials 
  ptrList *bpolyList;          // list of polyhedra for bounds checking
  ptrList *dpolyList;           // list of display polyhedra
  assembly *as;                    // assembly to which the part belongs
  link *l;                         // rigid body for the part
  tmatrix toOrigin;                // inverse of frame for connector to root
  const char *name;          
  synObject *owner;
                                    
  part(void);
  ~part(void);
  
  //////////////////////////////
  /// normal mpoly functions
  //////////////////////////////

  //@{

  /// adds an mpoly
  void addMPoly(mpoly *mp) { mpolyList->addPtr(mp); }

  /// adds a ptrlist of mpolys
  void addMPolyList(ptrList *p) { mpolyList->merge(p); }

  //@}


  //////////////////////////////
  /// display mpoly functions
  //////////////////////////////

  //@ {

  /// adds a single display mpoly
  void addDPoly(mpoly *mp) {
    if (!dpolyList) dpolyList = new ptrList(2);
    dpolyList->addPtr(mp);
  }

  /// explicitly allocates bpolyList
  void useDPolyList(void) {
    if (!dpolyList) dpolyList = new ptrList(2);
  }

  /// adds display mpolys from a ptrlist
  void addDPolyList(ptrList *p) {
    if (!dpolyList) dpolyList = new ptrList(p->n);
    dpolyList->merge(p);
  }

  //@}

  //////////////////////////////
  /// bounding mpoly functions
  //////////////////////////////

  //@{

  /// explicitly allocates bpolyList
  void useBPolyList(void) {
    if (!bpolyList) bpolyList = new ptrList(2);
  }

  /// adds a single bounding poly
  void addBPoly(mpoly *mp) {
    if (!bpolyList) bpolyList = new ptrList(2);
    bpolyList->addPtr(mp);
  }

  /// adds bounding mpolys from a ptrlist
  void addBPolyList(ptrList *p) {
    if (!bpolyList) bpolyList = new ptrList(p->n);
    bpolyList->merge(p);
  }
  //@}

  ////////////////////////////////////////
  /// convenience functions
  ////////////////////////////////////////
  
  //@{

  /// returns the indicated connector
  connector *getConnector(int n) { 
    return (connector *)(connectors->list[n]); 
  }

  /// returns the connector with the given id, or NULL if not found
  connector *getConnectorById(int id) {
    for (int i = 0; i < connectors->n; i++) {
      if (((connector *)(connectors->list[i]))->id == id) {
	return (connector *)(connectors->list[i]);
      }
    }
    return NULL;
  }

  /// returns the number of child parts
  int numChildren(void) const { return children->n; }

  /// returns the ith child part
  part *getChild(int i) { return (part *)(children->list[i]); }

  /// gets the ith mpoly
  mpoly *getMPoly(int i) { return (mpoly *)(mpolyList->list[i]); }

  /// gets the ith bpoly.  note: bpolyList may be NULL; check first
  mpoly *getBPoly(int i) { 
    return (mpoly *)(bpolyList->list[i]); 
  }
  
  /// gets the ith dpoly.   note: dpolys may be NULL; check first
  mpoly *getDPoly(int i) { 
    return (mpoly *)(dpolyList->list[i]); 
  }

  //@}

  //////////////////////////////
  /// coordinate transformation
  //////////////////////////////
  
  //@{

  /// converts the given point from part to link coordinates
  triple convertToLinkCoords(const triple &partCoord) {
    return toOrigin*partCoord;
  }

  /// converts the given point from part to world coordinates
  inline triple convertToWorldCoords(const triple &partCoord);

  /// convertst the given quaternion from part to link coordinates
  quaternion convertToLinkCoords(quaternion &partQ);

  //@}

};



typedef int (*svalCreationCallback)(synObject *owner, joint *jt);

//////////////////////////////////////////////////////////////////////
//
// joint class
//
// invariants: l1's parent is l0, and l1's parentJoint is this
//
//////////////////////////////////////////////////////////////////////

class joint : public connection {
  friend link;
  friend mechanism;
  friend dynamicSystem;
  friend assembly;
protected:
  int _dim;
  char *locked;

public:
  typedef enum { FIXED, PRISMATIC, REVOLUTE, PLANAR, OTHER } jointType;

  tmatrix xform;
  synObject *owner;
  jointType type;
  mechanism *mech;
  link *l0, *l1;
  tmatrix bframe0, bframe1;
  svalCreationCallback svCallback;
  triple origin;
  triple *axis;
  int sense;     // 1 = normal, 0 = swapped frames

  char *limits;
  vector min, max;        // joint limits
  vector pos;             // current position
  vector vel;             // current velocity
  vector acc;             // current velocity
  vector prevVel;         // previous velocity
  vector vtol;            // velocity < vtol considered to be 0
  vector inertia;         // actuator inertia        < 0 -> disabled
  vector dryFriction;     // dry (sliding) friction; < 0 -> disabled
  vector viscousFriction; // viscous friction        < 0 -> disabled
  vector friction;        // summed dry + viscous friction

  int offset;                  // starting offset in dyn. eqns
  int idx;                     // position in mechanism's list of joints 
  int ownerIdx;                // index for owner's use
  char matrixCurrent;

  // for other types
  svScalarResult **torqueS;
  svScalar **accS;
  svTripleResult *f;
  svTripleResult *n;

  triple p, pc;          
  triple vDotTerms;
  triple omegaDotTerms;
  triple vcDotTerms;
  
  //////////////////////////////
  // methods
  //////////////////////////////
  joint(connector *c1, connector *c2, int ID, jointType t,
	int &error, synObject *Owner, svalCreationCallback cb = NULL);
  ~joint(void);

  virtual int swapLinks(void);
  virtual int updateMatrix(void);
  virtual const double *getCoefficients(int i);
  virtual int updateWorldState(void);
  virtual int dim(void) const { return _dim; }
  virtual int isJoint(void) { return 1; }
  virtual int setLock(int jdim, int newStatus);
  virtual int isLocked(int jdim) const { return locked && locked[jdim]; }
  virtual const char *typeName(void) const;

  int useLimits(int i) {
    return limits ? limits[i] : 0;
  }

  inline int checkSignChanges(void) const;
  void saveSignState(void) {
    prevVel = vel;
  }
  virtual void printDynamics(int printValue) const;

  inline double &torque(int jdim);
  inline double torque(int jdim) const;

protected:
  int init(mechanism *Mech);

  virtual int allocateEquations(int size);
  virtual int freeEquations(void);
  virtual int createEquations(void);
  virtual int resizeEquations(int newSize);
  virtual int evaluateEquations(int onlyConst = 0);
  virtual int updateFlags(void);
  virtual int setDirtyFlags(void);
  virtual int setDynamicValues(void);
  virtual int setOffset(int newOffset);

  int allocate(void);
};

class ownerSegment {
public:
  synObject *m;
  ptrList connectors;

  ownerSegment(synObject *_m) { m = _m; }

  connector *getConnector(int i) { return (connector *)(connectors.list[i]); }
};


//////////////////////////////////////////////////////////////////////
//
// link class
//
//////////////////////////////////////////////////////////////////////
class link {
  friend joint;
  friend mechanism;
  friend assembly;
  friend dynamicSystem;
  void recursePartGraph(part *p, ownerSegment *ms, ptrHash *v);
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
  int idx;
  link *parent;
  mechanism *mech;
  joint *parentJoint;
  cdBody *cdb;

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

  link(void);
  ~link(void);

  void getOriginPose(tmatrix &m);
  int addMPoly(mpoly *mp, mpolyType whichType = DEFAULT);
  // note: modifies mp
  int addMPoly(mpoly *mp, const tmatrix &m, mpolyType whichType = DEFAULT);

  void createGeometryFromParts();
  int processPolyGeometry(void);
  void groupOwnerSegments(void);
  int computeInertials(void);
  int printDynamics(int printValue) const;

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

  triple Tdot(const triple &pt) {
    return v + omega ^ (pt - x);
  }

  triple Tdir(const triple &dir) {
    return Q*dir*~Q;
  }

  part *getPart(int i) { return (part *)(parts->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  link *getChild(int i) { return (link *)(children->list[i]); }

  const part *getPart(int i) const { return (part *)(parts->list[i]); } 
  const joint *getJoint(int i) const { return (joint *)(joints->list[i]); }
  const link *getChild(int i) const { return (link *)(children->list[i]); }

  mpoly *getMPoly(int i) { 
    return (mpoly *)(mpolyList->list[i]); 
  }
  mpoly *getBPoly(int i) { 
    return (mpoly *)(bpolyList->list[i]); 
  }
  mpoly *getDPoly(int i) { 
    return (mpoly *)(dpolyList->list[i]); 
  }
  ownerSegment *getOwnerSegment(int i) { 
    return (ownerSegment *)(msegs->list[i]); 
  }

  int numPolys(void) const { return mpolyList->n; }

protected:
  int allocateEquations(int size);
  int freeEquations(void);
  int createEquations(void);
  int evaluateEquations(int onlyConst = 0);
  int setDynamicValues(void);
};




//////////////////////////////////////////////////////////////////////
//
// mechanism class
//
// Note that parent mechanisms keep track of the constraints and
// velocity for the any child mechanisms
//
//////////////////////////////////////////////////////////////////////
class mechanism {
  friend dynamicSystem;
  friend constraintSolver;
  friend constraint;
  friend assembly;
  friend link;
  friend joint;

protected:
  ptrList *links;
  ptrList *joints;
  ptrList *children;     // child mechanisms
  ptrList *bconstraints;
  ptrList *uconstraints;
  ptrList *myConstraints;

  int *locked;
  int *lockedS;
  int _numLocked;
  int _numSystemLocked;

public:
  typedef enum { FIXED_BASE, PLANAR_BASE, FREE_BASE } baseMotionType;

  baseMotionType baseType;
  int offset;            // offset in dynamic eqns
  int numDOFs;           // DOFs in this mechanism
  int systemDOFs;        // DOFs in this mech & children
  int constraintDOFs;    // constraint DOFs in this mech & children
  int stateSize;         // size of state vector; maybe diff from numDOFs
  int systemStateSize;   // size of system state vector
  int verboseLevel;
  int dynamicVerboseLevel; 
  int dynamicsDirty;
  int dynamicsFlagsDirty;
  int inverseIsCurrent;
  int systemVarsAllocated;

  mechanism *parent;     // parent mechanism, if any
  link *root;
  assembly *as;          // will be deleted by mech, if non-NULL

  vector *systemVel;
  vector *systemAcc;
  svTriple *xDotDot, *omegaDot; // for root
  matrix M, Minv;
  matrix *Mc, *Ec;   // only parent mech has these allocated
  vector T, V, acc;  // note: acc may not get updated for child mechs
  vector *Ts, *Vc, *accF;  // only parent mech has these allocated

  // similar, but for system
  matrix *Ms, *Minvs;
  vector *Vs;
  dynamicSystem *ds;
  constraintSolver *cs;

  mechanism(void);
  ~mechanism(void);

  // misc/kinematic stuff
  int init(void);
  int setBaseType(baseMotionType newType);
  int setPoseFromJoints(void);
  int setPoseFromJoints(const quaternion &q, const triple &t);
  void nameLinks(void);
  void print(link *n = NULL);
  int setRoot(link *m);
  int findRoot(void);
  int isLocked(int sysOffset) const;
  int *getLock(void) const { return locked; }
  int renumberLinksAndJoints(void);
  int computeJacobian(matrix &J, link *l, triple *pt = NULL, 
		       int rowOffset = 0);

  void printPose(void);

  int joinMechanisms(mechanism *otherMech, joint *newJoint);
  mechanism *split(joint *jt, baseMotionType newBaseMotion);

  // NULL pointers are OK for Mm or Vm
  int getDynamicEquations(matrix *Mm, vector *Vm);
  void printDynamics(int printValue) const;
  void printDynamicsFlags(void);
  void printDynamicsDirty(void);

  int checkViolations(void);
  void saveSignState(void);
  int saveConstraintForces(void);
  int checkSignChanges(void);
  inline int updateMassInverse(void);

  //////////////////////////////
  // dynamics
  //////////////////////////////
  int computeAccelerationFromTorque(double *state,
				    double *stateDot,
				    int &appliedImpulse);
  int setAccelerationFromCommand(double *stateDot);
  int getState(double *state, double *stateDot);
  int setState(double *state, double *stateDot);
  int updateSystemVelFromMech(void);
  int updateMechFromSystemVel(void);

  //////////////////////////////
  // convenience functions
  //////////////////////////////
  link *getLink(int i) { return (link *)(links->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  mechanism *getChild(int i) { return (mechanism *)(children->list[i]); }
  int numLocked(void) const { return _numLocked; }
  int numSystemLocked(void) const { return _numSystemLocked; }

  const link *getLink(int i) const { return (link *)(links->list[i]); }
  const joint *getJoint(int i) const { return (joint *)(joints->list[i]); }
  const mechanism *getChild(int i) const { 
    return (mechanism *)(children->list[i]); 
  }


  int numLinks(void) const { return links->n; }
  int numJoints(void) const { return joints->n; }
  int numChildren(void) const { return children->n; }
  int numBConstraints(void) const { return bconstraints->n; }
  int numUConstraints(void) const { return uconstraints->n; }

  bconstraint *getBConstraint(int i) { 
    return (bconstraint *)(bconstraints->list[i]); 
  }
  uconstraint *getUConstraint(int i) { 
    return (uconstraint *)(uconstraints->list[i]); 
  }
  constraint *getMyConstrinat(int i) {
    return (constraint *)(myConstraints->list[i]);
  }
  
protected:
  //////////////////////////////
  // dynamics stuff - used
  // by dynamicSystem
  //////////////////////////////
  int setOffset(int newOffset);
  int countDOFs(void);
  int allocateMatrices(void);
  int freeMatrices(void);
  int allocateEquations(void);
  int resizeEquations(int newSize);
  int freeEquations(void);
  int createEquations(void);
  int setDynamicValues(void);
  int setDirtyFlags(void);
  int evaluateEquations(int onlyConst = 0);
  int updateAfterImpulse(vector *TmV);
  int updateFlags(void);
  int copyStateDot(double *state, double *stateDot, int appliedImpulse);
  int clearForceAccumulators(void);

  // these are used by dynamicSystem
  int addConstraintToSystem(constraint *c);
  int removeConstraintFromSystem(constraint *c);
  int deleteAllConstraints(void);
  int reparentSystem(mechanism *newParent);

  // these are used by the constraint (c)
  inline int addConstraint(constraint *c) {
    myConstraints->addPtr(c); dynamicsDirty = -1; return 1;
  }
  inline int removeConstraint(constraint *c) {
    if (myConstraints->removePtr(c) == -1) return 0;
    dynamicsDirty = -1;
    return 1;
  }

  int setLock(int sysOffset, int val);
  int updateLock(void);

  static int setPoseDFS(link *root, triple *rootOffset = NULL);
};


//////////////////////////////////////////////////////////////////////
//
// assembly methods
//
// assemblies are groups of parts linked together by connections.  
// assemblies are used for representing both small pieces (such as joints
// and links) and complete mechanisms.  The assembly class is primarily 
// used as a temporary class for creating mechanisms.  When it is deleted,
// it does not delete any objects it references (such as parts, links, 
// or joints)
//////////////////////////////////////////////////////////////////////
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
  mechanism *connectParts(mechanism::baseMotionType baseType,
			  int mechVerboseLevel = SO_WARNINGS);
  void merge(assembly *other);
  int numParts(void) const { return parts->n; }
};


//////////////////////////////////////////////////////////////////////
//
// dynamicSystem - container class for multiple mechanisms
//
//////////////////////////////////////////////////////////////////////
class dynamicSystem {
  friend dynoSolver;
  friend mechanism;
  friend constraint;
  friend constraintSolver;

public:
  enum systemMode { KINEMATIC, DYNAMIC };

protected:
  double _maxDt;
  systemMode mode;
  int needAccComputed;
  double _currentTime;
  dynoSolver *solver;

public:

  int stateSize;
  int numDOFs;
  int verboseLevel;
  int updateEveryStep;

  int ticksPerSecond;  // for timers

  triple gravity;

  ptrList mechs;
  ptrList parentMechs;
  ptrList influences;
  ptrList timers;
  ptrList components;

  //////////////////////////////
  // external interface
  //////////////////////////////
  dynamicSystem(void);
  ~dynamicSystem(void);

  int reset(void);

  int setMode(systemMode newMode) { mode = newMode; return 1; }
  int getMode(void) { return mode; }
  int useDynamics(void) { return mode == DYNAMIC; }

  int addMechanism(mechanism *mech);
  int removeMechanism(mechanism *mech);

  int addInfluence(influence *inf);
  int removeInfluence(influence *inf);

  int addTimer(dynoTimer *timer);
  int removeTimer(dynoTimer *timer);

  int addComponent(dynoComponent *comp);
  int removeComponent(dynoComponent *comp);

  int getState(double *state);
  int setState(double *state);

  double currentTime(void) { return _currentTime; }
  double stepForward(double dt, int *error = NULL);
  dynoSolver *getSolver(void) const { return solver; }

  //////////////////////////////
  // convenience functions
  //////////////////////////////
  int numMechs(void) const { return mechs.n; }
  int numParents(void) const { return parentMechs.n; }
  int numInfluences(void) const { return influences.n; }
  int numTimers(void) const { return timers.n; }
  int numComponents(void) const { return components.n; }

  mechanism *getMech(int i) { return (mechanism *)(mechs(i)); }
  mechanism *getParent(int i) { return (mechanism *)(parentMechs(i)); }
  influence *getInfluence(int i) { return (influence *)(influences(i)); }
  dynoTimer *getTimer(int i) { return (dynoTimer *)(timers(i)); }

  dynoComponent *getComponent(int i) {
    return (dynoComponent *)(components(i));
  }


  const mechanism *getMech(int i) const { 
    return (mechanism *)(mechs(i)); 
  }
  
  const mechanism *getParent(int i) const { 
    return (mechanism *)(parentMechs(i)); 
  }
  
  const influence *getInfluence(int i) const { 
    return (influence *)(influences(i)); 
  }
  
  const dynoTimer *getTimer(int i) const { 
    return (dynoTimer *)(timers(i)); 
  }
  
  const dynoComponent *getComponent(int i) const { 
    return (dynoComponent *)(components(i)); 
  }

protected:
  //////////////////////////////
  // internal methods
  //////////////////////////////

  //////////////////////////////
  // state & equations
  //////////////////////////////
  int createEquations(void);            
  int evaluateEquations(int onlyConst = 0); 
  int countDOFs(void);         

  //////////////////////////////	
  // constraints & bookkeeping
  //////////////////////////////	
  int addConstraint(constraint *c);
  int removeConstraint(constraint *c);
  
  //////////////////////////////
  // dynamics
  //////////////////////////////
  int computeAccelerationFromTorque(double *state,
				    double *stateDot,
				    int &appliedImpulse);
  int setAccelerationFromCommand(double *stateDot);

  //////////////////////////////
  // control-related stuff
  //////////////////////////////

  double maxDt(void) { return _maxDt; }
  int commandUsesDt(void);

  int checkTimers(double currentTime, double &nextTime);
  int updateComponents(double currentTime, int &violated, int shortCircuit); 
  virtual int saveConstraintForces(void);  
  virtual int checkViolations(void);

  static int setMechParent(mechanism *m, mechanism *newParent, 
			   constraint *ignore);
  
  void printDynamics(int printValue) const;
};


//////////////////////////////////////////////////////////////////////
//
// dynoComponent - object that gets updated every time step
//
//////////////////////////////////////////////////////////////////////
class dynoComponent : public synObject {
public:
  dynamicSystem *ds;

  dynoComponent(dynamicSystem *DS) {
    ds = DS;
    if (ds) ds->addComponent(this);
  }
  ~dynoComponent(void) {
    if (ds) ds->removeComponent(this);
  }

  virtual int update(int &violated, int shortCircuit) = 0;
};

//////////////////////////////////////////////////////////////////////
//
// dynoTimer - an object that gets called periodically during 
//   simulation
//
//////////////////////////////////////////////////////////////////////
class dynoTimer : public synObject {
public:
  typedef enum { CONTINUE, PAUSE, DELETE } timerAction;
  typedef int (*dynoTimerCallback)(void *userData, dynoTimer *tm,
				   double t, timerAction &action);

  dynamicSystem *ds;
  dynoTimerCallback cb;
  void *userData;
  int active;
  double dt;
  double nextTime;


  MAKE_COVER_FUNCTIONS_NO_CONS(dynoTimer);
  DECLARE_PARENT_CLASS(synObject);

  dynoTimer(dynamicSystem *Ds, dynoTimerCallback CB, double Dt,
	    void *UserData) {
    ds = Ds;  cb = CB;  dt = Dt;  userData = UserData;  active = 1;
    if (ds) ds->addTimer(this);
  }
  virtual ~dynoTimer(void) {
    if (ds) ds->removeTimer(this);
  }

  virtual int doAction(double currentTime, timerAction &action);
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

int rotateTree(link *m);
int rotateTree2(link *m);

inline int joint::checkSignChanges(void) const {
  for (int i = 0; i < dim(); i++) {
    if (fabs(vel(i)) < vtol(i) || fabs(prevVel(i)) < 0) return 0;
    return vel(i)*prevVel(i) < 0 && (fabs(vel(i)) > 0.2*fabs(prevVel(i)));
  }
  return 0;
}

inline double &joint::torque(int jdim) { return mech->Ts->elem(offset); }
inline double joint::torque(int jdim) const { return mech->Ts->elem(offset); }

inline int mechanism::updateMassInverse(void) {
  if (inverseIsCurrent) return 0;
  inverse(Minv, M);
  inverseIsCurrent = 1;
  return 1;
}


  

#endif /* INCmechanism_h */

