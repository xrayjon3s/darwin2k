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

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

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
class dynoLimiter;
class dynoComponent;
class dynoTimer;

class mpoly;
class polyhedronFace;

//////////////////////////////////////////////////////////////////////
//
// connection class
//
//////////////////////////////////////////////////////////////////////

/**
 * connection class - a connection between 2 connectors.  
 * Connections can be fixed or moving, with moving connections belonging
 * to the derived class joint.  
 * When two parts are connected by a fixed connection,
 * the parts get merged into the same link; when the parts are
 * connected by a joint, the parts belong to separate links, connected 
 * by the joint.  Note that joints can also be fixed, which later allows 
 * the joint to be broken (links cannot be broken up, but two links 
 * connected by a fixed joint can be)  
 *
 * The frames on the two connectors are initially aligned when the
 * mechanism is created.
 */

class connection {
  friend assembly;
  friend connector;

  int processed;
public:

  /// the creator of the connection
  synObject *owner;

  /// an id, for use by the owner
  int id;

  /// the two connectors being connected
  connector *c0, *c1;

  /** constructor; returns 1 in error if there was a problem.
   * note that since the connectors keep track of the newly-created
   * connection, it is not necessary to independently create a 	
   * variable to keep track of the connection.
   */
  connection(connector *c1, connector *c2, int id, int &error,
	     synObject *owner = NULL);

  /// destructor
  virtual ~connection(void) {}
  
  /// convenience function for determining class type
  virtual int isJoint(void) { return 0; }
};

/**
 * connector - a coordinate frame located on a part.
 * connectors easily allow parts to be aligned and attached to each other
 * by connectors.  each connector has an id, an associated part, and
 * a coordinate frame relative to the part's origin.  when connecting
 * two parts via their respective connectors, one part (the child) is
 * oriented so that its connector's frame is aligned to the frame
 * of the parent's connector.  a part may have any number of connectors.
 */
class connector {
  friend connection;
  friend assembly;
  connection *c;

  int setConnection(connection *C);

public:
  /// an identifier for the connector
  int id; 

  /// the part to which the connector is attached
  part *p;

  /// the position and orientation of the connector relative to the part
  tmatrix frame;

  /// constructor
  connector(void) {
    id = 0; c = NULL; p = NULL; 
  }

  /// constructor.  adds the connector to p's list of connectors
  connector(part *P, int ID = 0);
  ~connector(void);

  /// translates the frame by the specified vector
  void translate(double x, double y, double z) {
    frame[0][3] += x;
    frame[1][3] += y;
    frame[2][3] += z;
  }

  /// rotates the frame about the indicated axis, by the given angle
  void rotate(tmatrix::axis a, double angle) {
    frame = frame*tmatrix(a, angle);
  }

  /// sets the connector's frame to m
  void setFrame(tmatrix &m) {
    frame = m;
  }

  /// indicates whether the connector is connected to another connector
  int used(void) { return (c ? 1 : 0); }

  /// breaks a connection between connectors
  void clearConnection(void);

  /// access method; returns 1 if processed
  int wasProcessed(void) { return c->processed; }

  /// returns the connection; may be null
  connection *getConnection(void) { return c; }

  /// returns the connector on the other side of the connection, if any
  connector *getOtherConnector(void) {
    if (c) {
      if (c->c0 != this) return c->c0;
      else return c->c1;
    } else return NULL;
  }

  /// returns the part on the other side of the connection, if any
  part *getOtherPart(void) {
    if (c) {
      if (c->c0 != this) return c->c0->p;
      else return c->c1->p;
    } else return NULL;
  }

  /// returns the current location of the connector in world coordinates
  inline triple computePosition(void);
};


//////////////////////////////////////////////////////////////////////
// 
// polyhedronFace - polygon + appearance properties; used by mpoly
//
//////////////////////////////////////////////////////////////////////
/**
 * polyhedronFace - polygon representation used by the mpoly class.
 * A polyhedronFace represents a single face of a polyhedron.  It
 * is an indexed representation: rather than storing the vertices
 * themselves, the index of each vertex (in the mpoly's array of
 * vertices) is stored.  The indices should be ordered counter-clockwise
 * when looking at the face from outside the mpoly.  The vertices
 * should be coplanar; don't count on anything if they're not.
 *
 * For convenience, each face has several members associated with 
 * the face's appearance: 
 * - color: an array of 3 floats for RGB color information
 * - appearance: a generic (void) pointer for other
 *   appearance: data (e.g. material properties)  
 * - narr: a pointer to an array of surface normals; this may be NULL,
 *   indicating that the computed normal should be used, or it 
 *   can point to an array of npts surface normals, one per vertex.
 */
class polyhedronFace {
  friend mpoly;
  friend link;
  int computeIntersection(const double x, const double y, double *z);

public:
  /// bounds on the polyhedronFace's vertices; used by process
  triple min, max;

  /// the face's normal; computed by process
  triple n;

  /// distance from the origin; computed by process
  double d;

  /// the mpoly owning the face
  mpoly *mp;

  /// the number of vertices in the face
  int npts;

  /** indices into mp->pts indicating which vertices are used by the
   * face.  vertices should be ordered counter-clockwise when viewed
   * from the outside of the polyhedron.
   */
  int *indices;

  /// an array of normals, one per vertex; can be NULL, in which case n is used
  triple *narr;

  /// used by process
  double zinv;

  /// 1 if the face should not be displayed
  unsigned char noDisplay;

  /// RGB color of the face, 
  float color[3];

  /// other appearance data
  void *appearance;

  /// constructor
  polyhedronFace(void) { 
    mp = NULL; indices = NULL; narr = NULL; noDisplay = 0;
    appearance = NULL;
  }

  /// destructor
  ~polyhedronFace(void) { 
    if (indices) delete [] indices; 
    if (narr) delete [] narr;
  }

  /// computes the plane equation (n, d, and zinv)
  int process(mpoly *MP);

  /// copies the color information from Color to color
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
 * mpolys are used for several purposes:
 * - for computing inertial properties of a link
 * - for checking collisions between objects
 * - for display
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

typedef enum { DEFAULT, BOUNDING, DISPLAY } mpolyType;


//////////////////////////////////////////////////////////////////////
//
// part class declaration
//
//////////////////////////////////////////////////////////////////////
/**
 * Parts are the basic building blocks from which links are made.
 * each part has a number of connectors through which it can be connected 
 * to other parts.  All of the parts in a link are connected in a tree,
 * with connections between parts formed by objects of the connection
 * class.  All parts within a link are rigidly attached to each other.
 * Parts also contain descriptions of their geometry:
 * a list of mpoly objects (mpolyList) is used for computing inertial
 * properties, an optional list of mpolys for bounding geometry (bpolyList),
 * and an optional list of mpolys for display geometry (dpolyList).
 */
class part {
public:
  /// root of part tree for parts belonging to the same link.
  part *root;                      

  /**
   * the parent part.  if this part is the parent for the tree, 
   * then parent should be NULL.
   */
  part *parent;     

  /// list of child parts
  ptrList *children;    

  /// connector to the parent part; NULL if this part is the parent
  connector *parentConnector;

  /// a list of the part's connectors
  ptrList *connectors;

  /// list of polyhedra used for computing inertial properties
  ptrList *mpolyList;                 

  /// list of polyhedra that bound the part; used for checking collisions
  ptrList *bpolyList;          

  /// list of polyhedra used for display purposes
  ptrList *dpolyList;           

  /// assembly to which the part belongs
  assembly *as;                    

  /// the link to which the part belongs
  link *l;                         
  
  /// a matrix transforming part to link coordinates
  tmatrix toOrigin;                

  /// the name of the part; can be NULL
  const char *name;          

  /// the owner of the part
  synObject *owner;
                                    
  /// constructor
  part(void);

  /// destructor
  ~part(void);
  

  //##############################
  /// @name normal mpoly methods 
  //##############################
  //@{

  /// adds an mpoly
  void addMPoly(mpoly *mp) { mpolyList->addPtr(mp); }

  /// adds a ptrlist of mpolys
  void addMPolyList(ptrList *p) { mpolyList->merge(p); }

  //@}


  //##############################
  ///@name display mpoly methods 
  //##############################
  //@{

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


  //##############################
  /// @name bounding mpoly methods 
  //##############################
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

  //##############################
  /// @name convenience methods
  //##############################
  //@{

  /// returns the number of connectors the part has
  int numConnectors(void) const { return connectors->n; }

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

  //##############################
  /// @name coordinate transformation
  //##############################
  //@{

  /// converts the given point from part to link coordinates
  inline triple convertToLinkCoords(const triple &partCoord) {
    return toOrigin*partCoord;
  }

  /// converts the given point from part to world coordinates
  inline triple convertToWorldCoords(const triple &partCoord);

  /// convertst the given quaternion from part to link coordinates
  quaternion convertToLinkCoords(quaternion &partQ);

  //@}

};



typedef int (*svalCreationCallback)(synObject *owner, joint *jt);

//######################################################################
//
// joint class
//
// invariants: l1's parent is l0, and l1's parentJoint is this
//
//######################################################################

/**
 * joint - a connection between links.
 * Links in a mechanism are connected by joints.  Joints are usually
 * movable, so that links may move relative to one others; however,
 * to allow mechanism to split and joint without breaking individual
 * links, a fixed joint can also be used to attach two links.
 *
 * Joints are a subclass of connection, and are significantly more
 * complex: they can create dynamic equations arising from their motion;
 * can compute the relative pose between links based on the joint
 * position variables; contain compute a jacobian, transforming
 * joint to cartesian velocity; and have properties such as dry friction,
 * viscous friction, and inertia for each degree of freedom, used for
 * computing the equations of motion for a mechanism.
 *
 * Joints may have any number of degrees of freedom (DOFs), but the number
 * of DOFs cannot change over time.  (Well, it can, but I won't guaruntee
 * things will work right.)  There are several built-in joint types:
 * fixed, prismatic, revolute, planar, and other.  (Naturally, 'other'
 * joints don't do a whole lot right now.)  Prismatic joints cause
 * a translation along the joint's z axis, while revolute joints
 * cause a rotation about z.  planar joints rotate about z and 
 * translate along x and y, while fixed joints do nothing at all.
 * joints may have limits along each degree of freedom, as indicated
 * by the limits[], min, and max members.
 *
 * Many members of the joint class are exposed for use by user programs;
 * however, most of these should not actually be changed by users.
 */
class joint : public connection {
  friend link;
  friend mechanism;
  friend dynamicSystem;
  friend assembly;
protected:
  int _dim;
  char *locked;

public:
  /**
   * indicates joint type:
   * FIXED - the two links are rigidly attached.
   * PRISMATIC - the two 
   */
  typedef enum { FIXED, PRISMATIC, REVOLUTE, PLANAR, OTHER } jointType;

  /** 
   * the two links connected by the joint. l0 is the parent of l1;
   * l1 is connected to l0 by l1->parentJoint, which is this.
   */
  link *l0, *l1;

  /// l1->pose = l0->pose*xform
  tmatrix xform;

  /// the type of joint
  jointType type;

  /// the mechanism to which the joint belongs
  mechanism *mech;

  /// the coordinate frames on l0 and l1, respectively
  tmatrix bframe0, bframe1;

  /// a callback for creating specialized dynamic equations
  svalCreationCallback svCallback;

  /// the origin of the joint
  triple origin;

  /// an array of triples, one per DOF, indicating the joint axes
  triple *axis;

  /// the sense of the joint; 1 = normal, 0 = swapped frames.
  int sense;

  /// when allocated, limit[i] indicates whether the ith DOF has limits
  char *limits;

  /** joint limits; min(i) and max(i) determine the range of the
   * i'th DOF when limits[i] = 1, and are ignored otherwise.
   */
  vector min, max;        

  /// the current position of each DOF
  vector pos;             

  /// the current velocity of each DOF
  vector vel;            
  
  /// a velocity tolerance for each DOF; velocity < vtol considered to be 0
  vector vtol;             

  /// the previous velocity of each DOF; reserved
  vector prevVel;         

  //##############################
  /** @name dynamic properties.
   * These variables are incorporated into a joint's dynamic equations,	
   * and thus must be set before createEquations() is called.  For
   * reference, createEquations() is called by mechanism::createEquations(),
   * which in turn is called (eventually) by dynamicSystem::stepForward.
   * So, make sure these variables are set before taking the first
   * simulation time step.
   */ 
  //##############################
  //@{

  /**
   * the actuator inertia for each DOF; < 0 -> disabled.
   * affects joint torque by adding inertia(i)*acceleration(i).
   */
  vector inertia;         

  /**
   * dry (sliding) friction; < 0 -> disabled.  the dry frictional force
   * for the i'th DOF is dryFriction(i)*sgn(vel(i)).
   */
  vector dryFriction;     

  /**
   * viscous friction; < 0 -> disabled.  the viscous frictional force
   * for the i'th DOF is viscousFriction(i)*vel(i).
   */
  vector viscousFriction; 

  /// summed dry + viscous friction; used internally
  vector friction;        

  //@}

  //##############################
  /// @name bookkeeping members - these should not be changed by users
  //##############################
  //@{

  /// starting offset in dyn. eqns  
  int offset;                  

  /// position in mechanism's list of joints 
  int idx;                     

  /// index for owner's use
  int ownerIdx;                

  /// indicates whether the joint's matrix is updated
  char matrixCurrent;

  //@}


  //##############################
  // dynamic equations 
  //##############################
  /** @name dynamic equations
   * don't mess with these unless you really
   * know what you're doing or are interested in wacky results.
   */

  //@{

  /** an array of svals for joint torque equations.
   * the coefficients of torqueS[i] go into the (i+offset) row
   * of the mechanism's M and V matrices, respectively.
   */
  svScalarResult **torqueS;

  /** an array of svals for joint acceleration variables.
   * accS[i] represents the (i+offset) entry in the mechanism's 
   * acceleration vector.
   */
  svScalar **accS;

  /// the force applied by the joint, from l0 to l1
  svTripleResult *f;

  /// the moment applied by the joint, from l0 to l1
  svTripleResult *n;

  /// vector from previous joint origin to this one
  triple p;

  /// vector from the joint origin to l1's c.o.m.
  triple pc;          

  /// various inertial terms for vDot
  triple vDotTerms;

  /// various inertial terms for omegaDot
  triple omegaDotTerms;

  /// various inertial terms for vcDot
  triple vcDotTerms;
  //@}
  
  //##############################
  // methods
  //##############################

  joint(connector *c1, connector *c2, int ID, jointType t,
	int &error, synObject *Owner, svalCreationCallback cb = NULL);
  ~joint(void);

  /// returns the dynamic equation coefficients for the i'th DOF
  virtual const double *getCoefficients(int i);

  /// returns dimension (or number of DOFs) of the joint
  virtual int dim(void) const { return _dim; }

  /// returns 1 for joints, 0 for connectors
  virtual int isJoint(void) { return 1; }

  /// locks or unlocks the indicated DOF
  virtual int setLock(int jdim, int newStatus);

  /// returns 1 if the indicated DOF is locked, or 0 if not
  virtual int isLocked(int jdim) const { return locked && locked[jdim]; }

  /// returns a string containing name the joint's type
  virtual const char *typeName(void) const;

  /// returns 1 if the indicated DOF has limits
  int useLimits(int i) {
    return limits ? limits[i] : 0;
  }

  /** kinematically enforces joint limits.
   * This method should only be used with kinematic simulation.
   * Returns the number of DOFs that were modified in 'modified'
   */
  int enforceLimits(int &modified);

  /// computes the joint's effect on the given world point.
  virtual int computeJacobian(const triple &worldPt, matrix &J,
			      int rowOffset, int columnOffset);

  /// returns 1 if any DOFs have changed velocity
  inline int checkSignChanges(void) const;

  /** prints the dynamic equations.  if printValue is 1, then
   * the equations' numeric values will be printed; otherwise,
   * more symbolic information is displayed
   */
  virtual void printDynamics(int printValue) const;

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double &torque(int jdim);

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double torque(int jdim) const;

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double &acc(int jdim);

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double acc(int jdim) const;

  /// copies vel to prevVel, enabling checking for zero crossings
  void saveSignState(void) { prevVel = vel; }

protected:
  int init(mechanism *Mech);
  virtual int swapLinks(void);
  virtual int updateMatrix(void);
  virtual int updateWorldState(void);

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

/**
 * The ownerSegment keeps track of a contiguous block of parts that
 * all have the same owner 'm'.  The connectors delineating the block	
 * are stored in the ptrList 'connectors'.
 */
class ownerSegment {
public:
  /// the owner of the parts in the segment
  synObject *m;

  /// a list of connectors delineating the segment
  ptrList connectors;

  /// constructor
  ownerSegment(synObject *_m) { m = _m; }

  /// convenience method for getting connectors
  connector *getConnector(int i) { return (connector *)(connectors.list[i]); }
};


//######################################################################
//
// link class
//
//######################################################################
/**
 * The link class represents rigid bodies, either freely-moving or
 * part of a mechanism.  In a mechanism, links are connected by
 * joints into a tree structure.  Closed-chain mechanisms may be 
 * created by adding further constraints between links.  
 * Links are composed of parts, and can compute their inertial properties
 * from the list of polyhedra (and their densities) in their parts.
 * The parts in a link are also connected in a tree, and the root part
 * of the tree shares the same coordinate system as the link.
 */

class link {
  friend joint;
  friend mechanism;
  friend assembly;
  friend dynamicSystem;
  void recursePartGraph(part *p, ownerSegment *ms, ptrHash *v);
  void updateParentTransform(void);
  void setOriginPose(tmatrix &m);

public:

  /// the world-space location of the link's center of mass
  triple x;

  /// the orientation of the link
  quaternion Q;

  /// the orientation of the link as a 3x3 rotation matrix; corresponds to Q
  matrix r;

  /// the current velocity of the link's center of mass
  triple v;

  /// the current angular velocity of the link
  triple omega;

  /// the body-space inertia matrix for the link
  matrix Ibody;

  /// the inverse of Ibody
  matrix IbodyInv;

  /// the link's center-of-mass, in link coordinates
  triple com;

  /// the link's world-space inertia matrix
  matrix I;

  /// the inverse of the link's world-space inertia matrix
  matrix Iinv;

  /// the mass of the link
  double mass;

  /// an optional name for the link; may be NULL
  const char *name;

  /// a matrix converting from the link's coordinate system to its parent's
  tmatrix toParent;

  /// the index of the link in the mechanism's list of links
  int idx;

  /// the parent link
  link *parent;

  /// the joint connecting the link to its parent; NULL if the link is a root.
  joint *parentJoint;

  /// the mechanism of which the link is a part
  mechanism *mech;

  /// an object used for collision detection
  cdBody *cdb;

  //##############################
  /// @name Lists
  //##############################
  //@{

  /// list of child links
  ptrList *children;

  /// list of parts composing the link
  ptrList *parts;

  /// list of joints (including parentJoint) connected to the link
  ptrList *joints;

  /// mpolys representing the physical form of the link
  ptrList *mpolyList;    

  /// mpolys used for collision detection
  ptrList *bpolyList;    

  /// mpolys used for display
  ptrList *dpolyList;    

  /// a list of ownerSegments for the link
  ptrList *msegs;     
  //@}

  //########################################
  /// @name Dynamics-related members
  //########################################
  //@{

  /// the sum of external forces applied to the link; see also applyForce
  triple Fext;

  /// the sum of external moments applied to the link; see also applyForce
  triple Next;     

  /// the sum of inertial forces and forces applied to child links
  svTripleResult *FS;

  /// the sum of inertial moments and moments applied to child links
  svTripleResult *NS;

  /// the acceleration of the link's center of mass
  svTripleResult *vcDotS;

  /// the acceleration of the link's parent joint
  svTripleResult *vDotS;

  /// the angular acceleration of the link
  svTripleResult *omegaDotS;

  /// other terms that don't depend on acceleration
  triple inertialGunk;
  //@}

  //########################################
  // methods
  //########################################

  /// constructor
  link(void);

  /// destructor
  ~link(void);

  /// returns the pose of the link's origin in m
  void getOriginPose(tmatrix &m);

  /// adds an mpoly of the indicated type
  int addMPoly(mpoly *mp, mpolyType whichType = DEFAULT);

  /** adds an mpoly of the indicated type, transforming first
   * by m.  Note: this modifies mp
   */
  int addMPoly(mpoly *mp, const tmatrix &m, mpolyType whichType = DEFAULT);

  /// computes surface normals and inertial properties
  int processPolyGeometry(void);

  /// prints the dynamic equations for the link
  int printDynamics(int printValue) const;

  /** adds a force applied at the point pt (in world cooredinates) to
   * Fext, and the corresponding moment to Next.
   */
  void addForce(const triple &f, const triple &pt) {
    Fext += f;
    Next += (pt - x) ^ f;
  }

  /** adds a force applied at the point pt (in world cooredinates) to
   * Fext, and the sum of n and the corresponding moment to Next.
   */
  void addForce(const triple &f, const triple &n, const triple &pt) {
    Fext += f;
    Next += n + ((pt - x) ^ f);
  }

  /// adds the supplied moment to Next
  void addMoment(const triple &n) {
    Next += n;
  }

  /// transforms pt from link to world coordinates
  triple T(const triple &pt) {
    return (Q*(pt-com)*~Q) + x;
  }

  /// transforms pt from world to link coordinates
  triple Tinv(const triple &pt) {
    return (~Q*(pt-x)*Q) + com;
  }

  /// returns the world-space velocity of the point
  triple Tdot(const triple &pt) {
    return v + omega ^ (pt - x);
  }

  /// transforms a direction vector from link to world coordinates
  triple Tdir(const triple &dir) {
    return Q*dir*~Q;
  }

  //########################################
  /// @name convenience functions	
  //########################################
  //@{
  
  /// returns the i'th part
  part *getPart(int i) { return (part *)(parts->list[i]); }

  /// returns the i'th joint
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }

  /// returns the i'th child link
  link *getChild(int i) { return (link *)(children->list[i]); }

  const part *getPart(int i) const { return (part *)(parts->list[i]); } 
  const joint *getJoint(int i) const { return (joint *)(joints->list[i]); }
  const link *getChild(int i) const { return (link *)(children->list[i]); }

  /// returns the i'th mpoly
  mpoly *getMPoly(int i) { 
    return (mpoly *)(mpolyList->list[i]); 
  }

  /// returns the i'th bounding poly
  mpoly *getBPoly(int i) { 
    return (mpoly *)(bpolyList->list[i]); 
  }

  /// returns the i'th display poly
  mpoly *getDPoly(int i) { 
    return (mpoly *)(dpolyList->list[i]); 
  }

  /// returns the i'th owner segment
  ownerSegment *getOwnerSegment(int i) { 
    return (ownerSegment *)(msegs->list[i]); 
  }

  /// returns the number of mpolys
  int numPolys(void) const { return mpolyList->n; }
  //@}


protected:
  void createGeometryFromParts();
  void groupOwnerSegments(void);
  int computeInertials(void);

  int allocateEquations(int size);
  int freeEquations(void);
  int createEquations(void);
  int evaluateEquations(int onlyConst = 0);
  int setDynamicValues(void);
  static int computeIntersections(ptrList *mpolyList, ptrList *intersections,
				  double x, double y);
};




//######################################################################
//
/// mechanism class
//
// Note that parent mechanisms keep track of the constraints and
// velocity for the any child mechanisms
//
//######################################################################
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
  int rootDOFs;          // DOFs in the root link 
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
  int computeBaseJacobian(const triple &worldPt, matrix &J,
			  int rowOffset, int columnOffset);

  //##############################
  // dynamics
  //##############################
  int computeAccelerationFromTorque(double *state,
				    double *stateDot,
				    int &appliedImpulse);
  int setAccelerationFromCommand(double *stateDot);
  int getState(double *state, double *stateDot);
  int setState(double *state, double *stateDot);
  int updateSystemVelFromMech(void);
  int updateMechFromSystemVel(void);

  //##############################
  // convenience functions
  //##############################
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
  //##############################
  // dynamics stuff - used
  // by dynamicSystem
  //##############################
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
  static int rotateTree2(link *m);
};


//######################################################################
//
// assembly methods
//
//######################################################################

/** assemblies are groups of parts linked together by connections.  
 * assemblies are used for representing both small pieces (such as joints
 * and links) and complete mechanisms.  The assembly class is primarily 
 * used as a temporary class for creating mechanisms.  When it is deleted,
 * it does not delete any objects it references (such as parts, links, 
 * or joints)
 */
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

private:
  static int rotateTree(link *m);
  static void connectChildren(part *p);
  static void setBodyPoses(part *p);
};


//######################################################################
//
// dynamicSystem
//
//######################################################################
/** container class for multiple mechanisms, influences, and other
 * simulation objects.
 */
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
  ptrList limiters;
  ptrList components;

  //##############################
  // external interface
  //##############################
  dynamicSystem(void);
  ~dynamicSystem(void);

  int reset(void);

  int setMode(systemMode newMode) { mode = newMode; return 1; }
  int getMode(void) { return mode; }
  int useDynamics(void) { return mode == DYNAMIC; }

  /** adds a mechanism to the system.  
   * The mechanism will be deleted by the system if it is not removed before
   * the system is deleted. */
  int addMechanism(mechanism *mech);

  int removeMechanism(mechanism *mech);

  /** Adds an influence to the system.  
   * The influence will be deleted by the system if it is not removed before
   * the system is deleted. */
  int addInfluence(influence *inf);

  int removeInfluence(influence *inf);

  /** adds a limiter to the system.  
   * The limiter will be deleted by the system if it is not removed before
   * the system is deleted. */
  int addLimiter(dynoLimiter *lim);
  int removeLimiter(dynoLimiter *lim);

  /** adds a timer to the system.  
   * The timer will be deleted by the system if it is not removed before
   * the system is deleted. */
  int addTimer(dynoTimer *timer);
  int removeTimer(dynoTimer *timer);

  /** adds a dynoComponent to the system.  
   * The dynoComponent will be deleted by the system if it is not removed 
   * before the system is deleted. */
  int addComponent(dynoComponent *comp);
  int removeComponent(dynoComponent *comp);

  int getState(double *state);
  int setState(double *state);

  double currentTime(void) { return _currentTime; }
  double stepForward(double dt, int *error = NULL);
  dynoSolver *getSolver(void) const { return solver; }

  //##############################
  // convenience functions
  //##############################
  int numMechs(void) const { return mechs.n; }
  int numParents(void) const { return parentMechs.n; }
  int numInfluences(void) const { return influences.n; }
  int numTimers(void) const { return timers.n; }
  int numLimiters(void) const { return limiters.n; }
  int numComponents(void) const { return components.n; }

  mechanism *getMech(int i) { return (mechanism *)(mechs(i)); }
  mechanism *getParent(int i) { return (mechanism *)(parentMechs(i)); }
  influence *getInfluence(int i) { return (influence *)(influences(i)); }
  dynoTimer *getTimer(int i) { return (dynoTimer *)(timers(i)); }
  dynoLimiter *getLimiter(int i) { return (dynoLimiter *)(limiters(i)); }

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
  
  const dynoLimiter *getLimiter(int i) const { 
    return (dynoLimiter *)(limiters(i)); 
  }
  
  const dynoComponent *getComponent(int i) const { 
    return (dynoComponent *)(components(i)); 
  }

protected:
  //##############################
  // state & equations
  //##############################
  int createEquations(void);            
  int evaluateEquations(int onlyConst = 0); 
  int countDOFs(void);         

  //##############################
  // constraints & bookkeeping
  //##############################
  int addConstraint(constraint *c);
  int removeConstraint(constraint *c);
  
  //##############################
  // dynamics
  //##############################
  int computeAccelerationFromTorque(double *state,
				    double *stateDot,
				    int &appliedImpulse);
  int setAccelerationFromCommand(double *stateDot);

  //##############################
  // control-related stuff
  //##############################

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


//######################################################################
//
// dynoComponent - 
///  object that gets updated every time step
//
//######################################################################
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


//######################################################################
//
// dynoTimer - 
///   an object that gets called periodically during simulation
//
//######################################################################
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

inline int joint::checkSignChanges(void) const {
  for (int i = 0; i < dim(); i++) {
    if (fabs(vel(i)) < vtol(i) || fabs(prevVel(i)) < 0) return 0;
    return vel(i)*prevVel(i) < 0 && (fabs(vel(i)) > 0.2*fabs(prevVel(i)));
  }
  return 0;
}

inline double &joint::torque(int jdim) { return mech->Ts->elem(offset); }
inline double joint::torque(int jdim) const { return mech->Ts->elem(offset); }
inline double &joint::acc(int jdim) { 
  return mech->systemAcc->elem(offset); 
}
inline double joint::acc(int jdim) const { 
  return mech->systemAcc->elem(offset);
}

inline int mechanism::updateMassInverse(void) {
  if (inverseIsCurrent) return 0;
  inverse(Minv, M);
  inverseIsCurrent = 1;
  return 1;
}


  

#endif /* INCmechanism_h */

