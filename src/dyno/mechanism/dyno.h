//######################################################################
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
// CVS ID:
//   $Id: dyno.h,v 1.87 2002/07/24 20:13:19 xrayjones Exp $
//
// Change history:
//   $Log: dyno.h,v $
//   Revision 1.87  2002/07/24 20:13:19  xrayjones
//   Minor updates
//
//   Revision 1.86  2002/03/02 17:31:24  xrayjones
//   Fixing impulse stuff for featherstone dynamics
//
//   Revision 1.85  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.84  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.83  2002/02/23 23:16:19  xrayjones
//   Got matrix slice stuff working
//
//   Revision 1.82  2002/02/21 17:02:23  xrayjones
//   Adding stuff for featherston+constraints
//
//   Revision 1.81  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
//   Revision 1.80  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.79  2002/02/11 01:14:18  xrayjones
//   Adding stuff for Featherstone dynamics algorithm
//
//   Revision 1.78  2002/01/31 17:02:09  xrayjones
//   Added link::TinvDir
//
//   Revision 1.77  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.76  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.75  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/** @name dyno.h
 * @memo Core classes for the dyno library.
 * @doc This file declares the core classes used by the dyno library.  Other
 * related classes (such as dynoConstraints and dynoObjects) are declared
 * in several other files, listed under 'See also' below.
 * @see dynoUser.h
 * @see dynoSolver.h
 * @see dynoConstraint.h
 * @see dynoInfluence.h
 * @see dynoCollision.h
 * @see dynoSvals.h
 */

//@{

#ifndef INCmechanism_h
#define INCmechanism_h

#include <unordered_set>
#include <memory>
#include <vector>

#ifdef D2K_INTERNAL
#include <synObject.h>
#include <containers.h>
#include <mathClasses.h>
#include <slices.h>
#else
#include <darwin2k/synObject.h>
#include <darwin2k/containers.h>
#include <darwin2k/mathClasses.h>
#include <darwin2k/slices.h>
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
class ownerSegment;
class mechanism;
class dynoObject;
class dynoInfluence;
class dynoLimiter;
class dynoComponent;
class dynoTimer;
class paramParser;

class mpoly;
class polyhedronFace;
class linkForceRecord;

//######################################################################
//
// connection class
//
//######################################################################

/**
 * connection class - a connection between 2 connectors.
 * Connections can be fixed or moving, with moving connections belonging
 * to the derived class joint.
 * When two parts are connected by a fixed connection,
 * the parts get merged into the same link; when the parts are
 * connected by a joint, the parts belong to separate links, connected
 * by the joint.  Note that joints can also be fixed, which later allows
 * the joint to be broken (links cannot be broken up, but two links
 * connected by a fixed joint can be).
 * The frames on the two connectors are initially aligned when the
 * mechanism is created.
 * Use create() to make connections.  The two connectors share the ownership
 * of the connection, which is deleted with the first of them.
 */

class connection {
  friend class link;
  friend class assembly;
  friend class mechanism;
  friend class connector;

 protected:
  int processed;

  connection(connector *c0, connector *c1, int id, synObject *owner);

  /// returns 1 if both connectors exist and are free
  static int canConnect(connector *c0, connector *c1);

  /// gives the connection to its connectors
  static void setConnection(std::shared_ptr<connection> c);

  inline void swapConnectors(void);

 public:
  /// the creator of the connection
  synObject *owner;

  /// an id, for use by the owner
  int id;

  /// the two connectors being connected
  connector *c0, *c1;

  /// force exerted on part1 (c1) by part0 (c0); computed automatically
  triple fc;

  /// moment exerted on part1 (c1) by part0 (c0); computed automatically
  triple nc;

  /** connects two connectors, which own the new connection.  If one of them
   * is already in use, sets error to 1 and returns NULL. */
  static connection *create(connector *c0, connector *c1, int id, int &error,
                            synObject *owner = NULL);

  /// destructor
  virtual ~connection(void) {}

  /// convenience function for determining class type
  inline virtual int isJoint(void) { return 0; }
};

//######################################################################
//
// connector class
//
//######################################################################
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
  friend class link;
  friend class connection;
  friend class assembly;
  friend class mechanism;
  // shared with the other connector
  std::shared_ptr<connection> c;

 public:
  /// an identifier for the connector
  int id;

  /// the part to which the connector is attached
  part *p;

  /// the position and orientation of the connector relative to the part
  tmatrix frame;

  /// constructor.  Use part::addConnector() to add a connector to a part.
  connector(part *P, int ID);
  ~connector(void);

  /// translates the frame by the specified vector
  inline void translate(double x, double y, double z) {
    frame[0][3] += x;
    frame[1][3] += y;
    frame[2][3] += z;
  }

  /// rotates the frame about the indicated axis, by the given angle
  inline void rotate(tmatrix::axis a, double angle) {
    frame = frame * tmatrix(a, angle);
  }

  /// sets the connector's frame to m
  inline void setFrame(tmatrix &m) { frame = m; }

  /// indicates whether the connector is connected to another connector
  inline int used(void) { return (c ? 1 : 0); }

  /// breaks a connection between connectors
  void clearConnection(void);

  /// access method; returns 1 if processed
  inline int wasProcessed(void) { return c->processed; }

  /// returns the connection; may be null
  inline connection *getConnection(void) { return c.get(); }

  /// returns the connector on the other side of the connection, if any
  inline connector *getOtherConnector(void) {
    if (c) {
      if (c->c0 != this)
        return c->c0;
      else
        return c->c1;
    } else
      return NULL;
  }

  /// returns the part on the other side of the connection, if any
  inline part *getOtherPart(void) {
    if (c) {
      if (c->c0 != this)
        return c->c0->p;
      else
        return c->c1->p;
    } else
      return NULL;
  }

  /// returns the current location of the connector in world coordinates
  inline triple computePosition(void);

  /// returns the direction of the indicated axis in world coords
  inline triple computeAxis(int which);

  /// returns the current location of the connector in link coordinates
  inline triple computeLinkPosition(void);

  /// returns the direction of the indicated axis in link coords
  inline triple computeLinkAxis(int which);
};

//######################################################################
//
// polyhedronFace - polygon + appearance properties; used by mpoly
//
//######################################################################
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
 * the face's appearance: <ul>
 * <li> color: an array of 3 floats for RGB color information
 * <li> appearance: a generic (void) pointer for other
 *   appearance: data (e.g. material properties)
 * <li> narr: a pointer to an array of surface normals; this may be NULL,
 *   indicating that the computed normal should be used, or it
 *   can point to an array of npts surface normals, one per vertex.
 * </ul>
 */
class polyhedronFace {
  friend class mpoly;
  friend class link;
  int computeIntersection(const double x, const double y, double *z);

 public:
  /// the face's normal; computed by process
  triple n;

  /// distance from the origin; computed by process
  double d;

  /// the mpoly owning the face
  mpoly *mp;

  /** indices into mp->pts indicating which vertices are used by the
   * face.  vertices should be ordered counter-clockwise when viewed
   * from the outside of the polyhedron.
   */
  std::vector<int> indices;

  /// normals, one per vertex; can be empty, in which case n is used
  std::vector<triple> narr;

  /// used by process
  double zinv;

  /// 1 if the face should not be displayed
  unsigned char noDisplay;

  /// RGB color of the face,
  float color[3];

  /// other appearance data
  void *appearance;

  /// constructor
  inline polyhedronFace(void) {
    mp = NULL;
    noDisplay = 0;
    d = 0;
    zinv = 0;
    appearance = NULL;
  }

  /// computes the plane equation (n, d, and zinv)
  int process(mpoly *MP);

  /// copies the color information from Color to color
  inline void setColor(const float *Color) {
    bcopy(Color, color, 3 * sizeof(float));
  }
};

//######################################################################
//
// mpoly - polyhedron + material properties
//
//######################################################################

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
  /// the vertices
  std::vector<triple> pts;

  /// the faces
  std::vector<polyhedronFace> faces;

  /// the density of the mpoly; used for inertial calculations
  double density;

  /// the part to which the mpoly belongs
  part *p;

  /// a flag indicating whether process() has been called yet
  unsigned char processed;

  /// constructor
  inline mpoly(void) {
    density = 0;
    processed = 0;
    p = NULL;
  }

  /// copy constructor - makes a copy of all of other's arrays
  mpoly(const mpoly &other);

  mpoly &operator=(const mpoly &other) = delete;

  /// computes normals and other information for each polyhedronFace
  int process(void);

  /// transforms the mpoly's coordinates (both vertices and face normals)
  void transform(const tmatrix &m);

  /// sets polyhedronFace::appearance for each face
  void setAppearance(void *app);

  /// set polyedronFace::color for each face, copying Color's contents.
  void setColor(const float *Color);
};

/** Enumerates the different uses of mpolys.
 * <ul>
 * <li> DEFAULT - for inertial calculations.  Also used for bounding geometry
 * and display if no mpolys are explicitly specifed for those purposes.
 * <li> BOUNDING - the mpoly should be used for collision detection
 * <li> DISPLAY - the mpoly should be used for display purposes.
 *</ul>
 */
enum mpolyType { DEFAULT, BOUNDING, DISPLAY };

//######################################################################
//
// part class declaration
//
//######################################################################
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
  std::vector<part *> children;

  /// connector to the parent part; NULL if this part is the parent
  connector *parentConnector;

  /// a list of the part's connectors
  std::vector<std::unique_ptr<connector>> connectors;

  /// list of polyhedra used for computing inertial properties
  std::unique_ptr<std::vector<std::unique_ptr<mpoly>>> mpolyList;

  /// list of polyhedra that bound the part; used for checking collisions
  std::unique_ptr<std::vector<std::unique_ptr<mpoly>>> bpolyList;

  /// list of polyhedra used for display purposes
  std::unique_ptr<std::vector<std::unique_ptr<mpoly>>> dpolyList;

  /// assembly to which the part belongs
  assembly *as;

  /// the link to which the part belongs
  link *l;

  /// a matrix transforming part to link coordinates
  tmatrix toLink;

  /// center of mass of the part, in link coords
  triple com;

  /// mass of the part
  double mass;

  /// inertia matrix in link coords
  matrix3 Ibody;

  /// linked list of force records associated with the part; managed by link
  linkForceRecord *frecs;

  /** the name of the part; can be NULL, and will *not* be deleted by
   * part::~part */
  const char *name;

  /// the owner of the part
  synObject *owner;

  /// an index that can be used by the owner
  int ownerIdx;

  /// constructor
  part(void);

  /// destructor
  ~part(void);

  //##############################
  /// @name normal mpoly methods
  //##############################
  //@{

  /// adds an mpoly
  inline void addMPoly(std::unique_ptr<mpoly> mp) {
    mp->p = this;
    mpolyList->push_back(std::move(mp));
  }

  /// adds a list of mpolys
  void addMPolyList(std::vector<std::unique_ptr<mpoly>> polys);

  //@}

  //##############################
  ///@name display mpoly methods
  //##############################
  //@{

  /// adds a single display mpoly
  inline void addDPoly(std::unique_ptr<mpoly> mp) {
    if (!dpolyList)
      dpolyList = std::make_unique<std::vector<std::unique_ptr<mpoly>>>();
    mp->p = this;
    dpolyList->push_back(std::move(mp));
  }

  /// explicitly allocates bpolyList
  inline void useDPolyList(void) {
    if (!dpolyList)
      dpolyList = std::make_unique<std::vector<std::unique_ptr<mpoly>>>();
  }

  /// adds display mpolys from a list
  void addDPolyList(std::vector<std::unique_ptr<mpoly>> polys);

  //@}

  //##############################
  /// @name bounding mpoly methods
  //##############################
  //@{

  /// explicitly allocates bpolyList
  inline void useBPolyList(void) {
    if (!bpolyList)
      bpolyList = std::make_unique<std::vector<std::unique_ptr<mpoly>>>();
  }

  /// adds a single bounding poly
  inline void addBPoly(std::unique_ptr<mpoly> mp) {
    if (!bpolyList)
      bpolyList = std::make_unique<std::vector<std::unique_ptr<mpoly>>>();
    mp->p = this;
    bpolyList->push_back(std::move(mp));
  }

  /// adds bounding mpolys from a list
  void addBPolyList(std::vector<std::unique_ptr<mpoly>> polys);

  //@}

  //##############################
  /// @name convenience methods
  //##############################
  //@{

  /// adds a connector with the given id, and returns it
  connector *addConnector(int id = 0);

  /// returns the number of connectors the part has
  inline int numConnectors(void) const { return isize(connectors); }

  /// returns the indicated connector
  inline connector *getConnector(int n) { return connectors[n].get(); }

  /// returns the connector with the given id, or NULL if not found
  inline connector *getConnectorById(int id) {
    for (int i = 0; i < isize(connectors); i++) {
      if (connectors[i]->id == id) {
        return connectors[i].get();
      }
    }
    return NULL;
  }

  /// returns the number of child parts
  inline int numChildren(void) const { return isize(children); }

  /// returns the ith child part
  inline part *getChild(int i) { return children[i]; }

  /// gets the ith mpoly
  inline mpoly *getMPoly(int i) { return (*mpolyList)[i].get(); }

  /// gets the ith bpoly.  note: bpolyList may be NULL; check first
  inline mpoly *getBPoly(int i) { return (*bpolyList)[i].get(); }

  /// gets the ith dpoly.   note: dpolys may be NULL; check first
  inline mpoly *getDPoly(int i) { return (*dpolyList)[i].get(); }

  //@}

  //##############################
  /// @name coordinate transformation
  //##############################
  //@{

  /// converts the given point from part to link coordinates
  inline triple convertToLinkCoords(const triple &partCoord) const {
    return toLink * partCoord;
  }

  /// converts the given point from part to world coordinates
  inline triple convertToWorldCoords(const triple &partCoord);

  /// converts the given direction vector from part to link coordinates
  inline triple convertDirectionToWorldCoords(const triple &partDir);

  /// converts the given direction vector from part to world coordinates
  inline triple convertDirectionToLinkCoords(const triple &partDir);

  /// converts the given quaternion from part to link coordinates
  quaternion convertToLinkCoords(quaternion &partQ);

  //@}

  // called by link::computeConnectionForces()
  int computeConnectionForces(const triple &linkVcDot,
                              const triple &linkOmegaDot, triple &pcn);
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
 *<p>
 * Joints are a subclass of connection, and are significantly more
 * complex: they can create dynamic equations arising from their motion;
 * can compute the relative pose between links based on the joint
 * position variables; contain compute a jacobian, transforming
 * joint to cartesian velocity; and have properties such as dry friction,
 * viscous friction, and inertia for each degree of freedom, used for
 * computing the equations of motion for a mechanism.
 * <p>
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
 * <p>
 * Many members of the joint class are exposed for use by user programs;
 * however, most of these should not actually be changed by users.
 *<p>
 * As with connections, the new operator should always be used to
 * create joints and the joints will be deleted by one of the parts
 * they're connected to, so the user doesn't need to retain a pointer
 * to the joint for memory management purposes.
 */
class joint : public connection {
  friend class link;
  friend class mechanism;
  friend class dynamicSystem;
  friend class assembly;

 protected:
  int _dim;
  std::vector<char> locked;

 public:
  /**
   * indicates joint type:
   * <ul>
   * <li>FIXED - the two links are rigidly attached.
   * <li>PRISMATIC - the two links translate along the joint's z axis
   * <li>REVOLUTE - the two links rotate about the joint's z axis
   * <li>PLANAR - the two links can translate along the joint's x and y
   * axes, and rotate about the z.
   * </ul>
   */
  enum jointType { FIXED, PRISMATIC, REVOLUTE, PLANAR, OTHER };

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

  /// the coordinate frame on l0
  tmatrix bframe0;

  /// the coordinate frame on l1
  tmatrix bframe1;

  /// a callback for creating specialized dynamic equations
  svalCreationCallback svCallback;

  /// the origin of the joint
  triple origin;

  /// an array of triples, one per DOF, indicating the joint axes
  std::vector<triple> axis;

  /// the sense of the joint; 1 = normal, 0 = swapped frames.
  int sense;

  /// when allocated, limit[i] indicates whether the ith DOF has limits
  std::vector<char> limits;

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

  /** determines whether velocity zero crossings should be detected.  This
   * is useful for improving stability when velocity-proportional joint
   * torques are being applied. */
  int checkSignChanges;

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
  std::vector<svScalarResult *> torqueS;

  /** an array of svals for joint acceleration variables.
   * accS[i] represents the (i+offset) entry in the mechanism's
   * acceleration vector.
   */
  std::vector<svScalar *> accS;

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

  /// spatial vector
  vector6 s;

  /// s.v. transpose of s
  vector6 st;

  //@}

  //##############################
  // methods
  //##############################

  /** connects two connectors with a joint, which the connectors own.  If one
   * of them is already in use, sets error to 1 and returns NULL. */
  static joint *create(connector *c0, connector *c1, int id, jointType t,
                       int &error, synObject *owner,
                       svalCreationCallback cb = NULL);

  /// constructor; use create() instead
  joint(connector *c0, connector *c1, int id, jointType t, synObject *owner,
        svalCreationCallback cb = NULL);
  ~joint(void);

  /// returns the dynamic equation coefficients for the i'th DOF
  virtual const double *getCoefficients(int i);

  /// returns dimension (or number of DOFs) of the joint
  inline virtual int dim(void) const { return _dim; }

  /// returns 1 for joints, 0 for connectors
  inline virtual int isJoint(void) { return 1; }

  /// locks or unlocks the indicated DOF
  virtual int setLock(int jdim, int newStatus);

  /// returns 1 if the indicated DOF is locked, or 0 if not
  inline virtual int isLocked(int jdim) const {
    return !locked.empty() && locked[jdim];
  }

  /// returns a string containing name the joint's type
  virtual const char *typeName(void) const;

  /// returns 1 if the indicated DOF has limits
  inline int useLimits(int i) const { return limits.empty() ? 0 : limits[i]; }

  /** kinematically enforces joint limits.
   * This method should only be used with kinematic simulation.
   * Returns the number of DOFs that were modified in 'modified'
   */
  int enforceLimits(int &modified);

  /// computes the joint's effect on the given world point.
  virtual int computeJacobian(const triple &worldPt, matrix &J, int rowOffset,
                              int columnOffset);

  /** Computes the force, torque, and point of application for
   * a joint-space force.  jdim is the dimension of the joint along
   * which jointForce is applied, while whichLink indicates which
   * link of the joint the user is interested in.  The force applied
   * by the joint is returned in f, the moment in n, and the point
   * of application in pt.
   */
  virtual int computeAppliedForce(int jdim, double jointForce, int whichLink,
                                  triple &f, triple &n, triple &pt);

  /// returns 1 if any DOFs have changed velocity
  inline int hasSignChanges(void) const;

  /** prints the dynamic equations.  if printValue is 1, then
   * the equations' numeric values will be printed; otherwise,
   * more symbolic information is displayed
   */
  virtual void printDynamics(int printValue) const;

  virtual void printDynamicsFlags(void) const;

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double &torque(int jdim);

  /// returns the torque of the indicated DOF, taken from mech->T
  inline double torque(int jdim) const;

  /// returns the acc of the indicated DOF, taken from mech->systemAcc
  inline double &acc(int jdim);

  /// returns the acc of the indicated DOF, taken from mech->systemAcc
  inline double acc(int jdim) const;

  /// copies vel to prevVel, enabling checking for zero crossings
  inline void saveSignState(void) { prevVel = vel; }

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
  virtual int setDynamicValues(int omegaOnly = 0);
  virtual int setOffset(int newOffset);
  virtual int computeCoriolisForceAndSA(vector6 &c);

  int allocate(void);
};

/**
 * The ownerSegment keeps track of a contiguous block of parts that
 * all have the same owner 'm'.  The connectors delineating the block
 * are stored in the vector 'connectors'.
 */
class ownerSegment {
 public:
  /// the owner of the parts in the segment
  synObject *m;

  /// a list of connectors delineating the segment
  std::vector<connector *> connectors;

  /// constructor
  ownerSegment(synObject *_m) { m = _m; }

  /// convenience method for getting connectors
  inline connector *getConnector(int i) { return connectors[i]; }
};

/**
 * records external forces applied to a link, for purposes of structural
 * analysis.
 */
class linkForceRecord {
 public:
  /// the link to which the force was applied
  link *l;

  /// the external force applied to the link
  triple f;

  /// the external moment applied to the link
  triple n;

  /// the point of application of the force/moment
  triple pt;

  /// the (optional) part to which the force/moment was applied
  part *p;

  /// next pointer for use in linked lists
  linkForceRecord *next;

  synObject *source;

  linkForceRecord(void) {
    l = NULL;
    p = NULL;
    next = NULL;
    source = NULL;
  }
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

class link : public synObject {
  friend class joint;
  friend class mechanism;
  friend class assembly;
  friend class dynamicSystem;
  friend class constraintSolver;
  friend class constraint;

  void recursePartGraph(part *p, ownerSegment *ms,
                        std::unordered_set<part *> *visited);
  void updateParentTransform(void);
  void setOriginPose(tmatrix &m);

  sparseColMatrix F;
  sparseColMatrix H;
  vector6 sI;
  double sIs;
  vector6 Ic;
  matrix6 fromParent;
  vector6 ZIc;

  triple Fext;

  triple Next;

  std::vector<constraint *> constraints;

  linkForceRecord *addForceRecord(const triple &f, const triple &pt,
                                  const triple &N, part *p = NULL,
                                  int isDistributedForce = 0);

  void clearForceAccumulators(void);

  int rotatePartTree(part *newPart);
  int setRootPart(part *newRoot);
  int fixConnections(part *p);

 public:
  MAKE_COVER_FUNCTIONS(link);
  DECLARE_PARENT_CLASS(synObject);

  //########################################
  /// @name State variables
  //########################################
  //@{

  /// the world-space location of the link's center of mass
  triple x;

  /// the orientation of the link
  quaternion Q;

  /// the orientation of the link as a 3x3 rotation matrix; corresponds to Q
  matrix3 r;

  /// the current velocity of the link's center of mass
  triple v;

  /// the current angular velocity of the link
  triple omega;
  //@}

  //##############################
  /// @name Mass properties
  //##############################
  //@{
  /// the body-space inertia matrix for the link
  matrix3 Ibody;

  /// the inverse of Ibody
  matrix3 IbodyInv;

  /// the link's center-of-mass, in link coordinates
  triple com;

  /// the link's world-space inertia matrix
  matrix3 I;

  /// the inverse of the link's world-space inertia matrix
  matrix3 Iinv;

  /// the mass of the link
  double mass;
  //@}

  //########################################
  /// @name Joint/mechanism relations
  //########################################
  //@{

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
  //@}

  //##############################
  /// @name Lists
  //##############################
  //@{

  /// list of child links
  std::vector<link *> children;

  /// list of parts composing the link
  std::vector<part *> parts;

  /// list of joints (including parentJoint) connected to the link
  std::vector<joint *> joints;

  /// mpolys representing the physical form of the link
  std::vector<mpoly *> mpolyList;

  /// mpolys used for collision detection
  std::unique_ptr<std::vector<mpoly *>> bpolyList;

  /// mpolys used for display
  std::unique_ptr<std::vector<mpoly *>> dpolyList;

  /// a list of ownerSegments for the link
  std::vector<std::unique_ptr<ownerSegment>> msegs;

  /// linkForceRecords
  std::vector<std::unique_ptr<linkForceRecord>> frecs;
  //@}

  //########################################
  /** @name Dynamics-related members
   * Note that some of these may not be
   * updated continuously, depending on
   * which dynamics algorithm (svals or
   * Featherstone) is being used.
   */
  //########################################
  //@{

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
  triple omegaIomega;

  /// spatial articulated zero-acceleration force, for Featherstone
  vector6 Zsa;

  /// coriolis force, for Featherstone
  vector6 csa;

  /// spatial articulated inertia
  matrix6 Isa;

  /// spatial acceleration
  vector6 sa;

  //@}

  //########################################
  /// @name Miscellaneous members
  //########################################
  //@{
  /// an optional name for the link; may be empty
  std::string name;

  /// an object used for collision detection
  cdBody *cdb;
  //@}

  //########################################
  // methods
  //########################################

  /// constructor
  link(void);

  /// destructor
  ~link(void);

  //##################################
  /// @name Geometry-related methods
  //#################################
  //@{

  /// adds an mpoly of the indicated type; normally called by an assembly
  int addMPoly(mpoly *mp, mpolyType whichType = DEFAULT);

  /** adds an mpoly of the indicated type, transforming first
   * by m; normally called by an assembly  Note: this modifies mp
   */
  int addMPoly(mpoly *mp, const tmatrix &m, mpolyType whichType = DEFAULT);

  /// computes surface normals and inertial properties
  int processPolyGeometry(void);
  //@}

  //########################################
  /** @name Dynamics and force/moment
   * methods */
  //########################################
  //@{

  /** adds a force applied at the point pt (in world coordinates) to
   * Fext, and the corresponding moment to Next.
   * If mech->recordLinkForces is non-zero, then the linkForceRecord
   * for the force will be returned so that the caller can modify
   * it. This is mainly useful when computeConnectionForces() will
   * be used, and can be completely ignored otherwise.
   */
  inline linkForceRecord *addForce(const triple &f, const triple &pt,
                                   part *p = NULL);

  /** adds a pure force to the link (applied at the COM)
   * If mech->recordLinkForces is non-zero, then the linkForceRecord
   * for the force will be returned so that the caller can modify
   * it. This is mainly useful when computeConnectionForces() will
   * be used, and can be completely ignored otherwise.
   * Note that if p is NULL, then multiple linkForceRecords will be
   * created to distribute the forces among all link parts, proportional
   * to part mass.  (This is an arbitrary distribution; if a more specific
   * distribution is desired, then use addForce(triple &force, triple &point,
   * part *p) instead.)
   */
  inline linkForceRecord *addForce(const triple &f, part *p = NULL);

  /** adds a force applied at the point pt (in world coordinates) to
   * Fext, and the sum of n and the corresponding moment to Next.
   * If mech->recordLinkForces is non-zero, then the linkForceRecord
   * for the force will be returned so that the caller can modify
   * it. This is mainly useful when computeConnectionForces() will
   * be used, and can be completely ignored otherwise.
   */
  inline linkForceRecord *addForce(const triple &f, const triple &n,
                                   const triple &pt, part *p = NULL);

  /** adds the supplied moment to Next
   * If mech->recordLinkForces is non-zero, then the linkForceRecord
   * for the force will be returned so that the caller can modify
   * it. This is mainly useful when computeConnectionForces() will
   * be used, and can be completely ignored otherwise.
   */
  inline linkForceRecord *addMoment(const triple &n, part *p = NULL);

  /// returns the resultant of external forces applied to the link
  inline triple getFext(void) const { return Fext; }

  /// returns the resultant of external moments applied to the link
  inline triple getNext(void) const { return Next; }

  /// computes internal forces at each connection between parts
  int computeConnectionForces(void);

  /// prints the dynamic equations for the link
  int printDynamics(int printValue) const;

  /// prints the flags for s-val dynamic equations
  void printDynamicsFlags(void) const;

  //@}

  //########################################
  /// @name Coordinate transformation
  //########################################
  //@{

  /// returns the pose of the link's origin in m
  void getOriginPose(tmatrix &m);

  /// transforms pt from link to world coordinates
  inline triple T(const triple &pt) const { return (Q * (pt - com) * ~Q) + x; }

  /// transforms pt from world to link coordinates
  inline triple Tinv(const triple &pt) const {
    return (~Q * (pt - x) * Q) + com;
  }

  /// returns the world-space velocity of the point (which is in link coords)
  inline triple Tdot(const triple &pt) const {
    return v + (omega ^ (Q * (pt - com) * ~Q));
  }

  /// transforms a direction vector from link to world coordinates
  inline triple Tdir(const triple &dir) { return Q * dir * ~Q; }

  /// transforms a direction vector from world to link coordinates
  inline triple TdirInv(const triple &dir) { return (~Q) * dir * Q; }
  //@}

  //########################################
  /// @name convenience functions
  //########################################
  //@{

  /// returns the number of parts
  inline int numParts(void) const { return isize(parts); }

  /// returns the number of children
  inline int numChildren(void) const { return isize(children); }

  /// returns the number of joints
  inline int numJoints(void) const { return isize(joints); }

  /// returns the number of segments
  inline int numSegments(void) const { return isize(msegs); }

  /// returns the number of mpolys
  inline int numPolys(void) const { return isize(mpolyList); }

  /// returns the i'th part
  inline part *getPart(int i) { return parts[i]; }

  /// returns the i'th joint
  inline joint *getJoint(int i) { return joints[i]; }

  /// returns the i'th child link
  inline link *getChild(int i) { return children[i]; }

  inline const part *getPart(int i) const { return parts[i]; }
  inline const joint *getJoint(int i) const { return joints[i]; }
  inline const link *getChild(int i) const { return children[i]; }

  /// returns the i'th mpoly
  inline mpoly *getMPoly(int i) { return mpolyList[i]; }

  /// returns the i'th bounding poly
  inline mpoly *getBPoly(int i) { return (*bpolyList)[i]; }

  /// returns the i'th display poly
  inline mpoly *getDPoly(int i) { return (*dpolyList)[i]; }

  /// returns the i'th owner segment
  inline ownerSegment *getOwnerSegment(int i) { return msegs[i].get(); }

  inline linkForceRecord *getForceRecord(int i) { return frecs[i].get(); }

  inline constraint *getConstraint(int i) { return constraints[i]; }

  inline int numConstraints(void) { return isize(constraints); }

  //@}

 protected:
  void createGeometryFromParts();
  void groupOwnerSegments(void);
  int computeInertialsVolInt(void);

  int allocateEquations(int size);
  int freeEquations(void);
  int createEquations(void);
  int resizeEquations(int newSize);
  int evaluateEquations(int onlyConst = 0);
  int setDynamicValues(int omegaOnly = 0);

  int computeDynamicsF(void);
};

//######################################################################
//
// mechanism class
//
//######################################################################

/**
 * Represents a mechanism composed of links (rigid bodies) connected by
 * joints.  A mechanism can compute the forward dynamics, forward kinematics,
 * and differential kinematics (Jacobian) for a connected set of links and
 * joints.  The most simple mechanism is a single rigid body; a slightly
 * more complex mechanism would have a series of rigid bodies connected by
 * joints.  It is also possible to have branching mechanisms whose graph of
 * links and joints is a tree, and loops can be created from the tree by
 * the addition of constraints.
 * <p>
 * <u>Creating mechanisms</u>
 * While one could create a mechanism by manually creating links and
 * joints and then adding them to an empty mechanism, it is easier to
 * create an assembly from parts, and then create the mechanism from the
 * assembly through assembly::connectParts().  This will call all the
 * necessary initialization functions and tends to be simpler in general.
 * <p>
 * <u>Simulating mechanisms</u>
 * After creating a mechanism, you must add it to a dynamicSystem
 * using dynamicSystem::addMechanism() before you can simulation the
 * mechanism's motion.  The dynamic system's stepForward() method can
 * then be used to compute the motion of one or more mechanisms over a
 * period of time.  Influences, timer, and other components can be added
 * the dynamicSystem as well, allowing complex controllers and physical
 * phenomena to be simulated.
 * <p>
 * <u>Multiple mechanisms with constraints</u>
 * When constraints between mechanisms are created, one mechanism becomes
 * a parent mechanism and the others become children.  The parent mechanism
 * handles the constraint calculations and computation of acceleration for
 * the entire system, since the constraints cause interactions between
 * the mechanisms.  This process is mostly transparent to the user.
 */
class mechanism {
  friend class dynamicSystem;
  friend class constraintSolver;
  friend class constraint;
  friend class assembly;
  friend class link;
  friend class joint;

 protected:
  std::vector<std::unique_ptr<link>> links;
  std::vector<joint *> joints;
  std::vector<mechanism *> children;
  std::vector<constraint *> bconstraints;
  std::vector<constraint *> uconstraints;

  std::vector<constraint *> myConstraints;

  /// 1 for each locked DOF; empty if no DOF has been locked
  std::vector<int> locked;
  /// the same for all DOFs of the system, if the mechanism has children
  std::vector<int> childrenLocked;
  int _numLocked;
  int _numSystemLocked;

  int dynamicsDirty;
  int dynamicsFlagsDirty;

  int constraintsActive;
  int tryFeatherstone;
  int cdim;

 public:
  /** Indicates the type of motion for the mechanism's root link.
   * <ul>
   * <li> FIXED_BASE - the base is fixed and has no degrees of freedom
   * <li> PLANAR_BASE - the base can move freely in the plane and thus
   * has 3 DOFs
   * <li> FREE_BASE - the base can move freely in space, and thus has 6 DOFs
   * </ul>
   */
  enum baseMotionType { FIXED_BASE, PLANAR_BASE, FREE_BASE };

  //##############################
  /// @name Bookkeeping and options
  //##############################
  //@{

  /// the type of motion allowed for the base
  baseMotionType baseType;

  /// the number of DOFs of the root link
  int rootDOFs;

  // the total number of DOFs in this mechanism
  int numDOFs;

  /// the total number of DOFs in this mech and its children
  int systemDOFs;

  /** the dimension of the state vector.  This may be different from
   * the number of degrees of freedom: for example, the orientation
   * of a free base is stored as a quaternion, so the state for
   * orientation has 4 entires while orientation has only 3 DOFs.
   */
  int stateSize;

  /// the size of the system state vector
  int systemStateSize;

  /// desired level of output for general mechanism methods
  int verboseLevel;

  /// desired level of output for methods relating to dynamic simulation
  int dynamicVerboseLevel;

  /// indicates whether Minv is up-to-date
  int inverseIsCurrent;

  /// indicates whether the constraintSolver was used for bilateral constraints
  int usedCS;

  /** indicates whether link forces should be recorded for later structural
   * analysis (default is 0) */
  int recordLinkForces;
  //@}

  //########################################
  /// @name State and dynamics members
  //########################################
  //@{

  /// the offset of the mechanism in the dynamic eqns
  int offset;

  /** a pointer to the system velocity vector.  This vector is allocated
   * only by parent mechanisms; in child mechanisms, systemVel points
   * to the system velocity vector of the parent. */
  vector *systemVel;

  /** a pointer to the system acceleration vector.  This vector is allocated
   * only by parent mechanisms; in child mechanisms, systemAcc points
   * to the system acceleration vector of the parent.  Additionally,
   * if a parent mechanism has no children, systemAcc points to acc.
   * It is easier for users to use 'acc' to access acceleration than to
   * use systemAcc, though note that updateAccVector() may need to be called
   * in some cases.
   * @see mechanism::acc
   * @see mechanism::updateAccVector
   */
  vector *systemAcc;

  /// the s-val for the base's acceleration, if the base link is mobile
  svTriple *xDotDot;

  /// the s-val for the base's angular acceleration, if the base link is mobile
  svTriple *omegaDot;

  /// the mechanism's mass marix
  matrix M;

  /** the inverse of the mechanism's mass matrix.  Check 'inverseIsCurrent'
   * to see if Minv is up-to-date before using it.  If it is not,
   * call updateMassInverse(). */
  matrix Minv;

  /// Vector of applied joint torques
  vector T;

  /// Vector of 0th and 1st order terms in the dynamics equations
  vector V;

  /** The mechanism's acceleration vector.  This may not be up-to-date
   * for mechanisms that have constraints with other mechanisms, in which
   * case you should call updateAccVector() before using 'acc'.  The format
   * of acc is:
   * <ul>
   * <li> linear acceleration (0 entries for FIXED_BASE, 2 for PLANAR_BASE,
   * or 3 for FREE_BASE
   * <li> angular acceleration (0 entries for FIXED_BASE, 1 for PLANAR_BASE,
   * or 3 for FREE_BASE
   * <li> joint accelerations (one per joint DOF; total number is (numDOFs -
   * (0 for FIXED_BASE, 3 for PLANAR_BASE, 6 for FREE_BASE))
   * </ul>
   *
   */
  vector acc;

  /* the mechanism's velocity vector.  */
  vector vel;

  /// The system torque vector for parent mechanisms
  vector *Ts;

  /// The system mass matrix.  Only parent mechanisms have this allocated.
  matrix *Ms;

  /** The inverse of the system mass matrix.  Only parent mechanisms have
   * this allocated. */
  matrix *Minvs;

  /** The system inertial and external force vector.  Only parent mechanisms
   * have this allocated. */
  vector *Vs;

 protected:
  // What Ms, Minvs, Ts, Vs, systemAcc, and systemVel point to in a parent
  // mechanism that has children.
  matrix ownMs, ownMinvs;
  vector ownTs, ownVs, ownAcc, ownVel;

  std::vector<int> &systemLocked(void) {
    return numChildren() > 0 ? childrenLocked : locked;
  }

 public:
  //@}

  //########################################
  /// @name Pointers to other entities
  //########################################
  //@{
  /// the parent mechanism (or NULL if this mechanism is a parent)
  mechanism *parent;

  /// the root link of the mechanism
  link *root;

  /** the assembly from which the mechanism was built, if any.  If 'as' is
   * non-null, it will be deleted when the mechanism is deleted. */
  std::unique_ptr<assembly> as;

  /// The dynamicSystem to which the mechanism belongs.
  dynamicSystem *ds;

  /** The object for solving dynamic constraints.  This is only allocated
   * when a mechanism has unilateral constraints. */
  std::unique_ptr<constraintSolver> cs;
  //@}

  /// constructor
  mechanism(void);

  /// destructor
  ~mechanism(void);

  //########################################
  ///@name Kinematics methods
  //########################################
  //@{
  /// sets the type of base motion (fixed, planar, or spatial)
  int setBaseType(baseMotionType newType);

  /// sets the pose of the mechanism's links from joint states
  int setPoseFromJoints(void);

  /** sets the pose of the mechanism's links from joint states, setting
   * the pose of the root link to q & t */
  int setPoseFromJoints(const quaternion &q, const triple &t);

  /** computes the jacobian matrix for 'worldPt' with respect to the
   * base's degrees of freedom, and store it in J at the position
   * indicated by (rowOffset, columnOffset) */
  int computeBaseJacobian(const triple &worldPt, matrix &J, int rowOffset,
                          int columnOffset);
  //@}

  //########################################
  /// @name Miscellaneous methods
  //########################################
  //@{

  /// checks link-joint and part-connection graphs for consistency
  int checkGraphConsistency(void);

  /// allocates names for each link to aid debugging
  void nameLinks(void);

  /// prints the mechanism's current state
  void print(link *n = NULL);

  /// sets the root link of the mechanism
  int setRoot(link *m);

  /** changes the order of the joints, which is that of their degrees of
   * freedom in the state.  Does nothing and returns 0 if 'order' doesn't hold
   * the same joints as the mechanism, or if the mechanism is already in a
   * dynamicSystem. */
  int setJointOrder(const std::vector<joint *> &order);

  /// returns 1 if the indicated DOF is locked, or 0 if not
  int isLocked(int sysOffset) const;

  /// gets the array of DOF locking values
  inline const int *getLock(void) const { return dataOrNull(locked); }

  /// prints the current pose of the mechanism
  void printPose(void);

  /// [NOT IMPLEMENTED] connects otherMech to this one via newJoint
  int joinMechanisms(mechanism *otherMech, joint *newJoint);

  /** [NOT IMPLEMENTED] creates a new mechanism by splitting the
   * current mechanism at jt */
  mechanism *split(joint *jt, baseMotionType newBaseMotion);
  //@}

  //#################################
  /// @name Dynamics-related methods
  //#################################
  //@{
  /** Stores M and V in Mm and Vm, respectively.  If Mm (or Vm) is NULL, then
   * M (or V) will not be stored.  This method will re-evaluate the dynamic
   * equations if they are not up to date.  Featherstone's algorithm doesn't
   * need them, so if it is used, this method evaluates them every time. */
  int getDynamicEquations(matrix *Mm, vector *Vm);

  /** Adds the forces computed for each constraint to Fext and Next of the
   * links they act on.  This is useful when the user needs to know the
   * final sum of forces and moments acting on each link, since normally
   * the constraint forces are not actually applied to the mechanism's
   * links--their influence on acceleration is directly computed.  If
   * evaluate is 1, then the constant terms of the mechanism's dynamic
   * equations will be re-evaluated.
   * if subtact is -1, then the constraint forces will be subtracted from
   * the system.
   */
  int addConstraintForces(int evaluate, int subtract = 0);

  /** Computes the internal forces at every connection between parts
   * in the mechanism, allowing structural analysis to be performed.
   * If 'addConstraintForces' is non-zero, then
   * mechanism::addConstraintForces() will be called with
   * 'evaluateDynamics' as the first argument.
   */
  int computeConnectionForces(int addConstraintForces = 1,
                              int evaluateDynamics = 1);

  /** prints the mechanism's dynamics.  Prints numeric values if printValue
   * is 1, or symbolic values otherwise
   */
  void printDynamics(int printValue) const;

  // prints the mechanism's dynamics flags for debugging purposes
  void printDynamicsFlags(void);

  // prints the mechanism's dynamics dirty flags for debugging purposes
  void printDynamicsDirty(void);

  /// updates Minv.  Does nothing if 'inverseIsCurrent' is non-zero
  int updateMassInverse(void);

  /** updates 'acc' from systemAcc, if necessary.  returns 1 if acc was
   * changes, 0 if not.  This method is only needed if you have constraints
   * between mechanisms; otherwise, systemAcc just points to acc.
   */
  inline int updateAccVector(void);

  /** Nomputes the acceleration of the system's mechanisms given the
   * applied forces.  This method handles constraint satisfaction
   * in addition to the normal dynamic equations.
   * computeAccelerationFromTorque is normally called by the dynamic
   * system, and should only be called for parent mechanisms. */
  int computeAccelerationFromTorque(double *state, double *stateDot,
                                    int &appliedImpulse);

  /** Sets the system's acceleration to the given value. This method is
   * normally called by the dynamic system, and should only be called
   * for parent mechansims. */
  int setAccelerationFromCommand(double *stateDot);

  /// saves the mechanism's state (and velocity, if stateDot is non-NULL).
  int getState(double *state, double *stateDot);

  /// sets the mechanism's position (and velocity, if stateDot is non-NULL).
  int setState(const double *state, const double *stateDot);

  /** saves the mechanism's state (position and velocity) in the supplied
   * vector, resizing it if necessary to 2*stateSize */
  int getState(vector &state);

  /** sets the mechanism's state (position and velocity) from the supplied
   * vector, returning 0 if the vector is the wrong size or if an error
   * occurred. */
  int setState(const vector &state);

  /// updates systemVel from link and joint velocities
  int updateSystemVelFromMech(void);

  /// updates link and joint velocities from systemVel
  int updateMechFromSystemVel(void);

  /// computes the inverse mass matrix for the entire system
  int computeSystemInverse(void);

  /** updates link velocities and other velocity-dependent variables.
   * Call this after explicitly setting any joint or base velocities
   * to ensure that link velocities get updated.
   */
  int setDynamicValues(void);
  int invertBaseInertia(void);
  void addToBase(vector *system, const vector6 &sv, int add);
  void setLinkValues(void);
  void setConstraintValues(void);
  //@}

  //##############################
  /// @name Convenience functions
  //##############################
  //@{
  /// returns the i'th link
  inline link *getLink(int i) { return links[i].get(); }

  /// returns the i'th joint
  inline joint *getJoint(int i) { return joints[i]; }

  /// returns the i'th child mechanism
  inline mechanism *getChild(int i) { return children[i]; }

  /// returns the number of locked DOFs
  inline int numLocked(void) const { return _numLocked; }

  /// returns the number of locked DOFs in the system
  inline int numSystemLocked(void) const { return _numSystemLocked; }

  inline const link *getLink(int i) const { return links[i].get(); }
  inline const joint *getJoint(int i) const { return joints[i]; }
  inline const mechanism *getChild(int i) const { return children[i]; }

  /// returns the number of links in the mechanism
  inline int numLinks(void) const { return isize(links); }

  /// returns the number of links in the mechanism
  inline int numJoints(void) const { return isize(joints); }

  /// returns the number of children in the mechanism
  inline int numChildren(void) const { return isize(children); }

  /// returns the number of bilateral constraints in the system
  inline int numBConstraints(void) const { return isize(bconstraints); }

  /// returns the number of unilateral constraints in the system
  inline int numUConstraints(void) const { return isize(uconstraints); }

  /// returns the number of this mechanism's constraints
  inline int numMyConstraints(void) const { return isize(myConstraints); }

  inline bconstraint *getBConstraint(int i) {
    return (bconstraint *)(bconstraints[i]);
  }
  inline uconstraint *getUConstraint(int i) {
    return (uconstraint *)(uconstraints[i]);
  }
  inline constraint *getMyConstraint(int i) { return myConstraints[i]; }
  //@}

 protected:
  //##############################
  // dynamics stuff - used
  // by dynamicSystem
  //##############################
  int checkViolations(void);
  void saveSignState(void);
  int saveConstraintForces(void);
  int checkSignChanges(void);
  int setOffset(int newOffset);
  int countDOFs(void);
  int allocateMatrices(void);
  int freeMatrices(void);
  int allocateEquations(void);
  int resizeEquations(int newSize);
  int freeEquations(void);
  int createEquations(void);
  int setDirtyFlags(void);
  int evaluateEquations(int onlyConst = 0, int setDynamicVals = 1);

  /// computes M and V even if tryFeatherstone is set
  int evaluateMatrices(void);

  /// computes systemAcc, for joints that are either held or not
  int solveDynamics(int &appliedImpulse);

  /// computes systemAcc, and which joints with dry friction don't move
  int solveWithSticking(int &appliedImpulse);

  void updateConstraintsActive(void);
  int updateAfterImpulse(vector *TmV);
  int updateFlags(void);
  int copyStateDot(double *state, double *stateDot, int appliedImpulse);
  int clearForceAccumulators(void);

  // featherstone dynamics stuff
  int computeDynamicsF(void);
  int computeAccelerationsF(link *l);
  int computeIandZ(link *l);
  int updateFeatherstone(const vector &f, link *l = NULL,
                         const vector6 *parentDa = NULL);
  int applyImpulseF(const vector &dv, link *l = NULL,
                    const vector6 *parentDv = NULL);

  // these are used by dynamicSystem
  int addConstraintToSystem(constraint *c, int checkForResize);
  int removeConstraintFromSystem(constraint *c);
  int deleteAllConstraints(void);
  int reparentSystem(mechanism *newParent);
  int addChild(mechanism *m);
  int removeChild(mechanism *m);
  int clearChildren(void);

  // these are used by the constraint (c)
  inline int addConstraint(constraint *c) {
    myConstraints.push_back(c);
    dynamicsDirty = -1;
    return 1;
  }
  inline int removeConstraint(constraint *c) {
    removeValue(myConstraints, c);
    dynamicsDirty = -1;
    return 1;
  }

  int renumberLinksAndJoints(void);
  int findRoot(void);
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
  friend class part;

  std::vector<std::unique_ptr<part>> parts;  // force the use of addPart()
 public:
  /// the root part for the assembly
  part *root;

  /// the free (unused) connectors in the assembly
  std::vector<connector *> connectors;

  /// constructor
  assembly(void);

  /// adds a part to the assembly, which owns it.  Returns the part.
  inline part *addPart(std::unique_ptr<part> p) {
    p->as = this;
    parts.push_back(std::move(p));
    return parts.back().get();
  }

  /// adds a connector to the assembly
  inline int addConnector(connector *c) {
    if (c->c) {
      logError("assembly::addConnector");
      logPrintf("  connector %c (part = %s) is already used\n", c,
                c->p && c->p->name ? c->p->name : "(null)");
    }
    connectors.push_back(c);
    return 1;
  }

  /// gets the i'th part
  inline part *getPart(int i) { return parts[i].get(); }

  /// returns the first part with the indicated name
  part *getPart(const char *name);

  /// returns the i'th free connector
  inline connector *getConnector(int i) { return connectors[i]; }

  /** merges the assembly's rigidly-connected parts into links and
   * creates a mechanism from them, which owns the assembly.  baseType
   * indicates the type of motion for the mechanism's root, while
   * mechVerboseLevel sets the mechanism's verboseLevel member.  Returns NULL
   * if there was a problem. */
  static std::unique_ptr<mechanism> connectParts(
      std::unique_ptr<assembly> as, mechanism::baseMotionType baseType,
      int mechVerboseLevel = SO_WARNINGS);

  /// moves other's parts and free connectors into this assembly
  void merge(assembly *other);

  /// returns the number of parts in the assembly
  inline int numParts(void) const { return isize(parts); }

 private:
  std::unique_ptr<mechanism> connectParts(mechanism::baseMotionType baseType,
                                          int mechVerboseLevel);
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
 * <p>
 * Use addMechanism and removeMechanism to add and remove mechanisms
 * from the system.
 * <p>
 * dynoConstraints, dynoInfluences, dynoComponents, dynoTimers, and
 * dynoLimiters can be added to the system with addObject().
 * To temporarily deactivate them, set their 'active' member to 0,
 * rather than using deleteObject(), which deallocates the objects.
 */
class dynamicSystem {
  friend class dynoSolver;
  friend class mechanism;
  friend class constraint;
  friend class dynoInfluence;
  friend class dynoObject;
  friend class dynoTimer;
  friend class dynoLimiter;
  friend class dynoComponent;
  friend class constraintSolver;

  enum objectType { TIMER, COMPONENT, LIMITER, INFLUENCE, CONSTRAINT, OBJECT };

 public:
  /**
   * indicates whether kinematic or dynamic simulation is used.
   * <ul>
   * <li> KINEMATIC - kinematic simulation should be used
   * <li> DYNAMIC - kinematic simulation should be used
   * </ul>
   */
  enum systemMode { KINEMATIC, DYNAMIC };

 protected:
  double _maxDt;
  systemMode mode;
  int needAccComputed;
  double _currentTime;
  int numFailedSteps = 0;  // since the last one that advanced the time
  std::unique_ptr<dynoSolver> solver;
  // the members of objects, by type
  std::vector<dynoInfluence *> influences;
  std::vector<dynoTimer *> timers;
  std::vector<dynoLimiter *> limiters;
  std::vector<dynoComponent *> components;

 public:
  /// the state size for all mechanisms in the system
  int stateSize;

  /// the number of degrees of freedom for all mechanisms in the system
  int numDOFs;

  /// indicates the desired level of debugging output
  int verboseLevel;

  /** the number of clock ticks per second for dynoTimers.  This is the
   * resolution used for scheduling timer updates. */
  int ticksPerSecond;

  /// a list of all mechanisms in the system
  std::vector<std::unique_ptr<mechanism>> mechs;

  /// a list of parent mechanisms in the system
  std::vector<mechanism *> parentMechs;

  /// a list of all objects in the system
  std::vector<std::unique_ptr<dynoObject>> objects;

  //##############################
  // external interface
  //##############################

  /// constructor
  dynamicSystem(void);

  /// destructor
  virtual ~dynamicSystem(void);

  /** reads parameters from the current context of a paramParser.  The
   * variables read by the dynamicSystem are: <ul>
   * <li> char solverContext[] - the name, if any, of the parser context
   * containing variables for the dynoSolver.
   * <li> double maxDt - the size of the maximum timestep to take.  Values
   * for maxDt in the solver's context override the dynamicSystem's maxDt.
   * <li> int ticksPerSecond - the resolution of the dynamicSystem's
   * scheduler for dynoTimers.
   * <li> int verboseLevel - the desired level of debugging output
   * <li> int useDynamicSimulation - indicates whether dynamic simulation
   * should be used.
   * </ul>
   * All of these variables are optional and have reasonable default values.
   */
  int readParams(paramParser *p);

  /// resets all state, including current time
  int reset(void);

  /** sets the simulation mode to KINEMATIC or DYNAMIC.  in KINEMATIC
   * simulation, each mechanism's acceleration vector can be set arbitrarily,
   * while in DYNAMIC simulation the mechanism's acceleration is computed
   * from the forces applied to the mechanism. */
  inline int setMode(systemMode newMode) {
    mode = newMode;
    return 1;
  }

  /// returns the current simulation mode.
  inline int getMode(void) { return mode; }

  /// returns 1 if dynamic simluation is being used, and 0 otherwise
  inline int useDynamics(void) { return mode == DYNAMIC; }

  /** adds a mechanism to the system, which owns it from then on, even if this
   * returns 0 because of an error. */
  int addMechanism(std::unique_ptr<mechanism> mech);

  /** removes a mechanism from the system, and deletes the constraints that
   * involve it. Returns null if there was an error. */
  std::unique_ptr<mechanism> removeMechanism(mechanism *mech);

  /** adds a dynoObject to the system, which keeps it until deleteObject() is
   * called or the system is deleted. Returns the object, or null (after
   * deleting it) if there was an error. To temporarily disable an object
   * without deleting it, set the object's active member to zero.
   */
  template <class T>
  T *addObject(std::unique_ptr<T> obj) {
    T *added = obj.get();
    return addOwnedObject(std::move(obj)) ? added : NULL;
  }

  /// removes the object from the system and deletes it.
  int deleteObject(dynoObject *obj);

  /// copies the position and velocity of all mechanisms into 'state'
  int getState(double *state);

  /// sets the position and velocity of all mechanisms from 'state'
  int setState(const double *state);

  /** saves the state (position and velocity) of all mechanisms into 'state',
   * resizing it if necessary to stateSize */
  int getState(vector &state);

  /** sets the state of all mechanisms from the supplied state vector,
   * returning 0 if 'state' was the wrong size or if an error occurred */
  int setState(const vector &state);

  /// returns the current simulation time
  inline double currentTime(void) const { return _currentTime; }

  /** Lets time pass without a simulation, for motion that is prescribed and
   * not computed by stepForward(). It also puts off the timers. */
  void advanceTime(double dt);

  /// errors of stepForward()
  enum stepError {
    STEP_OK = 0,
    /// a step failed, but the next one may work
    STEP_FAILED = 1,
    /** the time can't advance any more, because the motion doesn't stay
     * finite, or since many steps have failed */
    STEP_STUCK = 2
  };

  /** integrates the motion of all mechanisms for the indicated time period.
   * returns the actual amount of time stepped forward, which is usually
   * equal to the requested time.  if error is non-NULL, it will be set
   * to a stepError.  a loop that waits for a certain time must stop at
   * STEP_STUCK, or it will never end. */
  double stepForward(double dt, int *error = NULL);

  /// retuns the dynoSolver used for state integration
  inline dynoSolver *getSolver(void) const { return solver.get(); }

  //##############################
  // convenience functions
  //##############################

  /// returns the number of mechanisms
  inline int numMechs(void) const { return isize(mechs); }

  /// returns the number of parent mechanisms
  inline int numParents(void) const { return isize(parentMechs); }

  /// returns the number of objects
  inline int numObjects(void) const { return isize(objects); }

  /// returns the i'th mechanism
  inline mechanism *getMech(int i) { return mechs[i].get(); }

  /// returns the i'th parent mechanism
  inline mechanism *getParent(int i) { return parentMechs[i]; }

  /// returns the i'th object
  inline dynoObject *getObject(int i) { return objects[i].get(); }

  /** returns the first dynoObject having the given classID, or
   * if derivedOk = 1 having the classID of a subclass. */
  dynoObject *getObjectByClassID(int classID, int derivedOk = 1);

  /** adds all dynoObjects having the given classID (or classID of
   * a derived class, if derivedOk is 1) to l.  Returns 1 if any
   * matching dynoObjects were found, or 0 otherwise. */
  int getObjectsByClassID(int classID, std::vector<dynoObject *> *l,
                          int derivedOk = 1);

  /** A cover for getDynoObjectByClassID that uses the classID for the
   * supplied class name and typecasts the returned result. */
#define getDynoObjectByType(ds, classname, derivedOk) \
  (classname *)ds->getObjectByClassID(classname::staticClassID, derivedOk)

  /** A cover for getDynoObjectsByClassID that uses the classID for the
   * supplied class name. */
#define getDynoObjectsByType(classname, l, derivedOk) \
  getObjectsByClassID(classname::staticClassID, l, derivedOk)

  inline const dynoObject *getObject(int i) const { return objects[i].get(); }

  inline const mechanism *getMech(int i) const { return mechs[i].get(); }

  inline const mechanism *getParent(int i) const { return parentMechs[i]; }

 protected:
  //##############################
  // convenience functions
  //##############################

  /// returns the number of influences
  inline int numInfluences(void) const { return isize(influences); }

  /// returns the number of timers
  inline int numTimers(void) const { return isize(timers); }

  /// returns the number of limiters
  inline int numLimiters(void) const { return isize(limiters); }

  /// returns the number of dynoComponents
  inline int numComponents(void) const { return isize(components); }

  inline const dynoInfluence *getInfluence(int i) const {
    return influences[i];
  }

  inline const dynoTimer *getTimer(int i) const { return timers[i]; }

  inline const dynoLimiter *getLimiter(int i) const { return limiters[i]; }

  inline const dynoComponent *getComponent(int i) const {
    return components[i];
  }

  /// returns the i'th influence
  inline dynoInfluence *getInfluence(int i) { return influences[i]; }

  /// returns the i'th timer
  inline dynoTimer *getTimer(int i) { return timers[i]; }

  /// returns the i'th limiter
  inline dynoLimiter *getLimiter(int i) { return limiters[i]; }

  /// returns the i'th component
  dynoComponent *getComponent(int i) { return components[i]; }

  //##############################
  // dynoObject bookkeeping
  //##############################
  int addOwnedObject(std::unique_ptr<dynoObject> obj);

  /// removes the object from the lists and equations, and deletes it.
  int deleteObjectAt(int index);

  //##############################
  // state & equations
  //##############################
  int createEquations(void);
  int evaluateEquations(int onlyConst = 0);
  int countDOFs(void);
  void saveSignState(void);

  //##############################
  // constraints & bookkeeping
  //##############################
  int addConstraintInternal(constraint *c);
  int removeConstraintInternal(constraint *c);

  //##############################
  // dynamics
  //##############################
  int computeAccelerationFromTorque(double *state, double *stateDot,
                                    int &appliedImpulse);
  int setAccelerationFromCommand(double *stateDot);

  //##############################
  // control-related stuff
  //##############################

  inline double maxDt(void) { return _maxDt; }
  int commandUsesDt(void);

  int checkTimers(double currentTime, double &nextTime);
  int updateComponents(double currentTime, int &violated, int shortCircuit);
  virtual int saveConstraintForces(void);
  virtual int checkViolations(void);

  /** sets the parent of all mechanisms that are connected to m by constraints
   * other than 'ignore', directly or through others, and have no parent yet */
  static void setSystemParent(mechanism *m, mechanism *parent,
                              const constraint *ignore);

  void printDynamics(int printValue) const;
};

//######################################################################
//
// dynoObject - base class for a variety of objects that interact
//   with a dynamicSystem
//
//######################################################################
/** base class for objects that interact with a dynamicSystem, such as
 * dynoInfluences, dynoConstraints, dynoTimers, and dynoComponents.
 * The dynamicSystem owns the objects that are added to it.
 * @see dynamicSystem::addObject
 */
class dynoObject : public synObject {
  friend class dynamicSystem;

 protected:
  dynamicSystem::objectType objType;

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoObject);
  DECLARE_PARENT_CLASS(synObject);

  /// the dynamicSystem to which the object belongs
  dynamicSystem *ds;

  /// indicates whether the object is active
  int active;

  /** the number of doubles required for any state variables that must
   * be saved or restored.  Normally, this is 0.  dynoObjects should
   * not change their stateSize after being added to the dynamicSystem.
   */
  int stateSize;

  /** constructor. */
  inline dynoObject(void) {
    active = 1;
    ds = NULL;
    objType = dynamicSystem::OBJECT;
    stateSize = 0;
  }

  /// copies stateSize doubles into 'state'
  inline virtual int getState(double *state) { return 1; }

  /// copies state info from the stateSize doubles in 'state'
  inline virtual int setState(const double *state) { return 1; }

  /// resets any state for a simulation restart
  inline virtual int reset(void) { return 1; }
};

//######################################################################
//
// dynoComponent -
//  object that gets updated every time step
//
//######################################################################
/** base class for objects that must get updated at every simulation time step.
 * If applyAfterAccel is set, then the component's update() method is called
 * at the end of dynamicSystem::computeAccelerationFromTorque() instead
 * of in updateComponents().  applyAfterAccel should normally be 0.
 */
class dynoComponent : public dynoObject {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoComponent);
  DECLARE_PARENT_CLASS(dynoObject);

  /** indicates whether update() should be called at the end of
   * dynamicSystem::computeAccelerationFromTorque() instead of in
   * dynamicSystem::updateComponents.  This should be 0 for most
   * components.
   */
  int applyAfterAccel;

  /** a virtual method called after every simulation time step.  Derived
   * classes should override this method and observe the following API:
   * - If a violation occurs and the simulation should be backed up
   * to an earlier state, violated should be set to -1.  violated should
   * be set to 0 if there are no violated states defined for the component,
   * or if the component is on the edge of a violated state.  Otherwise,
   * violated should be set to 1 to indicate that violated states exist
   * for the component, but that the system is not currenly on the edge
   * of a violation. */
  virtual int update(int &violated, int shortCircuit) = 0;

  dynoComponent(void) {
    applyAfterAccel = 0;
    objType = dynamicSystem::COMPONENT;
  }
};

/** A callback used by the postAccelHook class.
 * @see postAccelHook
 */
typedef int (*postAccelHookCB)(synObject *obj);

//######################################################################
//
// postAccelHook
//
//######################################################################
/**
 * a dynoComponent that calls a user-defined function
 * immediately after the dynamicSystem's acceleration has been computed.
 */
class postAccelHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(simUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  synObject *obj;
  postAccelHookCB hookCB;

  postAccelHook(synObject *Obj, postAccelHookCB HookCB) {
    obj = Obj;
    hookCB = HookCB;
    applyAfterAccel = 1;
  }

  inline int update(int &violated, int shortCircuit) {
    violated = 0;
    return (*hookCB)(obj);
  }
};

//######################################################################
//
// dynoTimer -
//
//######################################################################
/** an object that gets called periodically during simulation.  The dynoTimer
 * allows periodic events to be triggered, such as updating a controller's
 * torque commands.
 * A dynamicSystem must be supplied to the constructor, and the dynoTimer
 * will be automatically deleted by the dynamicSystem when the dynamicSystem
 * is deleted.  To enforce this, the destructor is a protected method, so
 * dynoTimers cannot be created except by the new operator. */
class dynoTimer : public dynoObject {
  friend class dynamicSystem;

 public:
  /** actions to be taken after the current timer update
   * <ul>
   * <li> CONTINUE - schedule the next update in 'dt' seconds
   * <li> PAUSE - deactive the timer, but don't remove it from the system
   * <li> DELETE - remove the timer from the system and delete it
   * </ul>
   */
  enum timerAction { CONTINUE, PAUSE, DELETE };

  /// a type for the optional user callback supplied to the constructor.
  typedef int (*dynoTimerCallback)(void *userData, dynoTimer *tm, double t,
                                   timerAction &action);

  /// a user-specified callback
  dynoTimerCallback cb;

  /// user-specified callback data
  void *userData;

  /** indicates that the timer should always be called after a simulation
   * time step.  nextTime is used as an upper limit on the amount of time
   * between calls */
  int alwaysUpdate;

  /** the desired time between steps.  subclasses or callbacks can
   * change the value of dt, and doAction will compute the next
   * time at which the timer will be called. */
  double dt;

  /// the next time the timer's doAction method will be called.
  double nextTime;

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoTimer);
  DECLARE_PARENT_CLASS(dynoObject);

  /// constructor.
  dynoTimer(dynoTimerCallback CB, double Dt, void *UserData) {
    cb = CB;
    dt = Dt;
    userData = UserData;
    nextTime = 0;
    alwaysUpdate = 0;
    objType = dynamicSystem::TIMER;
  }

  /** this method is called by the dynamicSystem at the time specified
   * by nextTime, to within the dynamicSystem's timer resolution
   * (determined by dynamicSystem::ticksPerSecond).
   * The current simulation time is passed in currentTime.  If the
   * timer wishes to be paused or deleted, it can set 'action' to
   * dynoTimer::PAUSE or dynoTimer::DETELE.  Otherwise, doAction
   * will compute nextTime as currentTime+dt.  When 'action' is
   * set to dynoTimer::DELETE, the timer will be deleted by the
   * dynamicSystem */
  virtual int doAction(double currentTime, timerAction &action);

  /** reschedules the timer to go at ds->currentTime()+dt.  If
   * newDt is greater than zero, than dt is first set to newDt.
   */
  virtual int reschedule(double newDt = -1);
};

//######################################################################
//
// global functions
//
//######################################################################
void computeWorldspaceInertia(const matrix3 &r, matrix3 &I,
                              const matrix3 &Ibody);

// in volInt.cxx
int computeInertialsVolInt(mpoly *p, double &mass, triple &com, matrix3 &Ibody,
                           int translateToCom = 1);

//######################################################################
//
// mechanism inline methods
//
//######################################################################
inline int mechanism::updateAccVector(void) {
  if (systemAcc != &acc) {
    systemAcc->getSlice(offset, acc);
    return 1;
  }

  return 0;
}

//######################################################################
//
// part inline methods
//
//######################################################################
inline triple part::convertToWorldCoords(const triple &partCoord) {
  return l->T(convertToLinkCoords(partCoord));
}

inline triple part::convertDirectionToWorldCoords(const triple &partDir) {
  return l->Tdir(toLink.transformDirection(partDir));
}

inline triple part::convertDirectionToLinkCoords(const triple &partDir) {
  return toLink.transformDirection(partDir);
}

//######################################################################
//
// connector inline methods
//
//######################################################################
inline void connection::swapConnectors(void) {
  connector *ctemp = c0;
  c0 = c1;
  c1 = ctemp;
}

inline triple connector::computeAxis(int which) {
  triple dir(frame[0][which], frame[1][which], frame[2][which]);
  return p->l->Tdir(p->toLink.transformDirection(dir));
}

inline triple connector::computePosition(void) {
  return p->convertToWorldCoords(triple(frame[0][3], frame[1][3], frame[2][3]));
}

inline triple connector::computeLinkAxis(int which) {
  triple dir(frame[0][which], frame[1][which], frame[2][which]);
  return p->toLink.transformDirection(dir);
}

inline triple connector::computeLinkPosition(void) {
  return p->convertToLinkCoords(triple(frame[0][3], frame[1][3], frame[2][3]));
}

//######################################################################
//
// joint inline methods
//
//######################################################################
inline int joint::hasSignChanges(void) const {
  if (!checkSignChanges) return 0;
  for (int i = 0; i < dim(); i++) {
    if (fabs(vel(i)) < vtol(i) || fabs(prevVel(i)) < vtol(i)) continue;
    if (vel(i) * prevVel(i) < 0 && (fabs(vel(i)) > 0.5 * fabs(prevVel(i)))) {
      return 1;
    }
  }
  return 0;
}

inline double &joint::torque(int jdim) { return mech->Ts->elem(offset); }
inline double joint::torque(int jdim) const { return mech->Ts->elem(offset); }
inline double &joint::acc(int jdim) { return mech->systemAcc->elem(offset); }
inline double joint::acc(int jdim) const {
  return mech->systemAcc->elem(offset);
}

//######################################################################
//
// link inline methods
//
//######################################################################
inline linkForceRecord *link::addForce(const triple &f, const triple &pt,
                                       part *p) {
  Fext += f;
  Next += (pt - x) ^ f;
  if (mech->recordLinkForces) return addForceRecord(f, pt, 0, p);
  return NULL;
}

inline linkForceRecord *link::addForce(const triple &f, part *p) {
  Fext += f;
  if (mech->recordLinkForces) return addForceRecord(f, x, 0, p, 1);
  return NULL;
}

inline linkForceRecord *link::addForce(const triple &f, const triple &n,
                                       const triple &pt, part *p) {
  Fext += f;
  Next += n + ((pt - x) ^ f);
  if (mech->recordLinkForces) return addForceRecord(f, pt, n, p);
  return NULL;
}

inline linkForceRecord *link::addMoment(const triple &n, part *p) {
  Next += n;
  if (mech->recordLinkForces) return addForceRecord(0, 0, n, p, 1);
  return NULL;
}

//@}

#endif /* INCmechanism_h */
