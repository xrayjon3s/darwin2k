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
//   $Id: dynoCollision.h,v 1.34 2003/02/12 21:17:12 xrayjones Exp $
//
// Change history:
//   $Log: dynoCollision.h,v $
//   Revision 1.34  2003/02/12 21:17:12  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.33  2003/02/12 01:04:43  xrayjones
//   Added dependent include files
//
//   Revision 1.32  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.31  2002/01/25 20:05:49  xrayjones
//   contact stuff
//
//   Revision 1.30  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++ - this causes doc++ to process the file */

#ifndef INCdynoCollision_h
#define INCdynoCollision_h

#include <unordered_map>

#ifdef D2K_INTERNAL
#include <dyno.h>
#include <intersect.h>
#include <patch.h>
#else
#include <darwin2k/dyno.h>
#include <darwin2k/intersect.h>
#include <darwin2k/patch.h>
#endif

class dynoWheelInfo;
class cdRecord;
class dynoContact;
class RAPID_model;

/** @name dynoCollision.h
 * @memo Header file for classes relating to contact and collision detection
 * @doc This file contains definitions for classes relating to
 * collision detection and contact. */

//@{

//######################################################################
//
// collision detection stuff
//
//######################################################################

/// a base type for objects used in collision detection
class cdObject : public synObject {
 protected:
  friend class dynoCollisionDetector;

  int processed;
  std::unique_ptr<RAPID_model> m;

 public:
  /// the index of the object in the dynoCollisionDetector's list of objects
  int index;

  /// indicates whether the object is fixed, or if it can move
  int fixed;

  /// the list of objects that will be ignored during collision detection
  std::unique_ptr<std::vector<cdObject *>> ignoreList;

  /// a list of iTris used for computing polyhedron intersections
  std::unique_ptr<std::vector<std::unique_ptr<iTri>>> iTris;

  /** indicates whether the object should be checked for collisions.
   * This can be changed on-the-fly by user application code. */
  int active;

  /// the name of the object.
  std::string name;

  /// user-defined data for the object
  void *userData;

 protected:
  // sphere around iTris in local coordinates; the radius is negative if it has
  // not been computed yet
  triple boundsCenter;
  double boundsRadius = -1;

  cdObject(const std::string &Name = "");

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(cdObject);
  DECLARE_PARENT_CLASS(synObject);

  /// destructor
  virtual ~cdObject(void);

  /// performs class-specific cleanup
  virtual void cleanup(void);

  /// deletes any iTris assocated with the object
  void deleteITris(void);

  /// gets the current pose of the object
  virtual void getPose(double r[3][3], double t[3]);

  /// gets the current pose of the object
  virtual void getPose(matrix3 &r, triple &t);

  /** Gets the current pose, and changes poseCount if it differs from that of
   * the last call. */
  void updatePose(void);

  matrix3 poseR;                ///< orientation at the last updatePose()
  triple poseT;                 ///< position at the last updatePose()
  unsigned long poseCount = 0;  ///< 0 before the first updatePose()

  /** returns 1 if the point (in world coordinates) is inside the object's
   * polyhedra, which have to be closed. Needs iTris. */
  int contains(const triple &p);

  /** adds 'o' to the list of objects that will be ignored by this
   * object when checking for collisions */
  inline void addIgnoredObject(cdObject *o) {
    if (!ignoreList) ignoreList = std::make_unique<std::vector<cdObject *>>();
    ignoreList->push_back(o);
  }

  /** processes l's geometry.  If whichParts is non-NULL, then any
   * of l's parts that are not in whichParts will be skipped.
   * createITris should be set to 1 if intersection calculations will
   * be needed for the object */
  void processLinkGeometry(link *l, std::vector<part *> *whichParts,
                           int createITris);
};

/// a fixed polyhedral obstacle
class cdPolyhedronObstacle : public cdObject {
 public:
  /** the mpoly representing the object's geometry.  since p is not used
   * for inertial computations, it does not have to be a closed polyhedron;
   * it can be an arbitrary collection of polyhedronFaces. */
  std::unique_ptr<mpoly> p;

  MAKE_COVER_FUNCTIONS(cdPolyhedronObstacle);
  DECLARE_PARENT_CLASS(cdObject);

  /// constructor
  cdPolyhedronObstacle(const std::string &Name = "");

  /** Sets mp as the obstacle represented by the cdPolyhedronObstacle.
   * createTris should be non-zero if the polyhedrom intersections will
   * be needed for the object */
  void setObstacle(std::unique_ptr<mpoly> mp, int createTris);
};

/// Represents link geometry for collision detection
class cdBody : public cdObject {
 public:
  /// the link being checked for collisions
  /// (NULL if the link has been deleted)
  link *l;

  /// indicates what collision/contact checking is desired
  int flags;

  MAKE_COVER_FUNCTIONS(cdBody);
  DECLARE_PARENT_CLASS(cdObject);

  /// constructor
  cdBody(const std::string &Name = "");

  /// destructor.  Sets the cdb of the link to NULL.
  ~cdBody(void);

  /** sets l as the link to be checked for collisions. If whichParts is
   * non-NULL, then any of l's parts that are not in whichParts will
   * be skipped.  createITris should be set to 1 if intersection
   * calculations will be needed for the object */
  void setLink(link *L, std::vector<part *> *whichParts, int createITris);

  virtual void getPose(double r[3][3], double t[3]);
  virtual void getPose(matrix3 &r, triple &t);
};

/** Indicates what collision checking and/or contact computation should
 * be done for a link added to a dynoContactor or dynoCollisionDetector.
 * The values can be bitwise-or'd to indicate multiple operations, and are
 * passed as the 'flags' argument to dynoContactor::addLink() and
 * dynoContactor::addRollingLink().
 * <ul>
 * <li> DYNO_CHECK_OBSTACLE_COLLISIONS (1) - check the link for collisions
 * with fixed obstacles
 * <li> DYNO_CHECK_LINK_COLLISIONS (2) - check the link for collisions with
 * other links
 * <li> DYNO_COMPUTE_OBSTACLE_CONTACTS (4) - compute contact patches between
 * the link and fixed obstacles
 * <li> DYNO_COMPUTE_LINK_CONTACTS (8) - Not currently supported
 * </ul>
 * <br>
 * For links with DYNO_COMPUTE_*_CONTACTS set, contact patches will be
 * computed at each simulation time step and contact constraints will be
 * generated.  In contrast, DYNO_CHECK_*_COLLISIONS does not automatically
 * cause any collision checking to be done: the user must explicitly call
 * dynoContactor::checkCollisions() to check if any objects are colliding.
 */
enum dynoCollisionOperation {
  NONE = 0,
  DYNO_CHECK_OBSTACLE_COLLISIONS = 1,
  DYNO_CHECK_LINK_COLLISIONS = 2,
  DYNO_COMPUTE_OBSTACLE_CONTACTS = 4,
  DYNO_COMPUTE_LINK_CONTACTS = 8
};

/// a pair of objects that should be checked for collisions
class cdPair {
 public:
  /// the first object in the pair
  cdObject *o1;

  /// the second object in the pair
  cdObject *o2;

  /// types of collisions/contacts to be detected; @see dynoCollisionOperation
  int flags;

  /// constructor
  cdPair(cdObject *O1, cdObject *O2, int Flags) {
    o1 = O1;
    o2 = O2;
    flags = Flags;
  }
};

/** Indicates the level of mechanism self-collisions that should be checked
 * for by the dynoCollisionDetector.
 * <ul>
 * <li> DYNO_CD_ALL - check each of the mechanism's links against
 * all other links in the mechanism.
 * <li> DYNO_CD_IGNORE_JOINTS - (recommended value) do not check for
 * collisions between links that are directly connected to each other
 * by a joint.
 * <li> DYNO_CD_NONE - do not check any of a mechanisms links for
 * collisions with other links in the mechanism.
 * </ul>
 */
enum dynoSelfCollisionLevel {
  DYNO_CD_ALL = 0,
  DYNO_CD_IGNORE_JOINTS = 1,
  DYNO_CD_NONE = 2
};

//////////////////////////////////////////////////////////////////////
//
// class dynoCollisionDetector
//
//////////////////////////////////////////////////////////////////////
/** This class performs collision detection and, optionally, intersection
 * calculation for cdBodies and their derived classes.  The main use of
 * of this class within Dyno is to detect contacts between objects so
 * that contact forces can be computed by a dynoContactor.  Users can
 * also use it for more general collision detection needs.
 */
class dynoCollisionDetector : public synObject {
  int pairsDirty;

 public:
  /// the ID that will be assigned to the next triangle added to the system
  int currentTriId;

  /** the number of collisions detected in the most recent call to
   * checkCollisions(). */
  int numCollisions;

  /// the desired level of intra-mechanism collision detection.
  dynoSelfCollisionLevel checkSelfCollisions;

  /** indicates whether any links should be checked for collisions
   * with any other links.  When 0, only link-obstacle collisions
   * are checked for. */
  int checkMultiLink;

  /** indicates whether the collisions detect as part of contact computations
   * should be counted (added to numCollisions). */
  int countContactCollisions;

  /** indicates whether iTris should be created for each object, enabling
   * polyhedra intersections to be computed. */
  int createITris;

  /// objects that are part of mechanisms
  std::vector<std::unique_ptr<cdBody>> links;

  /// all other objects
  std::vector<std::unique_ptr<cdPolyhedronObstacle>> obstacles;

  /// combined list of objects (union of links and obstacles)
  std::vector<cdObject *> objects;

  /** the list of pairs of objects for which contacts should be computed
   * by computeIntersections() */
  std::vector<std::unique_ptr<cdPair>> contactPairs;

  /** the list of pairs of objects that should be checked for collisions
   * by checkCollisions() */
  std::vector<std::unique_ptr<cdPair>> checkPairs;

  MAKE_COVER_FUNCTIONS(dynoCollisionDetector);
  DECLARE_PARENT_CLASS(synObject);

  /// constructor
  dynoCollisionDetector(void);

  dynoCollisionDetector(const dynoCollisionDetector &) = delete;

  /// deallocates memory
  int cleanup(void);

  ////////////////////////////////////////
  // new methods for dynoCollisionDetector
  ////////////////////////////////////////

  /** computes the number of colliding polyhedra.  Returns it  and stores
   * it in numCollisions. Returns -1 on error. */
  int checkCollisions(int onlyFirst = 0);

  /** returns a cdObjectIntersection for each pair of intersecting objects, or
   * an empty list if there is an error */
  std::vector<cdObjectIntersection> computeIntersections(void);

  /** adds a cdBody for the specified link.  The cdBody is returned for
   * the caller's reference, but will be freed by the dynoCollisionDetector
   * when it is deleted.  If whichParts is non-NULL, then any of l's
   * mpolys that are do not belong to a part in whichParts will be ignored
   * when creating collision detection models.  This is useful when, for
   * example, wheel-terrain contacts are being computed and parts of the
   * wheel link that are not on the rim of the wheel should be ignored.
   * 'flags' indicates what collision/contact operations are desired; see
   * dynoCollisionOperation for definitions of the values that can be
   * bitwise or'd for 'flags'.
   */
  cdBody *addLinkModel(link *l, int flags,
                       std::vector<part *> *whichParts = NULL,
                       void *userData = NULL);

  /** adds 'o' to the list of obstacles.  Returns it for the caller's
   * reference; the dynoCollisionDetector owns it. */
  cdPolyhedronObstacle *addObstacle(std::unique_ptr<cdPolyhedronObstacle> o);

  /** removes 'o' from the list of objects and deletes it.  Returns 0 if it was
   * not in the list. */
  int removeObject(cdObject *o);

  /** creates the cdPairs for checking links against obstacles.
   * This method does not normally need to be called by users. */
  int createLinkObstaclePairs(void);

  /** creates the cdPairs for checking links against obstacles and other
   * links.  This method does not normally need to be called by users. */
  int createPairs(void);

  /// returns the i'th obstacle
  inline cdPolyhedronObstacle *getObstacle(int i) { return obstacles[i].get(); }

  /// returns the i'th object
  inline cdObject *getObject(int i) { return objects[i]; }

 protected:
  int clearPairs(void);

  int addObject(cdObject *o);

  inline cdPair *getContactPair(int i) { return contactPairs[i].get(); }
  inline cdPair *getCheckPair(int i) { return checkPairs[i].get(); }
};

typedef int(userContactCB)(void *userData, cdObjectIntersection *cdoi);

/** Detects collisions between objects and adds contact constraints and/or
 * influences to the dynamicSystem so that contact can be simulated.
 * Several types of contacts are available; see the enumerated type
 * contactType for definitions.  Currently, the static and dynamic
 * friction coefficients for a contact are computed as the product
 * of the coefficients for the two objects in contact.  This may
 * change in the future to use enumerated material types and a lookup
 * table for friction coefficients versus pairs of materials. */
class dynoContactor : public dynoComponent {
 protected:
  std::vector<std::unique_ptr<cdRecord>> recs;
  std::vector<std::unique_ptr<dynoContact>> newContacts;

 public:
  enum contactAction { CREATE = 0, UPDATE = 1, DEACTIVATE = 2, DELETE = 3 };

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoContactor);
  DECLARE_PARENT_CLASS(dynoComponent);

  /// constructor
  dynoContactor(void);

  /// destructor
  ~dynoContactor(void);

  /// the list of current contacts
  std::vector<std::unique_ptr<dynoContact>> contacts;

  /// link-to-contact-list mapping
  /// the first contact of each link; the others follow by dynoContact::next
  std::unordered_map<link *, dynoContact *> linkToContact;

  /// the dynoCollisionDetector used for initially detecting contact
  std::unique_ptr<dynoCollisionDetector> cd;

  /** indicates whether violation checking should be done.  This defaults
   * to 1 and normally does not need to be changed by users. */
  int checkViolations;

  /** the inter-penetration tolerance used for contacts.  Values in the
   * 1mm-1cm range are best, and the default is 0.005 (5mm).  Smaller
   * values may slow simulation, while larger values allow more
   * penetration between objects. */
  double tol;

  /** The different types of contacts in the system.
   * <ul>
   * <li>OBSTACLE - the object is an obstacle.
   * <li>USER - a user-specified callback should be called when
   * contacts are detected for the specified object.
   * <li>FRICTIONLESS - the object is a link and contacts should be
   * modeled as frictionless point contacts.
   * <li>POINT - the object is a link and contacts should be modeled
   * as point contacts with static and dynamic friction
   * <li>CYLINDER - the object is a link and contacts should be
   * modeled as rolling contacts.  Wheel-specific contact patch
   * calculations are used for CYLINDER contacts.
   * <li>SPHERE - the object is a sphere and contacts should be
   * modeled as rolling contacts.
   * <li>COMPLIANT - (not currently supported)
   * <li>DETECT_ONLY - Prints a message when collisions are detected and
   * the verbose level is SO_INFO or higher, and calls a user-defined
   * callback if one was supplied.
   * </ul>
   */
  enum contactType {
    OBSTACLE = 0,
    USER = 1,
    FRICTIONLESS = 2,
    POINT = 4,
    CYLINDER = 8,
    SPHERE = 16,
    COMPLIANT = 32,
    DETECT_ONLY = 64
  };

  int update(int &violated, int shortCircuit);

  /** adds l to the contactor.  contactType indicates the type
   * of contact to be created for the object.  muS and muD are the
   * object's static and dynamic coefficients of friction.  If whichParts
   * is non-NULL, then any mpolys that do not belong to a part
   * in whichParts will be ignored.
   *
   * 'flags' indicates what collision/contact operations are desired; see
   * dynoCollisionOperation for definitions of the values that can be
   * bitwise or'd for 'flags'.
   *
   * Returns the cdRecord created for
   * the link, in case the caller wishes to change any of its values, or
   * NULL if there's an error. */
  cdRecord *addLink(link *l, contactType type, double muS, double muD,
                    int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS,
                    std::vector<part *> *whichParts = NULL,
                    userContactCB *cb = NULL, void *userData = NULL);

  /** adds l to the contactor.  contactType must be either SPHERE
   * or CYLINDER.  muS and muD are the object's static
   * and dynamic coefficients of friction, and wheel-specific geometry
   * information is supplied in 'winfo'. If whichParts
   * is non-NULL, then any mpolys that do not belong to a part
   * in whichParts will be ignored.
   *
   * 'flags' indicates what collision/contact operations are desired; see
   * dynoCollisionOperation for definitions of the values that can be
   * bitwise or'd for 'flags'.
   *
   * Returns the cdRecord created for
   * the link, in case the caller wishes to change any of its values, or
   * NULL if there's an error. */
  cdRecord *addRollingLink(link *l, contactType type, double muS, double muD,
                           dynoWheelInfo *winfo,
                           int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS,
                           std::vector<part *> *whichParts = NULL);

  /** adds a fixed object with the specified friction coefficients to the
   * contactor, which will own it. Returns the cdRecord created for the
   * object, or NULL if there's an error. */
  cdRecord *addFixedObject(std::unique_ptr<mpoly> p, double muS, double muD);

  /** adds m's links to the contactor.  type, muS and muD will be used for
   * all links in the object.  If more specific control over friction
   * coefficients, contact types, and collision/contact computations is
   * desired, addLink() and addRollingLink() can be used instead.
   *
   * 'flags' indicates what collision/contact operations are desired; see
   * dynoCollisionOperation for definitions of the values that can be
   * bitwise or'd for 'flags'.
   *
   *
   * If cb is non-NULL, then it will be called
   * when any contacts are detected */
  int addMechanism(mechanism *m, contactType type, double muS, double muD,
                   int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS,
                   userContactCB *cb = NULL, void *userData = NULL);

  /// removes l from the contactor and frees any associated memory
  int removeLink(link *l);

  /// removes p from the contactor and deletes it
  int removeObject(mpoly *p);

  /** removes the indicated object from the contactor and frees any
   * associated memory, including rec. Note: this should only be used
   * for objects, not links. */
  int removeObject(cdRecord *rec);

  /// returns the number of contacts
  inline int numContacts(void) const { return isize(contacts); }

  /// returns the i'th contact
  inline dynoContact *getContact(int i) { return contacts[i].get(); }

  /// returns the number of cdRecords
  inline int numRecords(void) const { return isize(recs); };

  /// returns the ith cdRecord
  inline cdRecord *getRecord(int i) { return recs[i].get(); }

  /// checks objects for collisions, but doesn't compute contacts
  int checkCollisions(int onlyFirst = 1);

  /// Resets state; deletes contacts
  int reset(void);

 protected:
  int findExistingContact(dynoContact *dc);
  int computeContacts(int shortCircuit);
  int updateContacts(void);
  std::unique_ptr<dynoContact> newContact(cdRecord *cdrLink, cdRecord *cdrOther,
                                          std::unique_ptr<contactPatch> p);
  int makeContact(std::unique_ptr<dynoContact> c);
  /// deletes the influence or constraint of the contact
  int deleteContactObject(dynoContact *c);
  /// deletes the i'th contact, and its influence or constraint
  int breakContact(int i);
  cdRecord *addLinkRecord(std::unique_ptr<cdRecord> rec, int flags,
                          std::vector<part *> *whichParts);
  /// removes the i'th record and its object, or the cdBody of its link
  void removeRecord(int i);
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
  dynoWheelInfo(void) {}

  /// constructor
  dynoWheelInfo(link *L, const tmatrix &WheelCoords, double Width,
                double Radius) {
    l = L;
    wheelCoords = WheelCoords;
    width = Width;
    radius = Radius;
  }

  /// updates worldToWheel, wheelToWorld, center, and omega.
  void update(void);
};

typedef int(collisionObjectCB)(void *userData, dynoContact *c,
                               dynoContactor::contactAction action);

//######################################################################
//
// cdRecord
//
//######################################################################

/// bookkeepping class used by dynoContactor.
class cdRecord {
 public:
  /// the link (if any) for the object
  link *l;

  /// the obstacle (if any) for the object
  cdPolyhedronObstacle *o;

  /// the type of contact
  dynoContactor::contactType type;

  /// user callback function for computing contact conditions
  userContactCB *contactCB;

  /// user data for contactCB
  void *contactCBdata;

  /** user callback function for creating/updating contact object
   * (e.g. creating a dynoObject for the contact)
   */
  collisionObjectCB *objectCB;

  /// user data for objectCB;
  void *objectCBdata;

  /// object that created the cdRecord
  synObject *owner;

  /// static friction
  double muS;

  /// dynamic friction
  double muD;

  /// stiffness
  double kp;

  /// damping
  double kv;

  /// constructor
  cdRecord(link *L, dynoContactor::contactType Type, double MuS, double MuD,
           userContactCB *CB = NULL, void *UserData = NULL,
           collisionObjectCB *coCB = NULL, void *collisionCBdata = NULL) {
    l = L;
    type = Type;
    muS = MuS;
    muD = MuD;
    contactCB = CB;
    contactCBdata = UserData;
    objectCB = coCB;
    objectCBdata = collisionCBdata;
    kp = kv = -1;
    o = NULL;
    owner = NULL;
  }

  /// constructor
  cdRecord(cdPolyhedronObstacle *O, double MuS, double MuD) {
    o = O;
    muS = MuS;
    muD = MuD;
    l = NULL;
    type = dynoContactor::OBSTACLE;
    contactCB = NULL;
    contactCBdata = NULL;
    objectCB = NULL;
    objectCBdata = NULL;
    kp = kv = -1;
    owner = NULL;
  }
};

//######################################################################
//
// class dynoContact
//
//######################################################################
/// contact constraint/influence/patch container class.
class dynoContact {
 public:
  /// the link acted on by the contact
  link *l;

  /// the second link acted on by the contact, or NULL if a fixed object
  link *l2;

  /** the point of contact on the link, in world coordinates; or the
   * point of contact on the second link, in the second link's coordinates
   */
  triple xcontact;

  /// the point of contact on the link, in link coordinates
  triple xlink;

  /// the point of contact on the other object or link, in world coordinates
  triple xworld;

  /// the contact normal, in world coordinates
  triple n;

  /// the contact displacement
  triple xdisp;

  /// indicates whether the contact is sliding
  int sliding;

  /// the depth of interpenetration of the contact
  double depth;

  /// the maximum depth for the contact so far (over time)
  double maxDepth;

  /// the cdRecord for the link
  cdRecord *cdr1;

  /// the cdRecord for the other object
  cdRecord *cdr2;

  /// the contact patch for the contact
  std::unique_ptr<contactPatch> patch;

  /// influence or constraint for contact
  dynoObject *contactObj;

  /// user-specified callback for creating/modifying contactObj
  collisionObjectCB *objectCB;

  /// user-specified data passed to objectCB
  void *objectCBdata;

  /// the last time the contact was active
  double lastTimeActive;

  /// linked-list pointer
  dynoContact *next;

  /// indicates whether the contact is currently active
  int active;

  /// constructor
  inline dynoContact(void) {
    sliding = 0;
    l = l2 = NULL;
    contactObj = NULL;
    cdr1 = cdr2 = NULL;
    next = NULL;
    lastTimeActive = 0;
    active = 0;
    objectCB = NULL;
    objectCBdata = NULL;
  }

  // defined where contactPatch is complete
  ~dynoContact(void);
  dynoContact &operator=(dynoContact &&other);
};

//@}

#endif /* INCdynoCollision_h */
