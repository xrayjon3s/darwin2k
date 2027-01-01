//######################################################################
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
// $Id: configuration.h,v 1.4 2002/01/31 07:51:45 xrayjones Exp $
//
// Change history:
//   $Log: configuration.h,v $
//   Revision 1.4  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.3  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.49  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.48  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.47  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.46  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//   Revision 1.45  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//   Revision 1.44  2001/12/12 22:42:56  xrayjones
//   Fixed bug re: tool::contactParts
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/** @name configuration.h
 * @memo Class declarations for modules, configurations, and related classes.
 * @see modules.h
 * @see payload
 */
//@{

#ifndef INCconfiguration_h
#define INCconfiguration_h

#ifdef D2K_INTERNAL
#include <optional>
#include <mathClasses.h>
#include <containers.h>
#include <synObject.h>
#else
#include <darwin2k/mathClasses.h>
#include <darwin2k/containers.h>
#include <darwin2k/synObject.h>
#endif

// dyno classes
class part;
class connector;
class link;
class joint;
class assembly;
class ownerSegment;
class mechanism;
class dynamicSystem;
class dynoLimiter;
class dynoContactor;
class rigidClosure;

class cfgComponent;
class param;
class attachment;
class serialChain;
class endPointRec;
class configuration;
class linkForceContext;
class componentContext;
class component;
class payload;

//######################################################################
// constEnum - values for const flags
//######################################################################

/** values for parameter and attachment const flags.
 * <ul>
 * <li> VAR - parameter/attachment may be modified by the synthesizer
 * <li> CONST - parameter/attachment may not be modified by the synthesizer
 * <li> COMMP - Commonality-preserving.  Used temporarily in
 * commonality-preserving crossover operator to indicate that a common
 * subgraph should appear in each offspring.
 * <li> SUBP - Subgraph Preserving.  Like COMMP, but permanent, so that
 * a subgraph effectively becomes an Automatically Defined Module
 * and is present in all descendants of a cfg.
 * </ul>
 */
enum constEnum {
  VAR = 0,
  CONST,
  COMMP,
  SUBP,
};

//######################################################################
//
/// param - represents properties of a module or configuration.
//
//######################################################################

class param {
 public:
  /// indicates whether the parameter can be changed
  constEnum constFlag;

  /// the number of bits used to represent the value
  unsigned long bits;

  /** the minimum floating-point value represented by the parameter;
   * corresponds to an ival of 0
   */
  double min;

  /** the minimum floating-point value represented by the parameter;
   * corresponds to an ival of 2^(bits)-1
   */
  double max;

  /// the integer / bitstring representation of the parameter value
  unsigned long ival;

  /// the floating-point representation of the parameter value
  double val;

  /// selects a random ival
  void randomize(void);

  /// computes the ival corresponding to the current value of val
  int computeIval(void);

  /// computes the val corresponding to the current value of ival
  double computeVal(void);

  /// equality operator
  friend int operator==(const param &p1, const param &p2);

  /// inequality operator
  inline friend int operator!=(const param &p1, const param &p2) {
    return !(p1 == p2);
  }
};

/// function to validate a parameter value
typedef int (*paramValidFn)(param p, void *dat);

/** structure for (optionally) adding name and validation information
 *   for parameters in a module
 */
struct paramSpec {
  /// name of the parameter
  const char *name;
  /** unit of the values, which is part of the name in configuration files.  Has
   * to be one of those in jsonUnits.cxx, or "" if there is none */
  const char *unit;
  /// short description of parameter (including units)
  const char *description;
  /// a default value for parameter
  double default_val;
  /// optional function to check for legal param
  paramValidFn validateFn;
  /// optional data to pass to validateFn
  void *validateFnData;
  /// name of component class if this is a component selection parameter
  const char *componentClassName;
};

/** structure for (optionally) adding name and description for
 *   a module's connectors
 */
struct connectorSpec {
  /// name of the connector
  const char *name;
  /// short description of connector
  const char *description;
};

/// declares data members (depTab) and methods for modules w/ components
#define DECLARE_COMPONENT_MEMBERS(needsContext)                           \
  static std::vector<std::vector<int>> depTab;                            \
  inline virtual const std::vector<std::vector<int>> *compDepTable(void)  \
      const {                                                             \
    return &depTab;                                                       \
  }                                                                       \
  inline virtual int requiresContext(void) const { return needsContext; } \
  static int initializeDependencyTable(void)

//######################################################################
//
// module
//
//######################################################################

/** An object representing part of a robot.
 * <u>Overview</u>
 * A module represents part of a robot.  A module might represent
 * a robot link, tool, base, or joint of varying complexity: one module
 * class may represent a simple, hollow tube serving as part of a
 * manipulator link, while another may be an entire mobile robot
 * with multiple manipulators.  Each module may have one or more parameters
 * which determine the module's properties, such as geometric dimensions
 * or the selection of a motor and gearbox from a list of components.
 * Modules provide an easy way for users and the synthesizer to construct
 * robots.<p>
 *
 * <u>Module types</u>
 * There are four general types of modules: links, tools, joints, and
 * bases.  Links are the least 'special' of modules; they have no special
 * methods.  Tools have methods for locating an end-effector's tool
 * control point (TCP), while joints and bases can have active or passive
 * degrees of freedom to allow the robot to move.  Tools, joints, and bases
 * all define their own methods, which may be overridden by derived classes.
 * All of the basic module types are abstract base classes; actual modules
 * must be created from derived classes which provide specific methods.
 * <p>
 * <u>Connecting modules</u>
 * Modules are connected to each other by attachments to form
 * a robot, called a 'configuration'.  The attachments are made between
 * connectors on different modules.  The configuration's module graph is
 * directed and acyclic, and each  module's 'ref' member indicates the
 * index of the module in the  configuration's list of modules.
 * A module that has an outgoing attachment is called the parent module
 * of the modules on the other end of the attachment.  To force the
 * configuration graph to be directed, every child module must have a higher
 * value of 'ref' than its parent.  Each module's list of attachments only
 * includes attachments to children (modules with a higher ref).  The
 * the attachment list is sorted by connector ID.  Functions
 * which modify configurations & modules should preserve this property.
 *
 */
//######################################################################

class module : public synObject {
  friend class configuration;

 protected:
  module(void);

 public:
  /** Indicates the general type of module:
   *<ul>
   *<li> BASE - the module is specialized to represent a fixed or mobile
   * robot base.
   *<li> TOOL - the module represents a robot's tool or end-effector
   *<li> LINK - the module is an internal link for a robot, and has
   * no degrees of freedom
   *<li> JOINT - the module represents one or more robot joints, and adds
   * degrees of freedom to the robot.
   *</ul>
   */
  enum subType { BASE, TOOL, LINK, JOINT };

  /**
   * Indicates the handedness of a module.  Handedness is defined in a
   * class-specific manner: some modules may not use handedness at all,
   * while others will reflect module geometry about an axis depending
   * on the handedness.
   *<ul>
   * <li> LEFT - the module's geometry should be instantiated in a left-handed
   * way.
   * <li> RIGHT - the module's geometry should be instantiated in a left-handed
   * way.
   * <li> INHERIT - the handedness of the module's geometry should be inherited
   * from the module's parent.
   * </ul>
   */
  enum handedness { LEFT, RIGHT, INHERIT };

  MAKE_ABSTRACT_COVER_FUNCTIONS(module);
  DECLARE_PARENT_CLASS(synObject);

  /// a counter used to give each module a unique identifier
  static thread_local int currentID;

  /// the rotation applied to a connector when connecting two modules
  static const tmatrix connectionRotation;

  /// pointer to configuration
  configuration *cfg;

  /// index of module in cfg's module list
  int ref;

  /// true if used for instantiating only
  bool isPrototype;

  /// indicates left/right for some modules
  handedness whichSide;

  /// parent module; only set if !isPrototype
  module *parent;

  /// assembly of module's parts
  std::unique_ptr<assembly> as;

  /// list of parameters
  std::vector<std::unique_ptr<param>> params;

  /// list of attachments
  std::vector<std::unique_ptr<attachment>> attachments;

  /// list of components
  std::unique_ptr<std::vector<const component *>> components;

  /// components for parameters
  const componentContext *context;

  //##############################
  // methods
  //##############################

  module(const module &other);
  virtual ~module(void);

  //##############################
  // virtual methods
  //##############################

  /** @name Virtual methods.
   * These methods encapsulate the class-specific properties and
   * capabilities of modules.  Many of these methods are pure virtual
   * to force derived classes to override them.
   */
  //@{

  /// creates the parts and joints composing the module's geometry
  virtual int createGeometry(handedness which) = 0;

  /// indicates the general type (link, tool, base, or joint) of the module
  virtual subType type(void) const = 0;

  /// convenience function; returns 1 if the module is a base, 0 otherwise.
  inline virtual int isBase(void) const { return 0; }

  /// returns the number of parameters
  virtual int numParams(void) const = 0;

  /// (optionally) returns a specification for module parameters
  virtual paramSpec *getParamSpec(void) const { return NULL; }

  /// returns the number of connectors
  virtual int numConnectors(void) const = 0;

  /// (optionally) returns a specification for module parameters
  virtual const connectorSpec *getConnectorSpec(void) const { return NULL; }

  /** indicates whether the module uses a component context to select
   * components
   */
  virtual int requiresContext(void) const = 0;

  /// returns a pointer to the component dependency table, if one exists
  virtual const std::vector<std::vector<int>> *compDepTable(void) const {
    return NULL;
  }

  /** any links that should be allowed to have collisions (possibly
   * due to the use of a simplified collision detection model
   * should be dealt with here.  See the collisionDetector class for more
   * information */
  virtual int addAdditionalIgnoredCDPairs(void) { return 1; }

  /** a method called by configuration::init after all modules and the
   * resulting mechanism have been instantiated.  Actions such as setting
   * the initial angles of a module's joints can be done in this function.
   */
  virtual int postInstantiationInit(void) { return 1; }

  /// indicates whether the module has dynamic constraints.
  virtual int hasDynamicConstraints(void) { return 0; }

  /// creates the module's dynamic constraints (if any)
  virtual int addDynamicConstraints(void) { return 1; }

  /// kinematically enforces the module's constraints.
  virtual int enforceConstraints(void) { return 1; }

  /** allows variables to be updated before evaluting the constraint
   * dynamic equations. */
  virtual int updateConstraintDynamicValues(void) { return 1; }

  /// computes the deflections of a module's links
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot) {
    trans = 0;
    rot = 0;
    return 1;
  }

  /** checks link forces to ensure that breaking strengths aren't exceeded.
   * returns safety factor, or a negative number on error.  By default,
   * module::checkInternalForces() returns 10.
   */
  virtual double checkInternalForces(void) { return 10; }

  //@}

  //##############################
  /// @name  component-related functions
  //##############################
  //@{
  /** Lists the components that a parameter can select, in the order of its
   * values: those in the context's list that are compatible with the components
   * that the parameter depends on.  Returns 0 if the parameter does not select
   * a component. */
  int getCompatibleComponents(int param, std::vector<component *> *list) const;

  /// Returns the component that a parameter selects, or NULL if there is none
  const component *getComponent(int whichParam);

  int computeMaximumNumComponents(int param,
                                  const std::vector<int> *depParams) const;
  int computeComponentParameterSizes(void);
  //@}

  //##############################
  /// @name  convenience functions
  //##############################

  //@{
  /// returns the number of attachments to child modules
  inline int numAttachments(void) const { return isize(attachments); }

  /// returns the i'th connector
  inline connector *getConnector(int i);

  /// returns the i'th parameter
  inline param *getParam(int i) { return params[i].get(); }

  /// returns the i'th attachment
  inline attachment *getAttachment(int i) { return attachments[i].get(); }

  /// returns the number of children (== number of attachments)
  inline int numChildren(void) const { return isize(attachments); }

  inline module *getChildPrototype(int i);

  //@}

  inline const connector *getConnector(int i) const;
  inline const param *getParam(int i) const { return params[i].get(); }
  inline const attachment *getAttachment(int i) const {
    return attachments[i].get();
  }

  /**
   * returns a list of dependencies (if any) for the indicated parameter.
   * see src/d2k/db/componentDB.cxx and src/d2k/modules/components.cxx
   * for more information on components.
   */
  inline const std::vector<int> *getDependencies(int whichParam) {
    const std::vector<std::vector<int>> *l = compDepTable();
    if (l && !(*l)[whichParam].empty()) return &(*l)[whichParam];
    return NULL;
  }

  /** equality operator.
   * compares the module's parameters and const flags
   */
  friend int operator==(const module &m1, const module &m2);

  /** inequality operator.
   * compares the module's parameters and const flags.
   */
  inline friend int operator!=(const module &m1, const module &m2);

 protected:
  void assignConnectorIDs(void);
  static module *instantiate(module *prototype, handedness which);
  int makeConnection(attachment *att, module *other);
};

//######################################################################
//
// dofModule - abstract class for modules w/ degrees of freedom
//
//######################################################################
/// derived module class for modules with degrees of freedom
class dofModule : public module {
 public:
  /// a list of the module's joints
  std::vector<joint *> joints;

  MAKE_ABSTRACT_COVER_FUNCTIONS(dofModule);
  DECLARE_PARENT_CLASS(module);

  // methods inherited from module
  virtual subType type(void) const = 0;

  // methods added by dofModule
  virtual int numDOF(void) const = 0;

  /// returns the maximum velocity for the specified DOF and joint
  virtual double maxVel(joint *jt, int dof) const = 0;

  /// returns the maximum torque for the indicated DOF given current velocity
  virtual double maxTorque(joint *jt, int dof, int isBraking) const = 0;

  /// returns the continuous torque rating for the indicated DOF
  virtual double contTorque(joint *jt, int dof) const = 0;

  /// returns the power used by the indicated DOF, given current vel & torque
  virtual double power(joint *jt, int dof) const = 0;

  /// returns 1 if the joint is passive, 0 if actuated
  virtual int isPassive(joint *jt, int dof) const = 0;

  /// returns the number of joints
  inline int numJoints(void) const { return isize(joints); }

  /// returns the i'th joint
  inline joint *getJoint(int i) { return joints[i]; }

  inline const joint *getJoint(int i) const { return joints[i]; }
};

//######################################################################
//
// bodyPoint - used by baseModules for planning & stability calculations
//
//######################################################################
typedef struct {
  part *p;        // part the point is on
  triple x;       // coordinates of point in part's frame
  triple xlink;   // coordinates of point in part's link's frame
  triple xworld;  // world coords of point
} bodyPoint;

//######################################################################
//
// baseModule
//
//######################################################################

/// Derived module class representing a fixed or mobile robot base.
class baseModule : public dofModule {
 protected:
  int _useFullMotion;  // use full degrees of freedom
  double cmdDist;
  double cmdAng;
  std::vector<std::vector<double>> cmdList;

  baseModule(void);
  virtual int computeCommands(void);

 public:
  /** Indicates the type of motion for the base's root link.  These
   * meanings are identical to those of the mechanism::baseMotionType enum.
   * <ul>
   * <li> FIXED_BASE - the base is fixed and has no degrees of freedom
   * <li> PLANAR_BASE - the base can move freely in the plane and thus
   * has 3 DOFs
   * <li> FREE_BASE - the base can move freely in space, and thus has 6 DOFs
   * </ul>
   */
  typedef enum { FIXED_BASE, PLANAR_BASE, FREE_BASE } baseMotionType;

  /// jacobian
  std::unique_ptr<matrix> J;
  /// relative cost of movement, currently disabled
  double cost;

  /// vertices of support polygon. Used for computing stability
  std::vector<bodyPoint> supportPts;

  /// a point that should always be inside the base's support polygon
  bodyPoint stablePt;

  std::vector<bodyPoint> controlPts;
  std::vector<bodyPoint> boundingPts;

  /// the type of motion (none, planar, or spatial) performed by the base
  baseMotionType baseType;

  MAKE_ABSTRACT_COVER_FUNCTIONS(baseModule);
  DECLARE_PARENT_CLASS(dofModule);

  /// constructor
  baseModule(const baseModule &other);

  /// destructor
  ~baseModule(void);

  //##############################
  // methods inherited from module
  //##############################

  virtual int isBase(void) const { return 1; }
  virtual subType type(void) const { return module::BASE; }

  //##############################
  // methods inherited from dofModule
  //##############################
  virtual int numDOF(void) const;
  virtual double maxVel(joint *jt, int dof) const { return 1e6; }
  virtual double contTorque(joint *jt, int dof) const { return 0; }
  virtual int isPassive(joint *jt, int dof) const { return 1; }
  virtual double power(joint *jt, int dof) const { return 0; }
  virtual double maxTorque(joint *jt, int dof, int isBraking) const {
    return 0;
  }

  //##############################
  /// @name new methods for baseModule
  //##############################
  //@{

  /// returns a pointer to the link that should be used as the mechaism root
  virtual link *getDesiredRootLink(void);

  /** returns 1 if the base's motion is holonomic, 0 otherwise.  This is
   * only used by the motionPlanner class. */
  virtual int isHolonomic(void) const { return 1; }

  virtual int update(void) { return 1; }
  virtual double maneuverRadius(void) const { return 0; }
  //@}

  //##############################
  // motion planning
  //##############################

  /** @name Class-specific motion planning methods.
   * See motionPlanner. */
  //@{
  virtual int getKinematicState(double *state) const;
  virtual int setKinematicState(const double *state);
  virtual int integrateCommand(double *cmd, double *state, double *newState);
  virtual int executeCommand(int i);
  virtual int executeCommand(double *cmd);

  void setFullMotion(int flag);
  int useFullMotion(void) { return _useFullMotion; }
  void computeSupportPolygon(void);
  void computeControlPoints(void);
  void computeBoundingPoints(void);

  void getCommand(int i, double *cmd);
  void setCommandDistance(double dist, double ang);
  inline double getCommandDistance(void) { return cmdDist; }
  inline int numCommands(void) const { return isize(cmdList); }
  void computeConstantCommand(vector &cmd, double *goalState);
  //@}

  //##############################
  /// @name Jacobian-related routines
  //##############################
  //@{

  /// allocates a jacobian matrix for the base
  void allocateJacobian(void);

  /// computes a gradient vector used for joint-limit avoidance
  virtual int computeLimitGradient(vector &v, int offset = 0);

  /// computes a jacobian matrix for the base.
  virtual int computeJacobian(matrix &J, link *endLink, const triple &worldPt,
                              int includeRotations = 1);

  /** Computes a jacobian for a base that drives on the ground, whose normal is
   * the base's z axis.  Its x axis points sideways, and y forward.
   * @param sideways  whether it can move sideways
   * @param turning  whether it can turn on the spot */
  int computeDrivingJacobian(matrix &J, const triple &worldPt, bool sideways,
                             bool turning);
  //@}
};

//######################################################################
//
// jointModule
//
//######################################################################
/// abstract class for modules representing joints
class jointModule : public dofModule {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(jointModule);
  DECLARE_PARENT_CLASS(dofModule);

  // methods inherited from module
  inline virtual subType type(void) const { return module::JOINT; }
};

//######################################################################
//
// linkModule
//
//######################################################################
/// abstract class for modules representing links
class linkModule : public module {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(linkModule);
  DECLARE_PARENT_CLASS(module);

  // inherited from module
  inline virtual subType type(void) const { return module::LINK; }
};

//######################################################################
//
// toolModule
//
//######################################################################
/** abstract class for modules representing tools or end-effectors.
 *
 * This class defines a new virtual method 'addContactInfo', which adds
 * a tool's contact geometry to a dynoContactor so that intersection and
 * contact calculations can be performed.  If 'contactParts' is non-NULL,
 * then only those parts in it will be added; otherwise, all tool parts
 * are added.
 */
class toolModule : public module {
 public:
  /// orientation of TCP in tcpPart's ref frame
  quaternion q;

  /// position of TCP in tcpPart's ref frame
  triple x;

  /// TCP orientation in link's ref frame.  computed by computeLinkCoords.
  quaternion qlink;

  /// TCP position in link's ref frame.  computed by computeLinkCoords.
  triple xlink;

  /// part that TCP is attached to
  part *tcpPart;

  /** Stiffness coefficient for compliant tools.  This is used for
   * setting the properties of compliant contacts between the tool
   * and other objects. */
  double kp;

  /** Damping coefficient for compliant contacts.  This is used for
   * setting the properties of compliant contacts between the tool
   * and other objects. */
  double kv;

  /** a list of parts that should be added to the dynoContactor.  If NULL,
   * then all parts will be added. */
  std::vector<part *> *contactParts;

  /** calls dynoContactor::addLink with tcpPart->l and contactParts.
   * The contact type is set to POINT or COMPLIANT based on the return
   * value of isCompliant(), and friction coefficients are 1.0.
   * (note that the module's coefficients get multiplied by the terrain
   * coefficients to compute the actual friction coefficients for the
   * contact).  This will probably change in the future to allow materials
   * to be specified for the module and other objects.  The actual friction
   * coefficients can then be looked up in a table of material pairs.
   * 'flags' indicates what collision/contact operations should be performed,
   * and is a bitwise-OR of dynoCollisionOperation values.
   * @see dynoCollisionOperation
   * @see dynoContactor
   * @see locomotion.h
   */
  virtual int addContactInfo(dynoContactor *dc, int flags);

  /// indicates whether rigid or compliant contacts should be used
  virtual int isCompliant(void) { return 0; }

  MAKE_ABSTRACT_COVER_FUNCTIONS(toolModule);
  DECLARE_PARENT_CLASS(module);

  /// constructor
  toolModule(void) {
    q = quaternion(1, 0, 0, 0);
    x = triple(0, 0, 0);
    contactParts = NULL;
    kp = kv = -1;
  }

  /// copy constructor
  toolModule(const toolModule &other);

  // inherited from module
  inline virtual subType type(void) const { return module::TOOL; }

  /// computes the link coordinates of the TCP
  int computeLinkCoords(void);

  /// returns the position and orientation of the TCP in world coordinates
  inline void getWorldCoords(triple &xworld, quaternion &qworld) const;

  /// returs the position of the TCP in world coordinates
  inline triple getWorldPt(void) const;
};

//######################################################################
//
// attachments - for specifying connections between modules
//
//######################################################################
/** Specifies attachments between two connectors from different modules.
 * attachments belong to a parent module and specify connections to
 * the child modules of the parent.  Each attachment has a const-flag
 * indicating whether it may be changed by the synthesizer, and a twist
 * parameter specifying the twist angle (in degrees) about the connection
 * axis.  When connecting two modules through an attachment, the child
 * module's connector is rotated by 180 degrees about its y axis, and then
 * the child module is oriented so that the two connectors are coincident.
 */
class attachment {
 public:
  /// this module (the parent)'s ref
  int moduleRef;

  /// index of the connector on this module (the parent)
  int connectorID;

  /// index of other (child) module (-1 if nil)
  int otherModuleRef;

  /// index of the connector on the other (child) module
  int otherConnectorID;

  /// twist (in degrees) about the z axis of the connection
  param twist;

  /// indicates whether the connection may be modified by the synthesizer
  constEnum constFlag;

  /// left or right instantiation?
  module::handedness whichSide;

  /// equality operator
  friend int operator==(const attachment &att1, const attachment &att2);

  /// inequality operator
  inline friend int operator!=(const attachment &att1, const attachment &att2) {
    return !(att1 == att2);
  }
};

//######################################################################
//
// endPointRec - stores data on each endpoint in a cfg
//
//######################################################################
/// stores data on each of a configuration's end effectors

class endPointRec {
 public:
  /// the index of the serial chain to which the end effector belongs
  int chainIndex;

  /// the index of the link containing the end effector
  int linkIndex;

  /// a pointer to the serial chain to which the end effector belongs
  serialChain *c;

  /// the link containing the end effector
  link *l;

  /// the tool module that created the end effector
  toolModule *tool;

  /// the world-space force currently being applied by the end effector
  triple tipForce;

  /// the world-space moment currently being applied by the end effector
  triple tipTorque;

  /// a pointer to user-specified data
  synObject *userData;

  /// the offset into the configuration's of Jacobian
  int rowOffset;

  /// the current world-space location of the end effector's TCP
  triple xworld;

  /// the current world-space orientation of the end effector's TCP
  quaternion qworld;

  /// indicates whether a payload is currently attached to the TCP
  int usePayload;

  /// indicates whether tipForce and tipTorque are being applied
  int useAppliedForce;

  /// the payload attached to the TCP (when usePayload == 1)
  payload *pl;

  /** a constraint to keep the payload attached to the TCP (not used
   * during kinematic simulation)
   */
  rigidClosure *plConstraint;
};

//######################################################################
//
// serialChain
//
//######################################################################
/** A series of links connected by joints.
 */
class serialChain {
 protected:
  friend class configuration;
  friend class baseModule;

  // the forces and torques on the links that have end points
  std::vector<std::optional<triple>> tipForce;
  std::vector<std::optional<triple>> tipTorque;
  std::vector<triple> F;
  std::vector<triple> N;
  std::vector<triple> f;
  std::vector<triple> n;
  std::vector<double> torque;

  std::vector<triple> vDot;
  std::vector<triple> vcDot, omega, omegaDot;

 public:
  /// the configuration to which the chain belongs
  configuration *cfg;

  /// a list of the serial chain's links
  std::vector<link *> links;

  /// a list of the joints that connect the chain's links
  std::vector<joint *> joints;

  /// a list of the child serial chains that branch from the end of this one
  std::vector<serialChain *> children;

  /// a list of the end effectors attached to the chain's links
  std::vector<endPointRec *> endPoints;

  /// the parent chain, if any
  serialChain *parent;

  /// the index of the serial chain in the configuration's list of chains
  int index;

  /** the offset of the serial chain's variables in the configuration's
   * pos and vel vectors */
  int offset;

  /// the number of DOFs in the serial chain
  int numDOFs;

  /// the cost associated with moving each DOF in the chain
  vector cost;

  /// constructor
  serialChain(configuration *cfg);

  /// destructor

  /// computes the torque required to cause a chain's motion
  void computeTorques(void);

  /// computes a gradient vector used for joint-limit avoidance
  void computeLimitGradient(vector &v, int offset = 0);

  /// computes the jacobian matrix for the specified endpoint
  int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt,
                      int startRow, int includeRotations = 1);

  /// computes the mass and center of gravity of the chain
  void computeCG(double &m, triple &cg) const;

  /// computes the mass of the chain
  double computeMass(void) const;

  /** locks or unlocks all joints in the serial chain, and parent chains
   * if recurse is set */
  void setChainLock(int val, int recurse = 1);

  /// locks or unlocks all DOFs of the indicated joint
  int setJointLock(int whichJoint, int val);

  /// accesses the i'th entry for the chain in cfg->pos
  inline double &pos(int i);

  /// accesses the i'th entry for the chain in cfg->pos
  inline double &vel(int i);

  /// accesses the i'th entry for the chain in cfg->pos
  inline double &acc(int i);

  inline double pos(int i) const;
  inline double vel(int i) const;
  inline double acc(int i) const;

  /** computes the joint torques required to cause the acceleration
   * specified in the mechanism's acceleration vector */
  void computeTorque(const triple &baseAcceleration, const triple &baseOmega,
                     const triple &baseOmegaDot);

  //##############################
  /// @name convenience functions
  //##############################
  //@{

  /// returns the number of links in the serial chain
  inline int numLinks(void) const { return isize(links); }

  /// returns the number of joints in the serial chain
  inline int numJoints(void) const { return isize(joints); }

  /// returns the number of child chains
  inline int numChildren(void) const { return isize(children); }

  /// returns the i'th link
  inline link *getLink(int i) { return links[i]; }

  /// returns the i'th joint
  inline joint *getJoint(int i) { return joints[i]; }

  /// returns the i'th child
  inline serialChain *getChild(int i) { return children[i]; }

  /// returns the i'th endpoint record
  inline endPointRec *getEndPoint(int i) { return endPoints[i]; }

  inline const link *getLink(int i) const { return links[i]; }
  inline const joint *getJoint(int i) const { return joints[i]; }
  inline const serialChain *getChild(int i) const { return children[i]; }
  inline const endPointRec *getEndPoint(int i) const { return endPoints[i]; }

  /// returns the index of the i'th DOF in the configuration state vectors
  inline int ix(int i) const { return offset + i; }
  //@}

 protected:
  void allocateForceVariables(void);
  void updateEndpointDynamics(endPointRec *e);
  void clearForceAccumulators(void);
  void propagateVelocities(const triple &baseAcceleration,
                           const triple &baseOmega, const triple &baseOmegaDot);
  void propagateForces(const triple &tipForce, const triple &tipTorque);
  double checkInternalForces(void);
  int computeEndpointDeflections(double &dist, double &ang);
  int computeDeflections(triple &trans, quaternion &rot);
};

//######################################################################
/** blockRec - tracks where a serialChain's Jacobian & joint vars
 *   fit into the cfg's Jacobian and joint vector
 */
//######################################################################
class blockRec {
 public:
  /// the serial chain (or base, if NULL) associated with the block
  serialChain *c;

  /// the starting column of the block
  int startCol;

  /// the width of the block, which equals the number of DOFs in the base/chain
  int width;
};

//######################################################################
//
// configuration - represents a robot.
//
//######################################################################
/**
 * Represents a robot composed of parameterized modules.  Configurations
 * provide an abstract representation of a robot, allowing the synthesizer
 * to combine portions of different robots and create new robots by
 * adding and removing modules.  At the same time, configurations provide
 * a higher level of abstraction than a purely geometric or mechanical
 * representation of the robot, providing functionality such as
 * computation of Jacobian matrices and organization of links and joints
 * into serial chains.
 *
 * <u>Representation</u>
 * Each configuration
 * has two graphs describing the robot's modules: A directed, acyclic
 * graph of prototype modules in which multiple connections to
 * a module result indicate that the subgraph rooted at the module should be
 * reproduced, and a tree that is instantiated from the subgraph by
 * duplicating the subgraphs with multiple incoming attachments.  The
 * initial graph is composed of prototype modules, which do not have
 * any associated geometry.  The instantiation process generates
 * the tree and also creates a mechanical representation of the robot,
 * in the form of a 'mechanism' composed of 'link' and 'joint' objects
 * (defined in dyno.h).
 *
 */
class configuration {
  friend class module;

 public:
  /** Sets the current motion mode for the robot.
   * <ul>
   * <li> BASE_ONLY - only the base link's DOFs may be moved.
   * <li> CHAINS_ONLY - only the serial chain DOFs (i.e. not the
   * base link's DOFs) may be moved.
   * <li> ALL - all of the configuration's degrees of freedom may
   * be moved.
   * </ul>
   */
  enum motionMode { BASE_ONLY, CHAINS_ONLY, ALL };

 private:
  motionMode mode;

 public:
  static thread_local int verboseLevel;

  /// an identifier
  int id;

  /// an identifying label for the configuration; may be empty
  std::string label;

  /// the base module
  module *base;

  /// the mechanism for the configuration
  mechanism *mech;

  /// owns mech while it is not in a dynamicSystem
  std::unique_ptr<mechanism> ownedMech;

  /// the type of base motion
  baseModule::baseMotionType baseType;

  /// mapping from DOFs to joints
  std::vector<joint *> dofToJoint;

  /// local list of joints, in case mechanisms are split or joined
  std::vector<joint *> joints;

  /// local list of links, in case mechanisms are split or joined
  std::vector<link *> links;

  //##############################
  // kinematic members
  //##############################

  /// number of DOFs in the configuration's mechanism
  int numDOFs;

  /// number of DOFs of each of the robot's endpoints (typically 6)
  int endpointDOFs;

  /// total number of DOFs of the robots endpoints (i.e. # rows in jacobian)
  int outputDOFs;
  int endpointsCurrent;

  /// the robot's jacobian matrix
  std::unique_ptr<matrix> J;

  /** the position of each of the robot's degrees of freedom. this
   * is copied from the mechanism state by updateStateFromMech(). */
  vector pos;

  /** the velocity of each of the robot's degrees of freedom. this
   * is copied from the mechanism state by updateStateFromMech(). */
  vector vel;

  /// indicates whether joint torques should be computed for locked DOFs
  int computeLockedTorques;

  //##############################
  // lists
  //##############################

  /// a list of the modules comprising the robot
  std::vector<std::unique_ptr<module>> modules;

  /// a list of the task parameters for the configuration
  std::unique_ptr<std::vector<std::unique_ptr<param>>> taskParams;

  /// a list of serial chains
  std::vector<std::unique_ptr<serialChain>> chains;

  /// a list of the configuration's prototype modules
  std::vector<std::unique_ptr<module>> prototypes;

  /// a list of endPointRecs, one per tool module
  std::vector<std::unique_ptr<endPointRec>> endPoints;

  /// a list of blockRecs, used for composing the jacobian
  std::vector<std::unique_ptr<blockRec>> blocks;

  /// a list of modules that have dynamic constraints
  std::unique_ptr<std::vector<module *>> constrainingModules;

  /// a list of cfgComponents
  std::vector<cfgComponent *> cfgComponents;

  //##############################
  // methods
  //##############################

  /// constructor
  configuration(void);

  /// copy constructor
  configuration(const configuration &cfg);

  /// destructor
  ~configuration(void);

  /// instantiates the robot.  this should before doing any simulation.
  int init(dynamicSystem *ds);

  /// sets the motion mode (base only, chains only, or all)
  void setMotionMode(motionMode m);

  /// returns the current motion mode
  inline motionMode getMotionMode(void) const { return mode; }

  /// returns 1 if the base is mobile, or 0 if not
  inline int baseIsMobile(void) const;

  //##############################
  /// @name kinematics
  //##############################
  //@{

  void allocateCommands(void);
  void allocateJacobian(void);

  /** rigidly attaches pl to the indicated end effector.  Note
   * that the current pose of pl relative to the end effector will
   * be preserved; thus, callers should first call
   * payload::alignConnectorToPose() to ensure that one of the payload's
   * connectors is aligned with the tool's TCP */
  int setPayload(int toolIndex, payload *pl);

  /** rigidly attaches pl to the indicated end effector.  Note
   * that the current pose of pl relative to the end effector will
   * be preserved; thus, callers should first call
   * payload::alignConnectorToPose() to ensure that one of the payload's
   * connectors is aligned with the tool's TCP */
  int setPayload(endPointRec *pt, payload *pl);

  /// computes the jacobian for the configuration, storing it in J
  int computeJacobian(void);

  /// computes the jacobian for the specified chain
  int computeJacobian(matrix &Jc, serialChain *c, link *l, const triple &xlink,
                      int includeRotations);

  /** sets the relative cost for moving serial chains.
   * This can be used with jacobian control to cause serial
   * chain DOFs to be moved in preference to base DOFs when
   * kinematic redundancy exists. */
  void setChainCost(double c);

  /** sets the relative cost for moving base DOFs.
   * This can be used with jacobian control to cause base
   * DOFs to be moved in preference to serial chain DOFs when
   * kinematic redundancy exists. */
  void setBaseCost(double c);

  /// returns the cost for each DOF in v
  void getCostVector(vector &v) const;

  /// returns the maximum velocity for each DOF in v
  void getMaxVelocityVector(vector &v);

  /** locks or unlocks all joints contributing to motion of an end effector.
   * val determines whether joints should be locked (1) or unlocked (0).
   * If recurse is 0, then only those joints in the serial chain
   * containing the end effector are locked (or unlocked); if 1, then all
   * joints in the mechanism that cause the end effector to move are locked
   * (or unlocked)
   */
  int setLockFromEndpoint(int endPt, int val, int recurse);
  /** locks or unlocks all joints contributing to motion of an end effector.
   * val determines whether joints should be locked (1) or unlocked (0).
   * If recurse is 0, then only those joints in the serial chain
   * containing the end effector are locked (or unlocked); if 1, then all
   * joints in the mechanism that cause the end effector to move are locked
   * (or unlocked)
   */
  int setLockFromEndpoint(endPointRec *endPt, int val, int recurse);

  /// unlocks any joints in the mechanism that are currently locked
  int clearLock(void);

  //@}

  //##############################
  /// @name joint and state stuff
  //##############################
  //@{

  /// returns the maximum velocity for the specified DOF and joint
  double maxVel(joint *jt, int jdim) const;

  /// returns the power used by the indicated DOF, given current vel & torque
  double power(joint *jt, int jdim) const;

  /** returns the magnitude of the maximum torque/force for the indicated
   * DOF given current velocity. If isBraking is non-zero, then the
   * magnitude of the maximum braking torque/force is returned.
   */
  double maxTorque(joint *jt, int jdim, int isBraking) const;

  /// returns the continuous torque rating for the indicated DOF
  double contTorque(joint *jt, int jdim) const;

  /// returns 1 if the indicated joint is passive, or 0 if actuated
  int isPassive(joint *jt, int jdim) const;

  /// updates cfg->pos and cfg->vel from mechanism position & velocity
  int updateStateFromMech(void);

  /// updates mechanism position & velocity from cfg->pos and cfg->vel
  int updateMechFromState(void);

  /** Adds the payloads that are attached to endpoints during dynamic
   * simulation to the equations of motion, T = M*acc + V.  To the
   * dynamicSystem, such a payload is a separate mechanism, held by
   * endPointRec::plConstraint; mech->M and mech->V therefore don't include it.
   * A controller has to, or its torques move only the robot.
   * @param M a copy of mech->M; both must be up to date (see
   * mechanism::getDynamicEquations())
   * @param V a copy of mech->V
   * @return 1, or 0 on failure
   */
  int addPayloadDynamics(matrix &M, vector &V);

  /// calls mech->setPoseFromJoints and updates endpoint info
  int updatePose(void);

  /// calls mech->setPoseFromJoints and updates endpoint info
  int updatePose(const quaternion &q, const triple &t);
  //@}

  //##############################
  // dynamics
  //##############################

  void computeTorques(const triple &gravity);
  int addJointStictionConstraints(void);
  int updateConstraintDynamicValues(void);
  int enforceConstraints(void);

  //##############################
  // deflections
  //##############################

  double checkInternalForces(void);

  /// computes the sum of end effector deflections due to applied forces.
  int computeDeflections(double &linearDeflection, double &angularDeflection);

  /// @name miscellaneous
  //@{

  /// computes the mass and center of gravity of the configuration.
  void computeCG(double &m, triple &cg) const;

  /// computes the mass of the configuration.
  double computeMass(void) const;

  /// computes the amount of energy required to tip over the robot
  double computeEnergyStability(const triple &gravity) const;

  /// computes a gradient vector used for joint-limit avoidance
  void computeLimitGradient(vector &v) const;

  void computeStabilityGradient(vector &v) const;

  //@}

  /// @name cfgComponents

  /// initializes cfgComponents
  int initComponents(void);

  /// calls update() for all cfgComponents.
  int updateComponents(int &violated);

  /// adds a cfgComponent to a configuration
  inline void addCfgComponent(cfgComponent *cc) { cfgComponents.push_back(cc); }

  /// removes a cfgComponent from a configuration
  inline int removeCfgComponent(cfgComponent *cc) {
    return (removeValue(cfgComponents, cc) == -1 ? 0 : 1);
  }

  /// equality operator; checks module graph, but ignores mechanism
  friend int operator==(const configuration &cfg1, const configuration &cfg2);

  /// inequality operator; checks module graph, but ignores mechanism
  inline friend int operator!=(const configuration &cfg1,
                               const configuration &cfg2) {
    return !(cfg1 == cfg2);
  }

  //######################################################################
  /// @name convenience functions.  const versions are also available.
  //######################################################################
  //@{

  /** returns the joint associated with the indicated DOF, or NULL
   * if the DOF is for the base */
  inline joint *getJointByDOF(int dof) { return dofToJoint[dof]; }
  inline const joint *getJointByDOF(int dof) const { return dofToJoint[dof]; }

  /// returns the number of joints
  inline int numJoints(void) const { return isize(joints); }

  /// returns the number of links
  inline int numLinks(void) const { return isize(links); }

  /// returns the number of modules
  inline int numModules(void) const { return isize(modules); }

  /// returns the number of serial chains
  inline int numChains(void) const { return isize(chains); }

  /// returns the number of prototype modules
  inline int numPrototypes(void) const { return isize(prototypes); }

  /// returns the number of end effectors
  inline int numEndPoints(void) const { return isize(endPoints); }

  /// returns the number of blocks
  inline int numBlocks(void) const { return isize(blocks); }

  /// returns the number of task parameters
  inline int numTaskParams(void) const {
    return taskParams ? isize(*taskParams) : 0;
  }

  /// returns the number of cfgComponents
  inline int numComponents(void) const { return isize(cfgComponents); }

  /** returns the root module typecast to a baseModule.
   * <b>NOTE:</b> this does not check to see that the root module
   * actually <em>is</em> a baseModule, so beware!
   */
  inline baseModule *getBase(void) { return (baseModule *)base; }

  /// returns the i'th prototype module
  inline module *getPrototype(int i) { return prototypes[i].get(); }

  /// returns the i'th module
  inline module *getModule(int i) { return modules[i].get(); }

  /// returns the i'th link
  inline link *getLink(int i) { return links[i]; }

  /// returns the i'th joint
  inline joint *getJoint(int i) { return joints[i]; }

  /// returns the i'th serial chain
  inline serialChain *getChain(int i) { return chains[i].get(); }

  /// returns the i'th endpoint record
  inline endPointRec *getEndPoint(int i) { return endPoints[i].get(); }

  /// returns the i'th block
  inline blockRec *getBlock(int i) { return blocks[i].get(); }

  /// returns the i'th task parameter
  inline param *getTaskParam(int i) { return (*taskParams)[i].get(); }

  /// returns the i'th cfgComponent
  inline cfgComponent *getComponent(int i) { return cfgComponents[i]; }

  inline const baseModule *getBase(void) const { return (baseModule *)base; }
  inline const module *getModule(int i) const { return modules[i].get(); }
  inline const blockRec *getBlock(int i) const { return blocks[i].get(); }
  inline const link *getLink(int i) const { return links[i]; }
  inline const joint *getJoint(int i) const { return joints[i]; }
  inline const module *getPrototype(int i) const { return prototypes[i].get(); }
  inline const serialChain *getChain(int i) const { return chains[i].get(); }
  inline const endPointRec *getEndPoint(int i) const {
    return endPoints[i].get();
  }
  inline const param *getTaskParam(int i) const {
    return (*taskParams)[i].get();
  }
  inline const cfgComponent *getComponent(int i) const {
    return cfgComponents[i];
  }
  //@}

 private:
  //######################################################################
  // private methods - mainly initialization
  //######################################################################
  int instantiate(void);
  void identifySerialChains(link *child = NULL, joint *jt = NULL,
                            serialChain *chain = NULL);
  int identifyTools(void);
  int findLinkIndices(link *l, int &chainIndex, int &linkIndex);
  void countDOFs(void);
  void addEndpoint(toolModule *tool);
};

//######################################################################
//
// inline functions that couldn't be defined above (either dependent
//   on dyno.h classes, or on classes listed after declaration)
//
//######################################################################

inline module *module::getChildPrototype(int i) {
  return cfg->getPrototype(getAttachment(i)->otherModuleRef);
}

#if 0
inline double &serialChain::pos(int i) { return (*cfg->mech->pos)(i+offset); }
inline double &serialChain::vel(int i) { return (*cfg->mech->vel)(i+offset); }
inline double &serialChain::acc(int i) { return (*cfg->mech->acc)(i+offset); }
inline double serialChain::pos(int i) const { 
  return (*cfg->mech->pos)(i+offset); 
}
inline double serialChain::vel(int i) const { 
  return (*cfg->mech->vel)(i+offset); 
}
inline double serialChain::acc(int i) const { 
  return (*cfg->mech->acc)(i+offset); 
}

#endif

// this one freaks out doc++, so it's down here
inline int operator!=(const module &m1, const module &m2) {
  return !(m1 == m2);
}

#ifdef HAS_DYNO_H
#ifdef D2K_INTERNAL
#include <cfgInline.h>
#include <dynoInfluence.h>
#else
#include <darwin2k/cfgInline.h>
#include <darwin2k/dynoInfluence.h>
#endif

//######################################################################
//
// cfgLimiter
//
//######################################################################

/// a dynoLimiter that limits joint forces based on module-specified limits
class cfgLimiter : public dynoLimiter {
 public:
  /// the configuration assocated with the limiter
  configuration *cfg;

  MAKE_COVER_FUNCTIONS_NO_CONS(cfgLimiter);
  DECLARE_PARENT_CLASS(dynoLimiter);

  /// constructor
  cfgLimiter(configuration *Cfg) { cfg = Cfg; }

  virtual int limitForces(void);
};

#endif

//######################################################################
//
// miscellaneous non-member functions
//
//######################################################################

/** prints a configuration's state with the indicated number of digits
 * after the decimal point */
void printState(configuration *cfg, int digits = 3);

/// prints various joint limit information (angles, torques, etc.)
void printLimits(configuration *cfg);

/// prints the components used by the configuration
void printComponents(configuration *cfg);

/** Handy macro for getting components within module::createGeometry.
 * This macros
 * requires an int named "error" and a const component * named "temp".
 */
#define GET_COMPONENT(name, type, num)                               \
  temp = getComponent(num);                                          \
  if (temp)                                                          \
    name = *(type *)temp;                                            \
  else {                                                             \
    logPrintf("No " #type                                            \
              " components in %s::createGeometry(), parameter %d\n", \
              className(), num);                                     \
    errors++;                                                        \
  }

//@}

#endif /* INCconfiguration_h */
