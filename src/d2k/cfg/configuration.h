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

#ifndef INCconfiguration_h
#define INCconfiguration_h

#ifdef D2K_INTERNAL
# include <mathClasses.h>
# include <ptrList.h>
# include <synObject.h>
#else
# include <darwin2k/mathClasses.h>
# include <darwin2k/ptrList.h>
# include <darwin2k/synObject.h>
#endif

// dyno classes
class part;
class connector;
class link;
class joint;
class assembly;
class ownerSegment;
class mechanism;


class cfgComponent;
class genericPath;
class param;
class attachment;
class serialChain;
class endPointRec;
class configuration;
class linkForceContext;
class componentContext;
class component;
class payload;

/// constEnum - values for const flags
typedef enum { VAR = 0, CONST, COMMP, SUBP } constEnum;

//@{
/// VAR - parameter/attachment may be modified
/// CONST - param/att should not be modified in any way
/** COMMP - Commonality Preserving.  Used temporarily in commonality-preserving
 *         crossover to indicate that a common subgraph should appear in
 *         both offspring
 */
/** SUBP - Subgraph Preserving.  Like COMMP, but permanent, so that
 *         a subgraph effectively becomes an Automatically Defined Module
 *         and is present in all descendants of a cfg.
 */
//@}

//////////////////////////////////////////////////////////////////////
//
// param - represents properties of a module
//
//////////////////////////////////////////////////////////////////////
/**
 * param - represents properties of a module or configuration
 *
 */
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
  friend int operator!=(const param &p1, const param &p2) { 
    return !(p1 == p2); 
  }
};


/// declares data members (depTab) and methods for modules w/ components
#define DECLARE_COMPONENT_MEMBERS(needsContext)\
static ptrList depTab;\
virtual const ptrList *compDepTable(void) const { return &depTab; }\
virtual int requiresContext(void) const { return needsContext; }\
static int initializeDependencyTable(void)


//////////////////////////////////////////////////////////////////////
//
// class module - defines modules which may be connected together to 
//   form configurations
//   
// NOTES:
//   - attachments define connections between modules in a configuration.
//     the configuration's module graph is directed and acyclic, and each
//     module's ref field indicates the index of the module in the 
//     configuration's list of modules.  every module's parent module
//     has a lower ref than it.  a module's list of attachments only
//     includes attachments to children (modules with a higher ref).
//     the attachment list is sorted by connector ID.  functions
//     which modify configurations & modules should preserve this property.
//   - a prototype module is one that is stored in a configuration's
//     prototype list.  prototype modules are used with the instantiate()
//     function to create the modules actually used to generate the
//     mechanism.  prototype modules don't have any geometry associated
//     with them, just parameters and attachments.
//   - derived modules should include the macro MAKE_COVER_FUNCTIONS
//     in their definition.  this macro creates cover functions used
//     by createModuleByName(), and creates the className() functions
//
//////////////////////////////////////////////////////////////////////
class module : public synObject {
  friend configuration;
protected:
  module(void);

public:
  enum subType {BASE, TOOL, LINK, JOINT};
  enum handedness {LEFT, RIGHT, INHERIT};

  MAKE_ABSTRACT_COVER_FUNCTIONS(module);
  DECLARE_PARENT_CLASS(synObject);

  static int currentID;
  static const tmatrix connectionRotation;
  
  configuration *cfg;               // pointer to configuration
  int ref;                          // index of module in cfg's module list
  bool isPrototype;                 // true if used for instantiating only
  handedness whichSide;             // indicates left/right for some modules
  module *parent;                   // parent module; only set if !isPrototype
  link *root;                       // root link for the module
  assembly *as;                     // assembly of module's parts
  ptrList *params;                  // list of parameters
  ptrList *attachments;             // list of attachments
  cptrList *components;             // list of components
  const componentContext *context;  // components for parameters
  
  
  module(const module &other);
  virtual ~module(void);
  
  // virtual functions
  virtual const ptrList *compDepTable(void) const { return NULL; }
  virtual int createGeometry(handedness which) = 0;
  virtual subType type(void) const = 0;
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const = 0;
  virtual int numConnectors(void) const = 0;
  virtual int requiresContext(void) const = 0;
  virtual int addAdditionalIgnoredCDPairs(void) { return 1; }
  virtual int postInstantiationInit(void) { return 1; }
  virtual int hasDynamicConstraints(void) { return 0; }
  virtual int addDynamicConstraints(void) { return 1; }
  virtual int enforceConstraints(void) { return 1; }
  virtual int updateConstraintDynamicValues(void) { return 1; }
  virtual void saveSignState(void) {}
  virtual int checkSignChanges(void) { return 0; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot) {
    trans = 0; rot = 0;
    return 1;
  }
  virtual double checkInternalForces(ownerSegment *ms,
				     linkForceContext *lf) { return 0; }

  // component-related functions
  const component *getComponent(int param, const cptrList *dependencies) const;
  const component *getComponent(int param, const component *dep) const;
  const component *getComponent(int whichParam);
  
  int computeMaximumNumComponents(int param, const ptrList *depParams) const;
  int computeComponentParameterSizes(void);
  
  // convenience functions
  int numAttachments(void) const { return attachments->n; }
  inline connector *getConnector(int i);
  param *getParam(int i) { return (param *)(params->list[i]); }
  attachment *getAttachment(int i) { 
    return (attachment *)(attachments->list[i]);
  }
  
  // const versions of the above functions
  inline const connector *getConnector(int i) const;
  const param *getParam(int i) const { return (param *)(params->list[i]); }
  const attachment *getAttachment(int i) const { 
    return (attachment *)(attachments->list[i]);
  }
  const ptrList *getDependencies(int whichParam) {
    const ptrList *l = compDepTable();
    if (l) return (const ptrList *)(l->list[whichParam]);
    return NULL;
  }
  
  friend int operator==(const module &m1, const module &m2);
  friend int operator!=(const module &m1, const module &m2) { 
    return !(m1 == m2); 
  }

  // protected & private methods - these shouldn't need to be called
  // in user code
protected:
  void assignConnectorIDs(void);
  static module *instantiate(module *prototype, handedness which);
  //void setRootLinks(void);
  int makeConnection(attachment *att, module *other);
  
};


//////////////////////////////////////////////////////////////////////
//
// dofModule - abstract class for modules w/ degrees of freedom
//
//////////////////////////////////////////////////////////////////////
class dofModule : public module {
public:
  ptrList joints;

  MAKE_ABSTRACT_COVER_FUNCTIONS(dofModule);
  DECLARE_PARENT_CLASS(module);

  // methods inherited from module
  virtual subType type(void) const = 0;

  // methods added by dofModule
  virtual int numDOF(void) const = 0;

  virtual double maxVel(int dof) const = 0;
  // maximum output torque for the given velocity
  virtual double maxTorque(int dof, double vel) const = 0;
  virtual double contTorque(int dof) const = 0;
  // returns power given output velocity and torque
  virtual double power(int dof, double vel, double torque) const {
    return vel * torque;
  }
  virtual double actuatorInertia(int dof) const = 0;
  virtual double dynamicFriction(int dof, double vel) const { return 0; }
  virtual double stiction(int dof) const { return 0; }

  virtual void saveSignState(void);
  virtual int checkSignChanges(void);

  int numJoints(void) const { return joints.n; }
  joint *getJoint(int i) { return (joint *)(joints.list[i]); }
  const joint *getJoint(int i) const { return (joint *)(joints.list[i]); }
};

//////////////////////////////////////////////////////////////////////
//
// bodyPoint - used by baseModules for planning & stability calculations
//
//////////////////////////////////////////////////////////////////////
typedef struct {
  part *p;         // part the point is on
  triple x;       // coordinates of point in part's frame
  triple xlink;   // coordinates of point in part's link's frame
  triple xworld;  // world coords of point
} bodyPoint;


//////////////////////////////////////////////////////////////////////
//
//  baseModule - subclass of module which represents a fixed or mobile
//    base for a robot.
//
//  NOTES
//    a base modules have some planning capabilities built into them.
//    they can compute the jacobian of a point attached 
//
//////////////////////////////////////////////////////////////////////
class baseModule : public dofModule {
protected:
  int _useFullMotion;             // use full degrees of freedom 
  double cmdDist;
  double cmdAng;
  ptrList *cmdList;
  
  baseModule(void);
  virtual int computeCommands(void);

public:
  typedef enum { 
    FIXED_BASE, PLANAR_BASE, FREE_BASE 
  } baseMotionType;

  matrix *J;                      // jacobian
  double cost;                    // cost of movement
  int fixed;                      // is base fixed or moveable?
  int numSupportPts;              // # of points in support polygon
  bodyPoint *supportPts;          // vertices of support polygon
  bodyPoint stablePt;             // point inside the support polygon
  int numControlPts;              // # of control points
  bodyPoint *controlPts;          // array of control points
  int numBoundingPts;
  bodyPoint *boundingPts;         // array of points bounding the base

  baseMotionType baseType;   
  
  MAKE_ABSTRACT_COVER_FUNCTIONS(baseModule);
  DECLARE_PARENT_CLASS(dofModule);
  
  baseModule(const baseModule &other);
  ~baseModule(void);
  
  // methods inherited from module
  virtual int isBase(void) const { return 1; }
  virtual subType type(void) const { return module::BASE; }
  
  // methods inherited from dofModule
  virtual int numDOF(void) const;
  
  virtual double maxVel(int dof) const { return M_PI; }
  virtual double maxTorque(int dof, double vel) const  { return 1e6; }
  virtual double contTorque(int dof) const { return 1e6; }
  virtual double actuatorInertia(int dof) const { return 0; }
  
  // new methods for baseModule
  virtual link *getDesiredRootLink(void);
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }
  virtual int update(void) { return 1; }
  virtual double maneuverRadius(void) const { return 0; }
  
  ////////////////////////////////////////////////
  // motion planning
  ////////////////////////////////////////////////
  
  // class-specific interface functions used for motion planning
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
  double getCommandDistance(void) { return cmdDist; }
  int numCommands(void) const { return cmdList->n; }
  void computeConstantCommand(vector &cmd, double *goalState);
  
  //////////////////////////////
  // Jacobian-related routines
  //////////////////////////////
  
  void allocateCommands(void);
  void allocateJacobian(void);
  virtual int computeLimitGradient(vector &v, int offset = 0);
  virtual int computeJacobian(matrix &J, link *endLink, const triple &worldPt,
			      int includeRotations = 1);
};


//////////////////////////////////////////////////////////////////////
//
// jointModule
//
//////////////////////////////////////////////////////////////////////
class jointModule : public dofModule {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(jointModule);
  DECLARE_PARENT_CLASS(dofModule);

  // methods inherited from module
  virtual subType type(void) const { return module::JOINT; }

  // methods inherited from dofModule
  virtual int numDOF(void) const = 0;
  virtual double maxVel(int dof) const = 0;
  virtual double maxTorque(int dof, double vel) const = 0;
  virtual double contTorque(int dof) const = 0;
  virtual double actuatorInertia(int dof) const = 0;
};


//////////////////////////////////////////////////////////////////////
//
// linkModule
//
//////////////////////////////////////////////////////////////////////
class linkModule : public module {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(linkModule);
  DECLARE_PARENT_CLASS(module);

  // inherited from module
  virtual subType type(void) const { return module::LINK; }
};


//////////////////////////////////////////////////////////////////////
//
// toolModule
//
//////////////////////////////////////////////////////////////////////
class toolModule : public module {
public:
  quaternion q;       // orientation of TCP in tcpPart's ref frame
  triple x;           // position of TCP in tcpPart's ref frame
  quaternion qlink;   // TCP orientation in link's ref frame
  triple xlink;       // TCP position in link's ref frame
  part *tcpPart;      // part that TCP is attached to

  MAKE_ABSTRACT_COVER_FUNCTIONS(toolModule);
  DECLARE_PARENT_CLASS(module);

  toolModule(void) {
    q = quaternion(1, 0, 0, 0);
    x = triple(0, 0, 0);
  }

  toolModule(const toolModule &other);

  // inherited from module
  virtual subType type(void) const { return module::TOOL; }

  int computeLinkCoords(void);
  inline void getWorldCoords(triple &xworld, quaternion &qworld) const;
};


//////////////////////////////////////////////////////////////////////
//
// attachments - for specifying connections between modules
//
//////////////////////////////////////////////////////////////////////
class attachment {
public:
  int moduleRef;                 // this module's ref
  int connectorID;               // index of connection on this module
  int otherModuleRef;            // index of other module (-1 if nil)
  int otherConnectorID;          // index of connection on other module 
  param twist;                   // twist about z axis of connection
  constEnum constFlag;           // modifiable?
  module::handedness whichSide;  // left or right instantiation?

  friend int operator==(const attachment &att1, const attachment &att2);
  friend int operator!=(const attachment &att1, const attachment &att2) {
    return !(att1 == att2);
  }
};

//////////////////////////////////////////////////////////////////////
//
// endPointRec - stores data on each endpoint in a cfg
//
//////////////////////////////////////////////////////////////////////
class endPointRec {
public:
  int chainIndex;
  int linkIndex;
  serialChain *c;
  link *l;
  toolModule *tool;
  triple tipForce;
  triple tipTorque;
  genericPath *p;
  int rowOffset;  // offset into block of Jacobian 
  triple xworld;
  quaternion qworld;
  int usePayload;
  int useAppliedForce;
  payload *pl;
};


//////////////////////////////////////////////////////////////////////
//
// serialChain
//
//////////////////////////////////////////////////////////////////////
class serialChain {
  friend configuration;
  friend baseModule;
public:
  configuration *cfg;
  ptrList *links;
  ptrList *joints;
  ptrList *children;
  ptrList *endPoints;
  link *base, *tip;
  serialChain *parent;
  int index, offset;
  vector cost;
  triple **tipForce, **tipTorque;
  triple *N, *F, *f, *n;
  triple *vDot, *vcDot, *omega, *omegaDot;
  double *torque;

  serialChain(configuration *cfg);
  ~serialChain(void);

  int numDOF(void) const { return joints->n; }
  void computeTorques(void);
  void computeLimitGradient(vector &v, int offset = 0);
  int computeJacobian(matrix &Jp, link *endLink, const triple &worldPt, 
		      int startRow, int includeRotations = 1);
  void computeCG(double &m, triple &cg) const;
  double computeMass(void) const;
  void setChainLock(int val, int recurse = 1);
  int setJointLock(int whichJoint, int val);
  int computeLinkVelocities(void);

  // these 6 functions access the appropriate entries in cfg's vectors
  inline double &pos(int i);
  inline double &vel(int i);
  inline double &acc(int i);
  inline double pos(int i) const;
  inline double vel(int i) const;
  inline double acc(int i) const;

  ///////////////////////////////
  // convenience functions
  ///////////////////////////////
  void computeTorque(const triple &baseAcceleration,
		     const triple &baseOmega,
		     const triple &baseOmegaDot);

  const link *getLink(int i) const { return (link *)(links->list[i]); }
  const joint *getJoint(int i) const { return (joint *)(joints->list[i]); }
  const serialChain *getChild(int i) const { 
    return (serialChain *)(children->list[i]); 
  }
  const endPointRec *getEndPoint(int i) const { 
    return (endPointRec *)endPoints->list[i]; 
  }

  int numLinks(void) const { return links->n; }
  int numJoints(void) const { return joints->n; }
  int numChildren(void) const { return children->n; }
  link *getLink(int i) { return (link *)(links->list[i]); }
  joint *getJoint(int i) { return (joint *)(joints->list[i]); }
  serialChain *getChild(int i) { return (serialChain *)(children->list[i]); }
  endPointRec *getEndPoint(int i) { return (endPointRec *)endPoints->list[i]; }

  int ix(int i) const { return offset+i; }

  //////////////////////////////////////////////////////////////////////
  // protected functions - these are called by configuration methods and
  // shouldn't need to be called by user code
  //////////////////////////////////////////////////////////////////////
protected:
  ///////////////////////////////
  // memory management
  ///////////////////////////////
  void allocateForceVariables(void);

  ///////////////////////////////
  // kinematics
  ///////////////////////////////

  ////////////////////////////////
  // symbolic dynamic computations
  ////////////////////////////////
  void updateEndpointDynamics(endPointRec *e);

  ///////////////////////////////
  // numeric dynamic computations
  ///////////////////////////////
  void clearForceAccumulators(void);
  void propagateVelocities(const triple &baseAcceleration,
			   const triple &baseOmega,
			   const triple &baseOmegaDot);
  void propagateForces(const triple &tipForce, const triple &tipTorque);

  ///////////////////////////////
  // force & deflections
  ///////////////////////////////
  double checkInternalForces(void);
  int computeDeflections(triple &trans, quaternion &rot);
  int computeEndpointDeflections(double &dist, double &ang);

};

//////////////////////////////////////////////////////////////////////
//
// blockRec - tracks where a serialChain's Jacobian & joint vars
//   fit into the cfg's Jacobian and joint vector
//
//////////////////////////////////////////////////////////////////////
class blockRec {
public:
  serialChain *c;
  int startCol;
  int width;
};


//////////////////////////////////////////////////////////////////////
//
// configuration - represents a robot.
//
//////////////////////////////////////////////////////////////////////
class configuration {
  friend module;

public:
  enum motionMode { BASE_ONLY, CHAINS_ONLY, ALL }; 
private:
  motionMode mode;

public:
  static int verboseLevel;

  int id;
  module *base;
  mechanism *mech;
  baseModule::baseMotionType baseType; 
  
  int trackEndpointChanges, useLimits;
  double dposition, dorientation;
  double linearDeflection, angularDeflection;

  // kinematic stuff
  int endpointsCurrent;
  int endpointDOFs;
  int outputDOFs;
  matrix *J;
  vector vel;

  // members used for dynamic calculations
  int computeLockedTorques;
  triple gravity;

  ptrList *modules;
  ptrList *taskParams;
  ptrList *chains;
  ptrList *prototypes;
  ptrList *endPoints;
  ptrList *blocks;
  ptrList *constrainingModules;
  ptrList *cfgComponents;

  // constructors & destructor
  configuration(void);
  configuration(const configuration &cfg);
  ~configuration(void);

  // user-callable routines
  int init(void);
  void setMotionMode(motionMode m);
  motionMode getMotionMode(void) const { return mode; }
  inline int baseIsMobile(void);

  // kinematics
  void allocateCommands(void);
  void allocateJacobian(void);
  int setToolPath(int toolIndex, genericPath *p);
  int setToolPath(endPointRec *pt, genericPath *p);
  int setPayload(int toolIndex, payload *pl);
  int setPayload(endPointRec *pt, payload *pl);
  void computeJacobian(void);
  void computeJacobian(matrix &Jc, serialChain *c, link *l, 
		       const triple &xlink, int includeRotations);
  void setChainCost(double c);
  void setBaseCost(double c);
  void getCostVector(vector &) const;
  void getMaxVelocityVector(vector &) const;
  int setLockFromEndpoint(int endPt, int val, int recurse);
  int setLockFromEndpoint(endPointRec *endPt, int val, int recurse);
  int allocateLock(void);
  int clearLock(void);
  int computeLinkVelocities(void);

  //////////////////////////////
  // joint stuff
  //////////////////////////////
  double maxVel(joint *jt, int jdim);
  double power(joint *jt, int jdim);
  double maxTorque(joint *jt, int jdim);
  double contTorque(joint *jt, int jdim);

  //////////////////////////////
  // dynamics
  //////////////////////////////

  void computeTorques(void);
  int addJointLimitConstraints(void);
  int addJointStictionConstraints(void);

  // deflections
  double checkInternalForces(void);
  int computeDeflections(void);

  // misc
  void computeCG(double &m, triple &cg) const;
  double computeMass(void) const;
  double computeEnergyStability(void) const;
  void computeLimitGradient(vector &v) const;
  void computeStabilityGradient(vector &v) const;
  int updateState(void);
  int updatePose(void);
  int updatePose(const quaternion &q, const triple &t);

  // cfgComponents
  int initComponents(void);
  int updateComponents(int &violated);
  void addCfgComponent(cfgComponent *cc) {
    cfgComponents->addPtr(cc);
  }
  int removeCfgComponent(cfgComponent *cc) {
    return (cfgComponents->removePtr(cc) == -1 ? 0 : 1);
  }
  
  friend int operator==(const configuration &cfg1, const configuration &cfg2);
  friend int operator!=(const configuration &cfg1, const configuration &cfg2) {
    return !(cfg1 == cfg2);
  }
  
  //
  // convenience functions
  //
  
  int numModules(void) const { return modules->n; }
  int numChains(void) const { return chains->n; }
  int numPrototypes(void) const { return prototypes->n; }
  int numEndPoints(void) const { return endPoints->n; }
  int numBlocks(void) const { return blocks->n; }
  int numTaskParams(void) const { return taskParams ? taskParams->n : 0; }
  int numComponents(void) const { return cfgComponents->n; }
  
  baseModule *getBase(void) { return (baseModule *)base; } // dangerous!
  module *getPrototype(int i) { return (module *)prototypes->list[i]; }
  module *getModule(int i) { return (module *)modules->list[i]; }
  serialChain *getChain(int i) { return (serialChain *)chains->list[i]; }
  endPointRec *getEndPoint(int i) { return (endPointRec *)endPoints->list[i]; }
  blockRec *getBlock(int i) { return (blockRec *)blocks->list[i]; }
  param *getTaskParam(int i) { return (param *)(taskParams->list[i]); }
  cfgComponent *getComponent(int i) { 
    return (cfgComponent *)(cfgComponents->list[i]);
  }
  
  // getBase() is dangerous--assumes the base *is* a baseModule	
  const baseModule *getBase(void) const { return (baseModule *)base; }
  const module *getModule(int i) const { return (module *)modules->list[i]; }
  const blockRec *getBlock(int i) const { return (blockRec *)blocks->list[i]; }
  const module *getPrototype(int i) const { 
    return (module *)prototypes->list[i]; 
  }
  const serialChain *getChain(int i) const { 
    return (serialChain *)chains->list[i]; 
  }
  const endPointRec *getEndPoint(int i) const { 
    return (endPointRec *)endPoints->list[i]; 
  }
  const param *getTaskParam(int i) const { 
    return (param *)(taskParams->list[i]); 
  }
  const cfgComponent *getComponent(int i) const { 
    return (cfgComponent *)(cfgComponents->list[i]);
  }
  

private:
  //////////////////////////////////////////////////////////////////////
  // private methods - mainly initialization
  //////////////////////////////////////////////////////////////////////
  int instantiate(void);
  void identifySerialChains(link *child = NULL, joint *jt = NULL,
			    serialChain *chain = NULL);
  int identifyTools(void);
  int findLinkIndices(link *l, int &chainIndex, int &linkIndex);
  void countDOFs(void);
  void addEndpoint(toolModule *tool);
};
  

//////////////////////////////////////////////////////////////////////
//
// inline functions that couldn't be defined above (either dependent
//   on dyno.h classes, or on classes listed after declaration)
//
//////////////////////////////////////////////////////////////////////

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

#ifdef HAS_DYNO_H
#include <cfgInline.h>
#endif

//////////////////////////////////////////////////////////////////////
//
// miscellaneous non-member functions
//
//////////////////////////////////////////////////////////////////////

void printState(configuration *cfg, int digits = 3);
void printLimits(configuration *cfg);
void printComponents(configuration *cfg);

// this macro is handy for use in module::createGeometry().  it
// requires an int named "error" and a const component * named "temp".

#define GET_COMPONENT(name, type, num)\
  temp = getComponent(num);\
  if (temp) name = *(type *)temp;\
  else {\
    logPrintf("No "#type" components in %s::createGeometry(), parameter %d\n",\
	      className(), num);\
    errors++;\
  }

#endif /* INCconfiguration_h */
