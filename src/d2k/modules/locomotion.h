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
//######################################################################

/** @name locomotion.h
 * @memo Modules relating to robot locomotion (e.g. wheels and feet)
 */
//@{

#ifndef INClocomotion_h
#define INClocomotion_h

#ifdef D2K_INTERNAL
# include <dynoCollision.h>
#else
# include <darwin2k/dynoCollision.h>
#endif

class joint;
class wheelContactInfluence;
class balloonContactInfluence;

/** base class for modules specialized for terrain interaction such as
 * wheels and feet.
 *
 * This class defines a new virtual method 'addContactInfo', which adds
 * a locomotor's contact geometry to a dynoContactor so that terrain
 * intersection and contact calculations can be performed.  
 */
class locomotorModule : public toolModule {
 protected:
  locomotorModule(void) {
    contactParts = NULL;
    kp = kv = -1;
  }
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(locomotorModule);
  DECLARE_PARENT_CLASS(toolModule);

  /// Stiffness coefficient for compliant contacts
  double kp;

  /// Damping coefficient for compliant contacts
  double kv;

  /// a list of parts that should be added to the dynoContactor
  ptrList *contactParts;

  /** calls dynoContactor::addLink with tcpPart->l and contactParts.
   * The contact type is set to POINT or COMPLIANT based on the return
   * value of isCompliant(), and friction coefficients are 1.0.
   * (note that the module's coefficients get multiplied by the terrain
   * coefficients to compute the actual friction coefficients for the
   * contact).  This will probably change in the future to allow materials
   * to be specified for the module and terrain.  The actual friction
   * coefficients can then be looked up in a table of material pairs */
  virtual int addContactInfo(dynoContactor *dc, 
			     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);

  /// indicates whether rigid or compliant contacts should be used
  virtual int isCompliant(void) { return 0; }
};

//######################################################################
// wheelModule - base class for wheels.
//######################################################################
/** A base class for wheels. <ul>
 *   <li> wheel coordinates are defined with the origin at the
 *     center of the wheel's disc, along the 'inner' edge of
 *     the wheel, with z axis aligned w/ rotation axis and pointing
 *     towards the outer edge 
 *   <li> worldToWheel and wheelToWorld convert between world and
 *     wheel coordinates.  they are computed by computeWheelTransforms()
 * </ul>
 */
class wheelModule : public locomotorModule {
protected:
  joint *jt;
  wheelModule(void) { 
    jt = NULL; radius = width = -1; winfo = NULL;
    internalResistance = 0.05;
  }
public:
  double radius, width;
  double internalResistance;
  dynoWheelInfo *winfo;

  MAKE_ABSTRACT_COVER_FUNCTIONS(wheelModule);
  DECLARE_PARENT_CLASS(locomotorModule);

  ~wheelModule(void);

  virtual int postInstantiationInit(void);

  /// adds contact information to dc.  
  virtual int addContactInfo(dynoContactor *dc, 
			     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);

  /// returns the joint to which the wheel is attached (the drive joint)
  virtual joint *getJoint(void) { return jt; }
  virtual const joint *getJoint(void) const { return jt; }

  /// returns the axis of the drive joint, in world coordinates
  virtual triple axis(void) const;

  /// returns the velocity of the drive joint
  virtual double velocity(void) const;

  /// returns the origin of the drive joint, in world coordinates
  virtual triple center(void) const;

  /// returns the angular velocity due to the drive joint, in world coordinates
  virtual triple omega(void) const;

  /// indicates whether the wheel is cylindrical or spherical
  virtual int isCylindrical(void) { return 1; }
};

/// a base type for robot feet.
class footModule : public locomotorModule {
public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(footModule);
  DECLARE_PARENT_CLASS(locomotorModule);
};

/** a solid cylindrical wheel. The wheel's density is 40kg/m^3. <p>
 * parameters:
 * <ul>
 * <li> 0 - radius
 * <li> 1 - width
 */
class simpleWheel : public wheelModule {
public:
  MAKE_COVER_FUNCTIONS(simpleWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  virtual int numParams(void) const { return 2; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
};

/** a solid, compliant cylindrical wheel. <p>
 * parameters:
 * <ul>
 * <li> 0 - radius
 * <li> 1 - width
 * <li> 2 - kp (stiffness coefficient) 
 * <li> 3 - kd (damping coefficient)
 * </ul>
 */
class rubberWheel : public simpleWheel {
 public:
  MAKE_COVER_FUNCTIONS(rubberWheel);
  DECLARE_PARENT_CLASS(simpleWheel);

  rubberWheel(void) { kp = 1000; kv = 300; }

  virtual int isCompliant(void) { return 1; }
  virtual int numParams(void) const { return 4; }
  virtual int createGeometry(module::handedness which);
  virtual paramSpec * getParamSpec(void) const;

  int addContactInfo(dynoContactor *dc,
		     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);
  static int contactObjCB(void *userData, dynoContact *dc,
			  dynoContactor::contactAction action);
};

/** a spherical wheel.  The density of the surface material is assumed
 * to be 0.5kg/m^2, from which the mass of the wheel is computed.  <p>
 * parameters:
 * <ul>
 * <li> 0 - wheel radius
 * </ul>
 */
class sphericalWheel : public wheelModule {
public:
  MAKE_COVER_FUNCTIONS(sphericalWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  double actualWidth;

  virtual int numParams(void) const { return 1; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
  virtual int isCylindrical(void) { return 0; }

  double computeActualWidth(void) const;
};

/** a compliant spherical wheel.  The density of the surface 
 * material is assumed
 * to be 0.5kg/m^2, from which the mass of the wheel is computed.  <p>
 * parameters:
 * <ul>
 * <li> 0 - wheel radius
 * <li> 1 - inflation pressure (in PSI)
 * </ul>
 */
class balloonWheel : public sphericalWheel {
 public:
  MAKE_COVER_FUNCTIONS(balloonWheel);
  DECLARE_PARENT_CLASS(sphericalWheel);

  cdRecord *rec;
  double psi;
  double kr;

  balloonWheel(void);
  int addContactInfo(dynoContactor *dc,
		     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);
  static int contactObjCB(void *userData, dynoContact *dc,
			  dynoContactor::contactAction action);

  virtual int createGeometry(module::handedness which);
  virtual int isCompliant(void) { return 1; }
  virtual int numParams(void) const { return 2; }
  virtual paramSpec * getParamSpec(void) const;
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
};

/** a simple cylindrical foot. 
 * parameters:
 * <ul>
 * <li> 0 - length
 * <li> 1 - tube diameter
 * <li> 2 - tube wall thickness
 * </ul>
 */
class simpleFoot : public footModule {
public:
  MAKE_COVER_FUNCTIONS(simpleFoot);
  DECLARE_PARENT_CLASS(footModule);

  virtual int numParams(void) const { return 3; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
};

/** a bilaterally-symmetric base for hexapod walkers.
 * <p>
 * parameters: 
 * <ul>
 * <li> 0 - overall length 
 * <li> 1 - height
 * <li> 2 - width
 * <li> 3 - thickness
 */
class hexapodBase : public baseModule {
public:
  MAKE_COVER_FUNCTIONS(hexapodBase);
  DECLARE_PARENT_CLASS(baseModule);

  connector *legConnectors[6];
  endPointRec *endPoints[6];
  serialChain *chains[6];

  // methods from module 
  virtual int numParams(void) const { return 4; } 
  virtual paramSpec * getParamSpec(void) const;
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 9; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
};

/// an influence for contact forces betweena balloon wheel and terrain
class balloonContactInfluence : public dynoInfluence {
 public:
  link *l;
  triple bodyPt;
  triple worldPt;
  triple f;
  triple n;
  double psi;
  double kr;
  double depth;
  double area;
  double muS, muD;
  double kp, kv, vtol;
  balloonWheel *wheel;
  double lastFp, lastVp;
  double lastNn, lastOmegaN;
  double lastDisp;
  dynoContact *dc;

  MAKE_COVER_FUNCTIONS_NO_CONS(balloonContactInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  balloonContactInfluence(dynoContact *dc, balloonWheel *wheel);
  virtual int updateFromContact(dynoContact *dc, balloonWheel *wheel);
  virtual int apply(void);
};

//@}

class wheelContactInfluence : public dynoInfluence {
 public:
  link *l;
  triple bodyPt;
  triple worldPt;
  triple f;
  triple n;
  double psi;
  double kr;
  double depth;
  double area;
  double muS, muD;
  double kp, kv, vtol;
  wheelModule *wheel;
  double lastFp, lastVp;
  double lastNn, lastOmegaN;
  double lastDisp;
  dynoContact *dc;

  MAKE_COVER_FUNCTIONS_NO_CONS(wheelContactInfluence);
  DECLARE_PARENT_CLASS(dynoInfluence);

  wheelContactInfluence(dynoContact *dc, wheelModule *wheel);
  virtual int updateFromContact(dynoContact *dc, wheelModule *wheel);
  virtual int apply(void);
};

//@}


#endif /* INClocomotion_h */
