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
//   $Id: locomotion.h,v 1.35 2003/02/12 19:11:09 xrayjones Exp $
//
// Change history:
//   $Log: locomotion.h,v $
//   Revision 1.35  2003/02/12 19:11:09  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.34  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.33  2002/02/05 02:56:10  xrayjones
//   Fixed moonPatrol demos
//
//   Revision 1.32  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.31  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

/** @name locomotion.h
 * @memo Modules relating to robot locomotion (e.g. wheels and feet)
 */
//@{

#ifndef INClocomotion_h
#define INClocomotion_h

#ifdef D2K_INTERNAL
#include <dynoCollision.h>
#include <configuration.h>
#else
#include <darwin2k/dynoCollision.h>
#include <darwin2k/configuration.h>
#endif

class joint;
class wheelContactInfluence;

/** base class for modules specialized for terrain interaction such as
 * wheels and feet.  Some locomotor modules use non-standard contact
 * types, such as the wheelContactInfluences
 */
class locomotorModule : public toolModule {
 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(locomotorModule);
  DECLARE_PARENT_CLASS(toolModule);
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
    jt = NULL;
    radius = width = -1;
    internalResistance = 0.05;
  }
  // winfo belongs to one wheel, and is made by postInstantiationInit()
  wheelModule(const wheelModule &other)
      : locomotorModule(other),
        jt(other.jt),
        radius(other.radius),
        width(other.width),
        internalResistance(other.internalResistance) {}

 public:
  double radius, width;
  double internalResistance;
  std::unique_ptr<dynoWheelInfo> winfo;

  MAKE_ABSTRACT_COVER_FUNCTIONS(wheelModule);
  DECLARE_PARENT_CLASS(locomotorModule);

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
 * </ul>
 */
class simpleWheel : public wheelModule {
 public:
  MAKE_COVER_FUNCTIONS(simpleWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  virtual int numParams(void) const { return 2; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;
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

  rubberWheel(void) {
    kp = 1000;
    kv = 300;
  }

  virtual int isCompliant(void) { return 1; }
  virtual int numParams(void) const { return 4; }
  virtual int createGeometry(module::handedness which);
  virtual paramSpec *getParamSpec(void) const;

  int addContactInfo(dynoContactor *dc,
                     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);
  static int contactObjCB(void *userData, dynoContact *dc,
                          dynoContactor::contactAction action);
};

/** a spherical wheel.
 * parameters:
 * <ul>
 * <li> 0 - wheel radius
 * <li> 1 - kp (stiffness coefficient)
 * <li> 2 - kd (damping coefficient)
 * </ul>
 */
class sphericalWheel : public wheelModule {
 public:
  MAKE_COVER_FUNCTIONS(sphericalWheel);
  DECLARE_PARENT_CLASS(wheelModule);

  double actualWidth;

  virtual int numParams(void) const { return 3; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
  virtual int isCompliant(void) { return 1; }
  virtual int isCylindrical(void) { return 0; }

  double computeActualWidth(void) const;

  int addContactInfo(dynoContactor *dc,
                     int flags = DYNO_COMPUTE_OBSTACLE_CONTACTS);
  static int contactObjCB(void *userData, dynoContact *dc,
                          dynoContactor::contactAction action);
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
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(module::handedness which);
};

/** a simple cylindrical foot.
 * parameters:
 * <ul>
 * <li> 0 - length
 * <li> 1 - tube diameter
 * <li> 2 - tube wall thickness
 * <li> 3 - stiffness (kp)
 * <li> 4 - damping (kv)
 * </ul>
 */
class rubberFoot : public simpleFoot {
 public:
  MAKE_COVER_FUNCTIONS(rubberFoot);
  DECLARE_PARENT_CLASS(simpleFoot);

  virtual int isCompliant(void) { return 1; }
  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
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
  virtual paramSpec *getParamSpec(void) const;
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int numConnectors(void) const { return 9; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int createGeometry(handedness which);
  virtual int postInstantiationInit(void);

  // methods from baseModule
  virtual int isHolonomic(void) const { return 1; }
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
