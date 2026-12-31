#ifndef INCskyModules_h
#define INCskyModules_h

#include "walkerModules.h"

#ifdef D2K_INTERNAL
#include <configuration.h>
#include <links.h>
#else
#include <darwin2k/configuration.h>
#include <darwin2k/links.h>
#endif

/// A gripper for walking on tubes
class skyGripper : public walkerGripper {
 public:
  MAKE_COVER_FUNCTIONS(skyGripper);
  DECLARE_PARENT_CLASS(walkerGripper);
};

/// A gripper with a wide hook, for carrying tubes
class skyGrip2 : public toolModule {
 public:
  double gripDiameter;
  double wristDiameter;
  double wristLength;
  double gripperWidth;
  double gripperThickness;

  MAKE_COVER_FUNCTIONS(skyGrip2);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

/** A tube with a third connector on its side.
 * Parameters:
 * <ul>
 * <li>0 - material
 * <li>1 - length
 * <li>2 - outer diameter
 * <li>3 - wall thickness
 * <li>4 - fraction of the length where the third connector is
 * </ul>
 */
class tLink : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(tLink);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual const connectorSpec *getConnectorSpec(void) const;
};

/** The base class of the links with a rectangular cross-section.
 * Parameters:
 * <ul>
 * <li>0 - material
 * <li>1 - length
 * <li>2 - outer height
 * <li>3 - outer width
 * <li>4 - wall thickness
 * <li>5 - distance of the connectors on the sides from the ends of the link
 * (not for skyLink1)
 * </ul>
 */
class skyBeam : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyBeam);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int numParams(void) const { return 6; }
  virtual paramSpec *getParamSpec(void) const;

 protected:
  /// where a connector is: at the end, or on one of the sides
  enum side { BASE, TIP, TOP, BOTTOM };

  /// makes the assembly with a beam that has no connectors yet
  int createBeam(void);
  /** adds a connector.
   * @param z the distance from the base of the link; only for the sides */
  void addConnector(side s, double z = 0);
};

/// A beam with connectors at its ends
class skyLink1 : public skyBeam {
 public:
  MAKE_COVER_FUNCTIONS(skyLink1);
  DECLARE_PARENT_CLASS(skyBeam);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
};

/// A beam with one connector at its base, and two on opposite sides of its tip
class skyLink2 : public skyBeam {
 public:
  MAKE_COVER_FUNCTIONS(skyLink2);
  DECLARE_PARENT_CLASS(skyBeam);

  virtual int createGeometry(handedness which);
  virtual int numConnectors(void) const { return 3; }
  virtual const connectorSpec *getConnectorSpec(void) const;
};

/// A beam with connectors on opposite sides of its ends
class skyLink3 : public skyBeam {
 public:
  MAKE_COVER_FUNCTIONS(skyLink3);
  DECLARE_PARENT_CLASS(skyBeam);

  virtual int createGeometry(handedness which);
};

/// A beam with one connector at its base, and one on the side of its tip
class skyLink4 : public skyBeam {
 public:
  MAKE_COVER_FUNCTIONS(skyLink4);
  DECLARE_PARENT_CLASS(skyBeam);

  virtual int createGeometry(handedness which);
};

/** The body of a robot with several arms: a short tube with connectors around
 * it.
 * Parameters:
 * <ul>
 * <li>0 - material
 * <li>1 - number of connectors
 * <li>2 - length
 * <li>3 - outer diameter
 * <li>4 - wall thickness
 * </ul>
 */
class skyHub : public hollowTube {
 public:
  enum { MAX_CONNECTORS = 8 };

  MAKE_COVER_FUNCTIONS(skyHub);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const;
  virtual const connectorSpec *getConnectorSpec(void) const;
  /// it is short and wide, so that it hardly bends
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual double checkInternalForces(void);
};

/// adds the modules to the synDatabase
void addSkyModules(void);

#endif /* INCskyModules_h */
