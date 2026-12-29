#ifndef INCskyModules_h
#define INCskyModules_h

#ifdef D2K_INTERNAL
#include <configuration.h>
#include <links.h>
#else
#include <darwin2k/configuration.h>
#include <darwin2k/links.h>
#endif

class skyGripper : public toolModule {
 public:
  double gripDiameter;
  double wristDiameter;
  double wristLength;
  double gripperWidth;
  double gripperThickness;

  MAKE_COVER_FUNCTIONS(skyGripper);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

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
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer diameter
//              3 - wall thickness
//              4 - fraction of length where connector is located
class tLink : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(tLink);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual int numConnectors(void) const { return 3; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

// parameters:  0 - material
//              1 - length
//              2 - outer height
//              3 - outer width
//              4 - wall thickness
class skyLink1 : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyLink1);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual int numConnectors(void) const { return 2; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer height
//              3 - outer width
//              4 - wall thickness
//              5 - offset
class skyLink2 : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyLink2);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 3; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer height
//              3 - outer width
//              4 - wall thickness
//              5 - offset
class skyLink3 : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyLink3);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer height
//              3 - outer width
//              4 - wall thickness
//              5 - offset
class skyLink4 : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyLink4);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 6; }
  virtual int numConnectors(void) const { return 2; }
};

// parameters:  0 - material
//              1 - number of links
//              2 - length
//              3 - diameter
//              4 - wall thickness
class skyHub : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(skyHub);
  DECLARE_PARENT_CLASS(hollowTube);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual int numConnectors(void) const { return getParam(1)->val; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

#endif /* INCskyModules_h */
