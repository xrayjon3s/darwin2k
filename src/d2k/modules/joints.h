#ifndef INCjoints_h
#define INCjoints_h

#include <components.h>

class nonComponentJoint : public jointModule {
public:

  MAKE_ABSTRACT_COVER_FUNCTIONS(jointModule);
  DECLARE_PARENT_CLASS(jointModule);

  virtual int requiresContext(void) const { return 0; }
  virtual double maxVel(int) const { return 1e6; }
  virtual double maxTorque(int) const { return 1e6; }
  virtual double maxTorque(int, double) const { return 1e6; }
  virtual double contTorque(int) const { return 1e6; }
  virtual double actuatorInertia(int) const { return 0; }
};

class elbowJoint : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(elbowJoint);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
};

class offsetRevolute : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(offsetRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class inlineRevolute : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(inlineRevolute);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class dualArmBase : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(dualArmBase);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 3; }
  virtual int numDOF(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

class prismaticBeam2 : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(prismaticBeam2);
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

class prismaticBeam3 : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(prismaticBeam3)
  DECLARE_PARENT_CLASS(nonComponentJoint);
  part *p1, *p3;

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 2; }
  virtual int numDOF(void) const { return 1; }
  virtual int addAdditionalIgnoredCDPairs(void);
  virtual int requiresContext(void) const { return 0; }
};


class bushJoint : public nonComponentJoint {
public:
  MAKE_COVER_FUNCTIONS(bushJoint)
  DECLARE_PARENT_CLASS(nonComponentJoint);

  virtual int createGeometry(handedness which);
  virtual int isBase(void) const { return 0; }
  virtual int isFixed(void) const { return 0; }
  virtual int numParams(void) const { return 1; }
  virtual int numDOF(void) const { return 2; }
  virtual int numConnectors(void) const { return 3; }
  virtual int requiresContext(void) const { return 0; }
};






#endif /* INCjoints_h */
