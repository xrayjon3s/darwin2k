#ifndef INCffModules_h
#define INCffModules_h

#include <configuration.h>
#include <components.h>

class ffBase : public baseModule {
public:
  MAKE_COVER_FUNCTIONS(ffBase);
  DECLARE_PARENT_CLASS(baseModule);

  // methods from module 
  virtual double maxTorque(int dof, double vel) const;
  virtual double contTorque(int dof) const { return maxTorque(dof, 0); }
  virtual double maxVel(int dof) const { return 1e6; }
  virtual double actuatorInertia(int dof) const { return 0; }
  virtual int numParams(void) const { return 1; }
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(handedness which);
  virtual int numConnectors(void) const { return 2; }

  // methods from baseModule
  // new methods for baseModule
  virtual int isHolonomic(void) const { return 1; }
  virtual int isPlanar(void) const { return 0; }
  virtual int isFreeFlying(void) const { return 1; }

  void getInertialProperties(matrix &I, double &m, triple &com);
};

class MEETool: public toolModule {
public:
  MAKE_COVER_FUNCTIONS(MEETool);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};


#endif /* INCffModules_h */
