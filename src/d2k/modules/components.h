#ifndef INCcomponents_h
#define INCcomponents_h

#include <ptrList.h>
#include <componentDB.h>

//////////////////////////////////////////////////////////////////////
//
//  derived component classes
//
//////////////////////////////////////////////////////////////////////

class rotaryActuator : public component {
public:
  double density;
  double length, diameter;
  double stallTorque, contTorque;
  double maxVel;
  double ks, kt;  // speed, torque constants
  double i0, R;   // no-load current, resistance
  double I;       // rotor inertia
  double g;       // speed/torque gradient

  MAKE_COVER_FUNCTIONS(rotaryActuator);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(symbolTableEntry *valueList);
};

class linearActuator : public component {
public:
  double density;
  double length, diameter;
  double stallForce, contForce;
  double maxVel, efficiency;
  double ks, kt;  // speed, torque constants
  double i0, R;   // no-load current, resistance
  double g;       // speed/torque gradient

  MAKE_COVER_FUNCTIONS(linearActuator);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(symbolTableEntry *valueList);
};

class gearBox : public component {
public:
  double density;
  double length, diameter;
  double maxTorque, contTorque;
  double ratio, efficiency;
  double maxVel;             // NOTE: maximum INPUT velocity, not output

  MAKE_COVER_FUNCTIONS(gearBox);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(symbolTableEntry *valueList);
};

class leadScrew : public component {
public:
  double massPerLength;
  double maxForce, diameter;
  double efficiency, distPerAngle;

  MAKE_COVER_FUNCTIONS(leadScrew);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(symbolTableEntry *valueList);
};

class material : public component {
public:
  double density;
  double e, g;

  MAKE_COVER_FUNCTIONS(material);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(symbolTableEntry *valueList);
};

material *getMaterial(int which);
rotaryActuator *getRotaryActuator(int dummy);
linearActuator *getLinearActuator(int dummy);
gearBox *getGearBox(int dummy);

class componentLimits {
public:
  double maxVel;
  double contTorque, _maxTorque;
  double actI, friction;
  double torqueA, torqueB;
  double powerA, powerB;
  
  double maxTorque(double omega) const {
    double t = torqueA - omega*torqueB;
    if (t > _maxTorque) t = _maxTorque;
    return t;
  }

  double power(double omega, double torque) const {
    torque += friction;
    return fabs(torque*omega)*powerA + torque*torque*powerB;
  }

  void computeLimits(rotaryActuator *act, gearBox *gbx);
  void adjustPowerForEfficiency(double eff);
  void adjustTorqueForRatio(double r, double max, double cont);
};

// this is handy
#define DECLARE_LIMIT_MEMBERS(lim) \
  virtual double maxTorque(int dof, double vel) const { \
    return lim.maxTorque(vel); \
  }\
  virtual double power(int dof, double vel, double torque) const { \
    return lim.power(vel, torque);\
  }\
  virtual double contTorque(int dof) const { return lim.contTorque; }\
  virtual double maxVel(int dof) const { return lim.maxVel; }\
  virtual double actuatorInertia(int dof) const { return lim.actI; }\
  virtual double friction(int dof, double vel) const { \
    return lim.friction; \
  }

#endif /* INCcomponents_h */


