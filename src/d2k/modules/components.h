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

#ifndef INCcomponents_h
#define INCcomponents_h

#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <componentDB.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/componentDB.h>
#endif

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

  virtual int readValues(symbolTableEntry *valueList);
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

  virtual int readValues(symbolTableEntry *valueList);
};

class gearBox : public component {
public:
  double density;
  double length, diameter;
  double maxTorque, contTorque;
  double ratio, efficiency;
  double maxVel;             // NOTE: maximum INPUT velocity, not output
  double stiction;           // at output side 
  double dryFriction;        // at output side
  double viscousFriction;    // at output side
  double inertia;            // input side

  MAKE_COVER_FUNCTIONS(gearBox);
  DECLARE_PARENT_CLASS(component);

  virtual int readValues(symbolTableEntry *valueList);
};

class leadScrew : public component {
public:
  double massPerLength;
  double maxForce, diameter;
  double efficiency, distPerAngle;

  MAKE_COVER_FUNCTIONS(leadScrew);
  DECLARE_PARENT_CLASS(component);

  virtual int readValues(symbolTableEntry *valueList);
};

class material : public component {
public:
  double density;
  double e, g;

  MAKE_COVER_FUNCTIONS(material);
  DECLARE_PARENT_CLASS(component);

  virtual int readValues(symbolTableEntry *valueList);
};

class componentLimits {
public:
  double maxVel;
  double contTorque, _maxTorque;
  double actI;
  double torqueA, torqueB;
  double powerA, powerB;
  double vtol;            // threshold on velocity
  double stiction;        // stiction force   
  double damping;         // viscous friction 
  double dryFriction;     // dry friction
  
  void computeLimits(rotaryActuator *act, gearBox *gbx);

  // returns the maximum available output torque given output omega
  // note: omega < 0 implies that braking is desired
  double maxTorque(double omega, int addFriction = 1) const {
    double t = torqueA - omega*torqueB;
    if (addFriction) {
      if (fabs(omega) < vtol) {
	// stationary; subtract static friction only
	t -= stiction;
      } else {
	t -= dryFriction - damping*omega;
      }
    }
    if (t > _maxTorque) t = _maxTorque;
    else if (t < 0) t = 0;
    return t;
  }

  // omega and torque are the velocity and torque measured
  // at the output of the actuator. 
  double power(double omega, double torque, int addFriction = 1) const {
    if (addFriction) {
      if (fabs(omega) > vtol) {
	torque += damping*omega + copysign(dryFriction, omega);
      }
    }
    return fabs(torque*omega)*powerA + torque*torque*powerB;
  }

  void adjustPowerForEfficiency(double eff);
  void adjustTorqueForRatio(double r, double max, double cont);
  void addStage(gearBox *gbx);
};

extern int useKinematicFriction;

// this is handy
#define DECLARE_LIMIT_MEMBERS(lim) \
  virtual double maxTorque(int dof, double vel) const { \
    return lim.maxTorque(vel, useKinematicFriction); \
  }\
  virtual double power(int dof, double vel, double torque) const { \
    return lim.power(vel, torque, useKinematicFriction);\
  }\
  virtual double contTorque(int dof) const { return lim.contTorque; }\
  virtual double maxVel(int dof) const { return lim.maxVel; }\
  virtual double actuatorInertia(int dof) const { return lim.actI; }\
  virtual double dynamicFriction(int dof, double vel) const {\
    if (fabs(vel) > lim.vtol) {\
      return copysign(lim.dryFriction, vel) + vel*lim.damping;\
    }\
    return 0;\
  }\
  virtual double stiction(int dof) const {\
    return lim.stiction;\
  }

#endif /* INCcomponents_h */


