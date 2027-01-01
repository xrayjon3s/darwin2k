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
//   $Id: components.h,v 1.1 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: components.h,v $
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.24  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

/** @name components.h
 * @memo Class definitions for motors, gearheads, and other components
 * @doc components.h contains class definitions for motors, gearheads,
 * materials, lead screws, and other discrete components used by Darwin2K
 * modules.  The 'component' abstract base class is declared in
 * <a href="componentDB.h.html">componentDB.h</a>.
 * @see componentDB.h
 *
 */

//@{

#ifndef INCcomponents_h
#define INCcomponents_h

#ifdef D2K_INTERNAL
#include <containers.h>
#include <componentDB.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/componentDB.h>
#endif

class mpoly;
class tmatrix;

//######################################################################
//
//  derived component classes
//
//######################################################################

/** Class for rotary electric motors. The assumed geometric model
 * is a cylinder whose axis is aligned with the axis of rotation.
 */
class rotaryActuator : public component {
 public:
  /// density of the motor; computed from mass, length, & diameter
  double density;

  /// the length of the motor
  double length;

  /// the diameter of the motor
  double diameter;

  /// the torque at which the motor stalls
  double stallTorque;

  /// the continuous torque rating of the motor
  double contTorque;

  /// the maximum velocity of the motor
  double maxVel;

  /// speed constant (rpm/V in the file format)
  double ks;

  /// torque constant (N/A in the file format)
  double kt;

  /// no-load current
  double i0;

  /// motor resistance
  double R;

  /// rotor inertia
  double I;

  /// speed/torque gradient in rad/s/Nm (rpm/Nm in the file format)
  double g;

  MAKE_COVER_FUNCTIONS(rotaryActuator);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(const json::Reader &values);
};

/// component class for linear actuators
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

  virtual void readValues(const json::Reader &values);
};

/// a class containing properties of gearheads
class gearBox : public component {
 public:
  /// density of the gearhead (computed from mass, length, and diameter)
  double density;

  /// length of the gearhead
  double length;

  /// diameter of the gearbox
  double diameter;

  /// maximum repeated torque
  double maxTorque;

  /// maximum continuous torque
  double contTorque;

  /// maximum momentary torque
  double momTorque;

  /// reduction ratio
  double ratio;

  /// max efficiency
  double efficiency;

  /// maximum input (not output!) velocity
  double maxVel;

  /// stiction force at output
  double stiction;

  /// dry friction at output
  double dryFriction;

  /// viscous friction at output
  double viscousFriction;

  /// inertia at input
  double inertia;

  MAKE_COVER_FUNCTIONS(gearBox);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(const json::Reader &values);
};

class leadScrew : public component {
 public:
  /// mass per unit length
  double massPerLength;

  /// maximum force (from nut, usually)
  double maxForce;

  /// diameter of the screw
  double diameter;

  /// efficiency
  double efficiency;

  /// distance travelled per angle turned
  double distPerAngle;

  /// buckling constant: E*I (I = PI*0.25*(or^4 - ir^4))
  double bucklingConstant;

  MAKE_COVER_FUNCTIONS(leadScrew);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(const json::Reader &values);
};

class material : public component {
 public:
  /// density, kg/m^3
  double density;

  /// modulus of elasticity, Pa
  double e;

  /// modulus of strength, Pa
  double g;

  /// yield strength, Pa
  /// If missing, it is infinite: the material does not limit the load.
  double sy;

  MAKE_COVER_FUNCTIONS(material);
  DECLARE_PARENT_CLASS(component);

  virtual void readValues(const json::Reader &values);
};

//######################################################################
//
// class fileGeometry
//
//######################################################################

/**
 * component class for link geometry read from a file
 */
class fileGeometry : public component {
 public:
  MAKE_COVER_FUNCTIONS(fileGeometry);
  DECLARE_PARENT_CLASS(component);

  // Modules copy the components that they use, so the copies share the
  // geometry.
  std::shared_ptr<const std::vector<std::unique_ptr<mpoly>>> mpolys;
  std::shared_ptr<const std::vector<std::unique_ptr<mpoly>>> bpolys;
  std::shared_ptr<const std::vector<std::unique_ptr<mpoly>>> dpolys;
  std::string mpolyFile;
  std::string bpolyFile;
  std::string dpolyFile;

  std::shared_ptr<const std::vector<tmatrix>> frames;

  virtual void readValues(const json::Reader &values);
};

class componentLimits {
 public:
  double maxVel;
  double contTorque, _maxTorque;
  double actI;
  double torqueA, torqueB;
  double powerA, powerB;
  double vtol;         // threshold on velocity
  double stiction;     // stiction force
  double damping;      // viscous friction
  double dryFriction;  // dry friction
  double ratio;        // total ratio

  void computeLimits(rotaryActuator *act, gearBox *gbx);

  double maxTorque(double omega, int braking, int addFriction = 1) const {
    omega = fabs(omega);
    double t = torqueA + (braking ? omega : -omega) * torqueB;
    if (addFriction) {
      if (omega < vtol) {
        // stationary; subtract static friction only
        t -= stiction;
      } else {
        // friction opposes the motion, so it helps to brake
        double friction = dryFriction + damping * omega;
        t += braking ? friction : -friction;
      }
    }
    if (t > _maxTorque)
      t = _maxTorque;
    else if (t < 0)
      t = 0;
    return t;
  }

  // omega and torque are the velocity and torque measured
  // at the output of the actuator.
  double power(double omega, double torque, int addFriction = 1) const {
    if (addFriction) {
      if (fabs(omega) > vtol) {
        torque += damping * omega + copysign(dryFriction, omega);
      }
    }
    return fabs(torque * omega) * powerA + torque * torque * powerB;
  }

  void adjustPowerForEfficiency(double eff);
  void adjustTorqueForRatio(double r, double max, double cont);
  void addStage(gearBox *gbx);
};

/** Creates an mpoly with the appropriate size and mass for the supplied
 * motor.  The mpoly is a cylindrical approximation with one end at
 * the origin, and with the axis aligned with the Z axis. */
std::unique_ptr<mpoly> createMotorPoly(rotaryActuator *act, int nfacets = 8,
                                       float *color = NULL);

/** Creates an mpoly with the appropriate size and mass for the supplied
 * gearhead.  The mpoly is a cylindrical approximation with one end at
 * the origin, and with the axis aligned with the Z axis. */
std::unique_ptr<mpoly> createGearheadPoly(gearBox *gbx, int nfacets = 8,
                                          float *color = NULL);

/** Creates two mpolys, one for a motor and one for a gearhead, and returns
 * pointers to them in the vector.  Each of the mpolys have the correct size
 * and mass for the supplied components.  The long axes of each of the mpolys
 * are aligned with the Z axis, and the mpoly for the gearhead is displaced
 * along Z so that the gearhead is attached to the end of the motor.  The
 * caller should free the vector after adding the mpolys to a part or link.
 */
std::vector<std::unique_ptr<mpoly>> createMotorAndGearheadPolys(
    rotaryActuator *act, gearBox *gbx, int nfacets = 8, float *color = NULL);

extern thread_local int useKinematicFriction;

// this is handy
#define DECLARE_LIMIT_MEMBERS(lim)                                         \
  virtual double power(joint *jt, int dof) const {                         \
    return lim.power(jt->vel(dof), jt->torque(dof), useKinematicFriction); \
  }                                                                        \
  virtual double contTorque(joint *jt, int dof) const {                    \
    return lim.contTorque;                                                 \
  }                                                                        \
  virtual double maxTorque(joint *jt, int dof, int braking = 0) const {    \
    return lim.maxTorque(jt->vel(dof), braking, useKinematicFriction);     \
  }                                                                        \
  virtual double maxVel(joint *jt, int dof) const { return lim.maxVel; }

//@}

#endif /* INCcomponents_h */
