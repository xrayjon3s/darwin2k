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
// CVS ID:
//   $Id: components.cxx,v 1.2 2003/02/12 21:16:59 xrayjones Exp $
//
// Change history:
//   $Log: components.cxx,v $
//   Revision 1.2  2003/02/12 21:16:59  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.26  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#pragma hdrstop
#include <limits>
#include <components.h>
#include <dynoAux.h>
#include <globals.h>
#include <jsonReader.h>
#include <synDB.h>

DEFINE_CLASS_ID(rotaryActuator);
DEFINE_CLASS_ID(linearActuator);
DEFINE_CLASS_ID(gearBox);
DEFINE_CLASS_ID(leadScrew);
DEFINE_CLASS_ID(material);
DEFINE_CLASS_ID(fileGeometry);

/// Reads the size and mass of a cylinder, and computes its density.
static void readCylinder(const json::Reader &values, double *length,
                         double *diameter, double *density) {
  double mass = 0;
  values.getQuantity("mass", "kg", &mass);
  if (values.getQuantity("length", "m", length) &
      values.getQuantity("diameter", "m", diameter)) {
    *density = mass / (*length * M_PI * *diameter * *diameter / 4);
  }
}

void rotaryActuator::readValues(const json::Reader &values) {
  readCylinder(values, &length, &diameter, &density);
  values.getQuantity("stallTorque", "Nm", &stallTorque);
  values.getQuantity("contTorque", "Nm", &contTorque);
  values.getQuantity("maxVel", "rad_per_s", &maxVel);
  values.getQuantity("inertia", "kgm2", &I);
  values.getQuantity("noLoadCurrent", "A", &i0);
  values.getQuantity("resistance", "Ohm", &R);
  values.getQuantity("torqueConstant", "Nm_per_A", &kt);
  values.getQuantity("speedConstant", "rad_per_s_per_V", &ks);
  values.getQuantity("speedTorqueGradient", "rad_per_s_per_Nm", &g);
}

void linearActuator::readValues(const json::Reader &values) {
  readCylinder(values, &length, &diameter, &density);
  values.getQuantity("stallForce", "N", &stallForce);
  values.getQuantity("contForce", "N", &contForce);
  values.getQuantity("maxVel", "m_per_s", &maxVel);
  values.getQuantity("noLoadCurrent", "A", &i0);
  values.getQuantity("resistance", "Ohm", &R);
  values.getQuantity("forceConstant", "N_per_A", &kt);
  values.getQuantity("speedConstant", "m_per_s_per_V", &ks);
  values.getQuantity("speedForceGradient", "m_per_s_per_N", &g);
}

void gearBox::readValues(const json::Reader &values) {
  viscousFriction = dryFriction = stiction = 0;
  inertia = 0;

  readCylinder(values, &length, &diameter, &density);
  values.getQuantity("maxTorque", "Nm", &maxTorque);
  values.getQuantity("contTorque", "Nm", &contTorque);
  momTorque = maxTorque;
  values.getOptionalQuantity("momTorque", "Nm", &momTorque);
  values.get("ratio", &ratio);
  values.getQuantity("maxVel", "rad_per_s", &maxVel);
  values.get("efficiency", &efficiency);
  values.getOptionalQuantity("inertia", "kgm2", &inertia);

  double nominalTorque;
  if (values.getOptionalQuantity("nominalTorque", "Nm", &nominalTorque)) {
    // The efficiency at the nominal torque gives the total friction.
    dryFriction = nominalTorque * (1 / efficiency - 1.0);

    // With the efficiency at another velocity, we can tell viscous and dry
    // friction apart.
    double omega1, omega2, efficiency2;
    if (values.getOptionalQuantity("testVel1", "rad_per_s", &omega1) &&
        values.getOptionalQuantity("testVel2", "rad_per_s", &omega2) &&
        values.getOptional("efficiency2", &efficiency2)) {
      // convert to output side
      omega1 /= ratio;
      omega2 /= ratio;
      viscousFriction =
          (nominalTorque * (1 / efficiency2 - 1.0) - dryFriction) /
          (omega2 - omega1);
      // compute dry friction by subtracting off viscous component
      dryFriction -= viscousFriction * omega1;
    }
  } else {
    dryFriction = contTorque * (1.0 / efficiency - 1);
  }
  stiction = dryFriction;

  // finally, try to read the values directly if they've been specified
  values.getOptionalQuantity("stiction", "Nm", &stiction);
  values.getOptionalQuantity("dryFriction", "Nm", &dryFriction);
  values.getOptionalQuantity("viscousFriction", "Nms_per_rad",
                             &viscousFriction);

  if (componentVerboseLevel >= SO_INFO) {
    logPrintf("gearBox %s:\n", name.c_str());
    logPrintf("  viscousFriction = %.3f\n", viscousFriction);
    logPrintf("  dryFriction = %.3f\n", dryFriction);
    logPrintf("  stiction = %.3f\n", stiction);
  }
}

void leadScrew::readValues(const json::Reader &values) {
  double lead;
  if (values.getOptionalQuantity("lead", "m", &lead)) {
    distPerAngle = lead / (2 * M_PI);
  } else {
    values.getQuantity("distPerAngle", "m_per_rad", &distPerAngle);
  }
  values.getQuantity("massPerLength", "kg_per_m", &massPerLength);
  values.getQuantity("maxForce", "N", &maxForce);
  values.getQuantity("diameter", "m", &diameter);
  values.get("efficiency", &efficiency);
  // default: assume full fill-factor and stainless steel
  bucklingConstant = pow(M_PI, 3) * 0.25 * pow(diameter / 2, 4) * 190e9;
  values.getOptionalQuantity("bucklingConstant", "Nm2", &bucklingConstant);
}

void material::readValues(const json::Reader &values) {
  values.getQuantity("density", "kg_per_m3", &density);
  values.getQuantity("elasticModulus", "Pa", &e);
  values.getQuantity("shearModulus", "Pa", &g);
  sy = std::numeric_limits<double>::infinity();
  values.getOptionalQuantity("yieldStrength", "Pa", &sy);
}

/** Reads the polyhedra in the file that the value names, and the frames after
 * them unless 'frames' is NULL. */
static std::unique_ptr<std::vector<std::unique_ptr<mpoly>>> readGeometry(
    const json::Reader &value, std::string *filename,
    std::shared_ptr<const std::vector<tmatrix>> *frames) {
  if (!value.read(filename)) return nullptr;

  std::unique_ptr<FILE, int (*)(FILE *)> fp(fopen(filename->c_str(), "r"),
                                            fclose);
  if (!fp) {
    value.addError("can't open geometry file \"" + *filename + "\"");
    return nullptr;
  }
  auto polys = readMPolyList(fp.get(), 0);
  if (!polys) {
    value.addError("can't read the polyhedra in \"" + *filename + "\"");
    return nullptr;
  }
  if (!frames) return polys;

  int numFrames = 0;
  if (fscanf(fp.get(), "%d", &numFrames) != 1) {
    value.addError("can't read the number of frames in \"" + *filename + "\"");
    return nullptr;
  }
  if (numFrames > 0) {
    auto newFrames = std::make_shared<std::vector<tmatrix>>();
    for (int i = 0; i < numFrames; i++) {
      tmatrix frame;
      if (!frame.read(fp.get())) {
        value.addError("can't read connector frame " + std::to_string(i) +
                       " in \"" + *filename + "\"");
        return nullptr;
      }
      newFrames->push_back(frame);
    }
    *frames = newFrames;
  }
  return polys;
}

void fileGeometry::readValues(const json::Reader &values) {
  mpolys = readGeometry(values.child("mpolyFile"), &mpolyFile, &frames);
  bpolys = readGeometry(values.optionalChild("bpolyFile"), &bpolyFile, NULL);
  dpolys = readGeometry(values.optionalChild("dpolyFile"), &dpolyFile, NULL);
}

void componentLimits::computeLimits(rotaryActuator *act, gearBox *gbx) {
  if (act->maxVel > gbx->maxVel)
    maxVel = gbx->maxVel;
  else
    maxVel = act->maxVel;
  maxVel = maxVel / gbx->ratio;

  dryFriction = act->i0 * act->kt * gbx->ratio + gbx->dryFriction;
  stiction = act->i0 * act->kt * gbx->ratio + gbx->stiction;
  damping = gbx->viscousFriction;
  ratio = gbx->ratio;

  if (componentVerboseLevel >= SO_DEBUG) {
    logPrintf("computeLimits: %s %s\n", act->name.c_str(), gbx->name.c_str());
    logPrintf("  dryFriction = %g  stiction = %g  damping = %g\n", dryFriction,
              stiction, damping);
  }
  // maxTorque(omega) = torqueA - omega*torqueB
  //   (omega, torque) for output of gearbox, not motor

  // The limits are those of the motor without friction or gearhead losses.
  // maxTorque() and power() account for friction if useKinematicFriction is
  // set, since it depends on the velocity.
  torqueA = act->stallTorque * gbx->ratio;
  torqueB = act->g > 1e-9 ? sq(gbx->ratio) / act->g : 0;

  powerA = 1.0 / (act->ks * act->kt);
  powerB = act->R / (sq(gbx->ratio * act->kt));

  if (fabs(act->ks * act->kt) < 1e-9) powerA = 0;
  if (act->R < 1e-9 || (sq(gbx->ratio * act->kt) < 1e-9)) powerB = 0;

  // compute max torque
  _maxTorque = act->stallTorque * gbx->ratio;
  if (_maxTorque > gbx->maxTorque) _maxTorque = gbx->maxTorque;

  // compute continuous torque
  contTorque = act->contTorque * gbx->ratio;
  if (contTorque > gbx->contTorque) contTorque = gbx->contTorque;

  // compute actuatorInertia
  actI = (act->I + gbx->inertia) * gbx->ratio * gbx->ratio;

  vtol = jointGlobalVtol;

  if (componentVerboseLevel >= SO_DEBUG) {
    logPrintf("  _maxTorque = %.3f\n", _maxTorque);
    logPrintf("  contTorque = %.3f\n", contTorque);
    logPrintf("  actI = %g\n", actI);
    logPrintf("  maxTorque = %.3f - omega*%.3f\n", torqueA, torqueB);
    logPrintf("  power = %.3f*torque*omega + torque*torque*%.3f\n", powerA,
              powerB);
  }
}

void componentLimits::adjustPowerForEfficiency(double eff) {
  powerA /= eff;
  powerB /= eff;
}

// r is ratio by which torque is *increased* (vel is decreased)
void componentLimits::adjustTorqueForRatio(double r, double max, double cont) {
  ratio *= r;
  maxVel /= r;
  _maxTorque *= r;
  contTorque *= r;
  if (_maxTorque > max) _maxTorque = max;
  if (contTorque > cont) contTorque = cont;

  torqueA *= r;
  torqueB *= r * r;
  powerB /= r * r;

  dryFriction *= r;
  stiction *= r;
  damping *= r * r;

  actI *= r * r;
}

void componentLimits::addStage(gearBox *gbx) {
  _maxTorque *= gbx->ratio;
  contTorque *= gbx->ratio;
  if (_maxTorque > gbx->maxTorque) _maxTorque = gbx->maxTorque;
  if (contTorque > gbx->contTorque) contTorque = gbx->contTorque;

  actI *= sq(gbx->ratio);
  ratio *= gbx->ratio;

  // see computeLimits() about friction
  torqueA *= gbx->ratio;
  torqueB *= sq(gbx->ratio);
  powerB /= sq(gbx->ratio);

  dryFriction = dryFriction * gbx->ratio + gbx->dryFriction;
  stiction = stiction * gbx->ratio + gbx->stiction;
  damping = damping * sq(gbx->ratio) + gbx->viscousFriction;

  if (maxVel > gbx->maxVel) maxVel = gbx->maxVel;
  maxVel /= gbx->ratio;
}

std::unique_ptr<mpoly> createMotorPoly(rotaryActuator *act, int nfacets,
                                       float *color) {
  return makeRegularPrism(nfacets, act->length, act->diameter / 2,
                          act->density * adjustDensity(nfacets), color);
}

std::unique_ptr<mpoly> createGearheadPoly(gearBox *gbx, int nfacets,
                                          float *color) {
  return makeRegularPrism(nfacets, gbx->length, gbx->diameter / 2,
                          gbx->density * adjustDensity(nfacets), color);
}

std::vector<std::unique_ptr<mpoly>> createMotorAndGearheadPolys(
    rotaryActuator *act, gearBox *gbx, int nfacets, float *color) {
  auto motorPoly = createMotorPoly(act, nfacets, color);
  auto gbxPoly = createGearheadPoly(gbx, nfacets, color);
  transformPolyCoords(*gbxPoly, triple(0, 0, act->length), 0);

  std::vector<std::unique_ptr<mpoly>> p;
  p.push_back(std::move(motorPoly));
  p.push_back(std::move(gbxPoly));

  return p;
}
