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

#pragma hdrstop
#include <systemIncs.h>
#include <synDB.h>
#include <components.h>

DEFINE_CLASS_ID(rotaryActuator);
DEFINE_CLASS_ID(linearActuator);
DEFINE_CLASS_ID(gearBox);
DEFINE_CLASS_ID(leadScrew);
DEFINE_CLASS_ID(material);

//////////////////////////////////////////////////////////////////////
//  void rotaryActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

void rotaryActuator::readValues(symbolTableEntry *valueList) {
  double mass, rpm;

  readValue(mass, "m", valueList);
  readValue(length, "l", valueList);
  readValue(diameter,"d", valueList);
  readValue(stallTorque, "mt", valueList);
  readValue(contTorque, "ct", valueList);
  readValue(rpm, "v", valueList);
  //readValue(efficiency, "e", valueList);
  readValue(I, "I", valueList);
  readValue(i0, "i0", valueList);
  readValue(R, "R", valueList);
  readValue(kt, "kt", valueList);
  readValue(ks, "ks", valueList);
  readValue(g, "g", valueList);

  ks *= M_PI/30;             // rpm to rad/s
  maxVel = rpm*M_PI/30.0;    // rpm to rad/s
  density = mass/(length*M_PI*diameter*diameter/4);
  checkAndFreeSymbols(valueList);
}

//////////////////////////////////////////////////////////////////////
//  linearActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

void linearActuator::readValues(symbolTableEntry *valueList) {
  double mass;

  readValue(mass, "m", valueList);
  readValue(length, "l", valueList);
  readValue(diameter,"d", valueList);
  readValue(stallForce, "mf", valueList);
  readValue(contForce, "cf", valueList);
  readValue(maxVel, "v", valueList);
  //readValue(efficiency,"e", valueList);
  readValue(i0, "i0", valueList);
  readValue(R, "R", valueList);
  readValue(kt, "kt", valueList);
  readValue(ks, "ks", valueList);
  readValue(g, "g", valueList);

  density = mass/(length*M_PI*diameter*diameter/4);
  checkAndFreeSymbols(valueList);
}

//////////////////////////////////////////////////////////////////////
//  void gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

void gearBox::readValues(symbolTableEntry *valueList) {
  double mass, rpm;

  readValue(mass, "m", valueList);
  readValue(length, "l", valueList);
  readValue(diameter,"d", valueList);
  readValue(maxTorque, "mt", valueList);
  readValue(contTorque, "ct", valueList);
  readValue(ratio, "r", valueList);
  readValue(efficiency,"e", valueList);
  readValue(rpm, "v", valueList);

  dryFriction = contTorque*(1.0/efficiency - 1);
  stiction = dryFriction;
  readValue(stiction, "stiction", valueList);
  readValue(dryFriction, "dryFriction", valueList);

  maxVel = rpm*2*M_PI/60.0;
  density = mass/(length*M_PI*diameter*diameter/4);
  checkAndFreeSymbols(valueList);
}

//////////////////////////////////////////////////////////////////////
//  void gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

void leadScrew::readValues(symbolTableEntry *valueList) {
  readValue(distPerAngle, "k", valueList);
  readValue(massPerLength, "mpl", valueList);
  readValue(maxForce, "mf", valueList);
  readValue(diameter,"d", valueList);
  readValue(efficiency,"e", valueList);

  checkAndFreeSymbols(valueList);
}

//////////////////////////////////////////////////////////////////////
//  void material::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

void material::readValues(symbolTableEntry *valueList) {
  readValue(density, "d", valueList);
  readValue(e, "e", valueList);
  readValue(g, "g", valueList);

  checkAndFreeSymbols(valueList);
}



void componentLimits::computeLimits(rotaryActuator *act, gearBox *gbx) {
  if (act->maxVel > gbx->maxVel) maxVel = gbx->maxVel;
  else maxVel = act->maxVel;
  maxVel = maxVel/gbx->ratio;

  // compute coulomb friction
  dryFriction = act->i0*act->kt*gbx->ratio + gbx->dryFriction;
  stiction = act->i0*act->kt*gbx->ratio + gbx->stiction;
  damping = 0;

  // maxTorque(omega) = torqueA - omega*torqueB
  //   (omega, torque) for output of gearbox, not motor
  torqueA = act->stallTorque*gbx->ratio;
  torqueB = sq(gbx->ratio)/(act->g);

  // power(omega, torque) = (torque+friction)*omega*powerA + 
  //   (torque+friction)^2 * powerB   
#if 0	
  powerA = 1.0/(act->ks*act->kt*gbx->efficiency);
  powerB = act->R/(gbx->efficiency*sq(gbx->ratio*act->kt));
#else
  // gearhead friction is now being included in the the torque, so we
  // don't use gearhead efficiency here
  powerA = 1.0/(act->ks*act->kt);
  powerB = act->R/(sq(gbx->ratio*act->kt));
#endif
  // compute max torque
  _maxTorque = act->stallTorque*gbx->ratio;
  if (_maxTorque > gbx->maxTorque) _maxTorque = gbx->maxTorque;

  // compute continuous torque
  contTorque = act->contTorque*gbx->ratio;
  if (contTorque > gbx->contTorque) contTorque = gbx->contTorque;

  // compute actuatorInertia
  actI = act->I*gbx->ratio*gbx->ratio;

  vtol = jointGlobalVtol;
}

void componentLimits::adjustPowerForEfficiency(double eff) {
  powerA /= eff;
  powerB /= eff;
}

// r is ratio by which torque is *increased* (vel is decreased)
void componentLimits::adjustTorqueForRatio(double r, double max, double cont) {
  maxVel /= r;
  _maxTorque *= r;
  contTorque *= r;
  if (_maxTorque > max) _maxTorque = max;
  if (contTorque > cont) contTorque = cont;

  torqueA *= r;
  torqueB *= r;
  powerB /= r*r;
}


