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
//  int rotaryActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int rotaryActuator::readValues(symbolTableEntry *valueList) {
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
  return 1;
}

//////////////////////////////////////////////////////////////////////
//  linearActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int linearActuator::readValues(symbolTableEntry *valueList) {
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
  return 1;
}

//////////////////////////////////////////////////////////////////////
//  int gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int gearBox::readValues(symbolTableEntry *valueList) {
  double mass, rpm;

  readValue(mass, "m", valueList);
  readValue(length, "l", valueList);
  readValue(diameter,"d", valueList);
  readValue(maxTorque, "mt", valueList);
  readValue(contTorque, "ct", valueList);
  readValue(ratio, "r", valueList);
  readValue(efficiency,"e", valueList);
  readValue(rpm, "v", valueList);

  maxVel = rpm*2*M_PI/60.0;
  density = mass/(length*M_PI*diameter*diameter/4);
  checkAndFreeSymbols(valueList);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//  int gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int leadScrew::readValues(symbolTableEntry *valueList) {
  readValue(distPerAngle, "k", valueList);
  readValue(massPerLength, "mpl", valueList);
  readValue(maxForce, "mf", valueList);
  readValue(diameter,"d", valueList);
  readValue(efficiency,"e", valueList);

  checkAndFreeSymbols(valueList);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//  int material::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int material::readValues(symbolTableEntry *valueList) {
  readValue(density, "d", valueList);
  readValue(e, "e", valueList);
  readValue(g, "g", valueList);

  checkAndFreeSymbols(valueList);
  return 1;
}



void componentLimits::computeLimits(rotaryActuator *act, gearBox *gbx) {
  if (act->maxVel > gbx->maxVel) maxVel = gbx->maxVel;
  else maxVel = act->maxVel;
  maxVel = maxVel/gbx->ratio;

  // compute coulomb friction
  friction = act->i0*act->kt*gbx->ratio;

  // maxTorque(omega) = torqueA - omega*torqueB
  //   (omega, torque for output of gearbox, not motor
  torqueA = act->stallTorque*gbx->ratio - friction;
  torqueB = sq(gbx->ratio)/(act->g);

  // power(omega, torque) = (torque+friction)*omega*powerA + 
  //   (torque+friction)^2 * powerB   
  powerA = 1.0/(act->ks*act->kt*gbx->efficiency);
  powerB = act->R/(gbx->efficiency*sq(gbx->ratio*act->kt));

  // compute max torque
  _maxTorque = act->stallTorque*gbx->ratio;
  if (_maxTorque > gbx->maxTorque) _maxTorque = gbx->maxTorque;

  // compute continuous torque
  contTorque = act->contTorque*gbx->ratio;
  if (contTorque > gbx->contTorque) contTorque = gbx->contTorque;

  // compute actuatorInertia
  actI = act->I*gbx->ratio*gbx->ratio;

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
}


// KLUDGE for now to get stuff working

material *getMaterial(int which) {
  material *m = new material;
  switch(which%3) {
  case 0:
    m->density = 2700;
    m->e = 71e9;
    m->g = 26.2e9;
    sprintf(m->name, "aluminum");
    break;
  case 1:
    m->density = 8700;
    m->e = 127e9;
    m->g = 48.3e9;
    sprintf(m->name, "nickel steel");
    break;
  case 2:
    m->density = 7755;
    m->e = 190e9;
    m->g = 73.1e9;
    sprintf(m->name, "stainless steel");
    break;
  };

  return m;
}



rotaryActuator *getRotaryActuator(int dummy) {
  rotaryActuator *act = new rotaryActuator;
  act->density = 2700;
  act->length = 0.2;
  act->diameter = 0.1;
  act->stallTorque = 100;
  act->maxVel = 60*2*M_PI;
  sprintf(act->name, "testMotor1");

  return act;
}

linearActuator *getLinearActuator(int dummy) {
  linearActuator *act = new linearActuator;
  act->density = 2700;
  act->length = 0.2;
  act->diameter = 0.1;
  act->stallForce = 100;
  act->maxVel = 60*2*M_PI;
  sprintf(act->name, "testMotor1");
  
  return act;
}

gearBox *getGearBox(int dummy) {
  gearBox *g = new gearBox;
  g->length = 0.02;
  g->density = 2700;
  g->diameter = 0.15;
  g->maxTorque = 1000;
  g->ratio = 100;

  return g;
}

