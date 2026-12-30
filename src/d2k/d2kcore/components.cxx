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
#include <globals.h>
#include <synDB.h>
#include <components.h>
#include <dynoAux.h>

DEFINE_CLASS_ID(rotaryActuator);
DEFINE_CLASS_ID(linearActuator);
DEFINE_CLASS_ID(gearBox);
DEFINE_CLASS_ID(leadScrew);
DEFINE_CLASS_ID(material);
DEFINE_CLASS_ID(fileGeometry);

//////////////////////////////////////////////////////////////////////
//  void rotaryActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int rotaryActuator::readValues(symbolTableEntry *valueList) {
  double mass, rpm;
  int retval = 1;

  retval &= readValue(mass, "m", valueList);
  retval &= readValue(length, "l", valueList);
  retval &= readValue(diameter, "d", valueList);
  retval &= readValue(stallTorque, "mt", valueList);
  retval &= readValue(contTorque, "ct", valueList);
  retval &= readValue(rpm, "v", valueList);
  // readValue(efficiency, "e", valueList);
  retval &= readValue(I, "I", valueList);
  retval &= readValue(i0, "i0", valueList);
  retval &= readValue(R, "R", valueList);
  retval &= readValue(kt, "kt", valueList);
  retval &= readValue(ks, "ks", valueList);
  retval &= readValue(g, "g", valueList);

  ks *= M_PI / 30;             // rpm to rad/s
  maxVel = rpm * M_PI / 30.0;  // rpm to rad/s
  density = mass / (length * M_PI * diameter * diameter / 4);
  checkAndFreeSymbols(valueList);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//  linearActuator::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int linearActuator::readValues(symbolTableEntry *valueList) {
  double mass;
  int retval = 1;

  retval &= readValue(mass, "m", valueList);
  retval &= readValue(length, "l", valueList);
  retval &= readValue(diameter, "d", valueList);
  retval &= readValue(stallForce, "mf", valueList);
  retval &= readValue(contForce, "cf", valueList);
  retval &= readValue(maxVel, "v", valueList);
  // readValue(efficiency,"e", valueList);
  retval &= readValue(i0, "i0", valueList);
  retval &= readValue(R, "R", valueList);
  retval &= readValue(kt, "kt", valueList);
  retval &= readValue(ks, "ks", valueList);
  retval &= readValue(g, "g", valueList);

  density = mass / (length * M_PI * diameter * diameter / 4);
  checkAndFreeSymbols(valueList);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//  void gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int gearBox::readValues(symbolTableEntry *valueList) {
  double mass, rpm;
  double nominalTorque = -1;
  double omega1, omega2;
  double nt;
  double e2;
  int retval = 1;

  viscousFriction = dryFriction = stiction = 0;
  inertia = 0;

  retval &= readValue(mass, "m", valueList);
  retval &= readValue(length, "l", valueList);
  retval &= readValue(diameter, "d", valueList);
  retval &= readValue(maxTorque, "mt", valueList);
  retval &= readValue(contTorque, "ct", valueList);
  if (!readValue(momTorque, "momt", valueList, 1)) {
    momTorque = maxTorque;
  }
  retval &= readValue(ratio, "r", valueList);
  retval &= readValue(rpm, "v", valueList);
  retval &= readValue(efficiency, "e", valueList);

  readValue(inertia, "I", valueList, 1);

  maxVel = rpm * 2 * M_PI / 60.0;

  if (componentVerboseLevel >= SO_INFO) {
    logPrintf("gearBox %s:\n", name);
  }
  if (readValue(nt, "nt", valueList, 1)) {
    // use nominal torque nt to try to compute frictional properties

    if (componentVerboseLevel >= SO_INFO) {
      logPrintf("  *** using nominal torque nt = %f\n", nt);
    }

    if (readValue(omega1, "rpm1", valueList, 1) &&
        readValue(omega2, "rpm2", valueList, 1) &&
        readValue(e2, "e2", valueList, 1)) {
      // we can figure out viscous & dry friction from the supplied
      // efficiencies and rpms

      // compute total friction at nominal torque & rpm
      dryFriction = nt * (1 / efficiency - 1.0);

      if (componentVerboseLevel >= SO_INFO) {
        logPrintf("  *** using efficiencies to compute friction\n");
        logPrintf("      e1: %0.3f  omega1: %.0f\n", efficiency, omega1);
        logPrintf("      e2: %0.3f  omega2: %.0f\n", e2, omega2);
        logPrintf("  *** totalFriction = %.3f\n", dryFriction);
      }

      // convert rpms to output side, and rad/s
      omega1 = (omega1 * 2 * M_PI / ratio) / 60;
      omega2 = (omega2 * 2 * M_PI / ratio) / 60;

      // compute viscous friction
      viscousFriction = (nt * (1 / e2 - 1.0) - dryFriction) / (omega2 - omega1);

      // compute dry friction by subtracting off viscous component
      dryFriction -= viscousFriction * omega1;

      if (componentVerboseLevel >= SO_INFO) {
        logPrintf("  viscousFriction = %.3f\n", viscousFriction);
        logPrintf("  dryFriction = %.3f\n", dryFriction);
      }

    } else {
      // just use the efficiency at nominal torque to compute dry friction
      dryFriction = nt * (1.0 / efficiency - 1);
      if (componentVerboseLevel >= SO_INFO) {
        logPrintf("  dryFriction = %.3f\n", dryFriction);
      }
    }
  } else {
    dryFriction = contTorque * (1.0 / efficiency - 1);

#if 0
    // dryFriction, for now, is the total friction at maxVel*0.2
    // arbitrary assumption: viscous friction is 10% of frictional
    // force at maxVel*0.1.  based on that, compute the viscous
    // friction coefficient
    viscousFriction = dryFriction*0.1/((maxVel/ratio)*0.2);

    // decrease dryFriction to account for the viscous friction
    dryFriction *= 0.8;
#endif
    if (componentVerboseLevel >= SO_INFO) {
      logPrintf("  dryFriction = %.3f\n", dryFriction);
      logPrintf("  viscousFriction = %.3f\n", viscousFriction);
    }
  }
  stiction = dryFriction;

  // finally, try to read the values directly if they've been specified
  int readFriction = 0;
  readFriction |= readValue(stiction, "stiction", valueList, 1);
  readFriction |= readValue(dryFriction, "dryFriction", valueList, 1);
  readFriction |= readValue(viscousFriction, "viscousFriction", valueList, 1);

  if (readFriction && componentVerboseLevel >= SO_INFO) {
    logPrintf("read friction properties\n");
    logPrintf("  viscousFriction = %.3f\n", viscousFriction);
    logPrintf("  dryFriction = %.3f\n", dryFriction);
    logPrintf("  stiction = %.3f\n", stiction);
  }

  density = mass / (length * M_PI * diameter * diameter / 4);
  checkAndFreeSymbols(valueList);

  return retval;
}

//////////////////////////////////////////////////////////////////////
//  void gearBox::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int leadScrew::readValues(symbolTableEntry *valueList) {
  int retval = 1;
  double lead;

  if (readValue(lead, "lead", valueList, 1)) {
    distPerAngle = lead / (2 * M_PI);
    retval = 1;
  } else {
    retval &= readValue(distPerAngle, "k", valueList);
  }
  retval &= readValue(massPerLength, "mpl", valueList);
  retval &= readValue(maxForce, "mf", valueList);
  retval &= readValue(diameter, "d", valueList);
  retval &= readValue(efficiency, "e", valueList);
  if (!readValue(bucklingConstant, "bucklingConstant", valueList, 1)) {
    // default: assume full fill-factor and stainless steel
    bucklingConstant = pow(M_PI, 3) * 0.25 * pow(diameter / 2, 4) * 190e9;
  }

  checkAndFreeSymbols(valueList);
  return retval;
}

//////////////////////////////////////////////////////////////////////
//  void material::readValues(symbolTableEntry *valueList)
//////////////////////////////////////////////////////////////////////

int material::readValues(symbolTableEntry *valueList) {
  int retval = 1;

  retval &= readValue(density, "d", valueList);
  retval &= readValue(e, "e", valueList);
  retval &= readValue(g, "g", valueList);
  retval &= readValue(sy, "sy", valueList);

  checkAndFreeSymbols(valueList);
  return retval;
}

fileGeometry::fileGeometry(void) {
  mpolys = bpolys = dpolys = NULL;
  mpolyFile[0] = bpolyFile[0] = dpolyFile[0] = 0;
  frames = NULL;
}

fileGeometry::~fileGeometry(void) {
  int i;

  if (mpolys) {
    for (i = 0; i < isize(*mpolys); i++) {
      delete (*mpolys)[i];
    }

    delete mpolys;
  }

  if (dpolys) {
    for (i = 0; i < isize(*dpolys); i++) {
      delete (*dpolys)[i];
    }

    delete dpolys;
  }

  if (bpolys) {
    for (i = 0; i < isize(*bpolys); i++) {
      delete (*bpolys)[i];
    }

    delete bpolys;
  }

  if (frames) {
    for (i = 0; i < isize(*frames); i++) {
      delete (*frames)[i];
    }
    delete frames;
  }
}

std::vector<mpoly *> *fileGeometryHelper(const char *fname, FILE *&fp) {
  fp = fopen(fname, "r");

  if (!fp) {
    logError("fileGeometry::readValues");
    logPrintf("  couldn't open geometry %s\n", fname);
    return 0;
  }

  std::vector<mpoly *> *p = readMPolyList(fp, 0);
  if (!p) {
    logError("fileGeometry::readValues");
    logPrintf("  failed to read mpolys from file %s\n", fname);
    return 0;
  }

  return p;
}

int fileGeometry::readValues(symbolTableEntry *valueList) {
  int i;

  if (!readValue(mpolyFile, "mpolyFile", valueList)) {
    logError("fileGeometry::readValues");
    logPrintf("  no value specified for 'mpolyFile'\n");
    return 0;
  }

  FILE *fp;

  if (!(mpolys = fileGeometryHelper(mpolyFile, fp))) {
    return 0;
  }

  int numFrames = 0;

  if (fscanf(fp, "%d", &numFrames) != 1) {
    logError("fileGeometry::readValues");
    logPrintf("  couldn't read number of frames from mpolyFile %s\n",
              mpolyFile);
    return 0;
  }

  if (numFrames > 0) {
    frames = new std::vector<tmatrix *>[numFrames];

    for (i = 0; i < numFrames; i++) {
      tmatrix *frame = new tmatrix;
      if (!frame->read(fp)) {
        logError("fileGeometry::readValues");
        logPrintf("  failed read connector frame %d from file %s\n", i,
                  mpolyFile);
        return 0;
      }
      frames->push_back(frame);
    }
  }

  fclose(fp);

  if (readValue(bpolyFile, "bpolyFile", valueList, 1)) {
    if (!(bpolys = fileGeometryHelper(bpolyFile, fp))) {
      if (fp) fclose(fp);
      return 0;
    }
  }

  if (readValue(dpolyFile, "dpolyFile", valueList, 1)) {
    if (!(dpolys = fileGeometryHelper(dpolyFile, fp))) {
      if (fp) fclose(fp);
      return 0;
    }
  }

  return 1;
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
    logPrintf("computeLimits: %s %s\n", act->name, gbx->name);
    logPrintf("  dryFriction = %g  stiction = %g  damping = %g\n", dryFriction,
              stiction, damping);
  }
  // maxTorque(omega) = torqueA - omega*torqueB
  //   (omega, torque) for output of gearbox, not motor

  if (useKinematicFriction) {
    // account for friction in torqueA
    useKinematicFriction = 0;
    torqueA = act->stallTorque * gbx->ratio - dryFriction;

    if (act->g > 1e-9) {
      torqueB = sq(gbx->ratio) / (act->g);
    } else {
      torqueB = 0;
    }

    // power(omega, torque) = (torque+friction)*omega*powerA +
    //   (torque+friction)^2 * powerB
    if (fabs(act->ks * act->kt * gbx->efficiency) > 1e-9) {
      powerA = 1.0 / (act->ks * act->kt * gbx->efficiency);
    } else {
      powerA = 0;
    }

    if (fabs(gbx->efficiency * sq(gbx->ratio * act->kt)) > 1e-9) {
      powerB = act->R / (gbx->efficiency * sq(gbx->ratio * act->kt));
    } else {
      powerB = 0;
    }
  } else {
    // we'll account for friction in the call to maxTorque() and power(),
    // as friction depends on vel
    torqueA = act->stallTorque * gbx->ratio;
    torqueB = act->g > 1e-9 ? sq(gbx->ratio) / act->g : 0;

    // gearhead friction is now being included in the the torque, so we
    // don't use gearhead efficiency here
    powerA = 1.0 / (act->ks * act->kt);
    powerB = act->R / (sq(gbx->ratio * act->kt));

    if (fabs(act->ks * act->kt) < 1e-9) powerA = 0;
    if (act->R < 1e-9 || (sq(gbx->ratio * act->kt) < 1e-9)) powerB = 0;
  }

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

  actI *= r * r;
}

void componentLimits::addStage(gearBox *gbx) {
  _maxTorque *= gbx->ratio;
  contTorque *= gbx->ratio;
  if (_maxTorque > gbx->maxTorque) _maxTorque = gbx->maxTorque;
  if (contTorque > gbx->contTorque) contTorque = gbx->contTorque;

  actI *= sq(gbx->ratio);
  ratio *= gbx->ratio;

  if (useKinematicFriction) {
    // account for friction in torqueA
    torqueA *= gbx->ratio;
    torqueA -= gbx->dryFriction;
    torqueB *= sq(gbx->ratio);

    powerA /= gbx->efficiency;
    powerB /= sq(gbx->ratio);
  } else {
    // we'll account for friction in the call to maxTorque() and power(),
    // as friction depends on vel
    torqueA *= gbx->ratio;
    torqueB *= sq(gbx->ratio);

    // gearhead friction is now being included in the the torque, so we
    // don't use gearhead efficiency here
    powerB /= sq(gbx->ratio);
  }

  dryFriction = dryFriction * gbx->ratio + gbx->dryFriction;
  stiction = stiction * gbx->ratio + gbx->stiction;
  damping = damping * gbx->ratio + gbx->viscousFriction;

  if (maxVel > gbx->maxVel) maxVel = gbx->maxVel;
  maxVel /= gbx->ratio;
}

mpoly *createMotorPoly(rotaryActuator *act, int nfacets, float *color) {
  return makeRegularPrism(nfacets, act->length, act->diameter / 2,
                          act->density * adjustDensity(nfacets), color);
}

mpoly *createGearheadPoly(gearBox *gbx, int nfacets, float *color) {
  return makeRegularPrism(nfacets, gbx->length, gbx->diameter / 2,
                          gbx->density * adjustDensity(nfacets), color);
}

std::vector<mpoly *> *createMotorAndGearheadPolys(rotaryActuator *act,
                                                  gearBox *gbx, int nfacets,
                                                  float *color) {
  mpoly *motorPoly = createMotorPoly(act, nfacets, color);
  mpoly *gbxPoly = createGearheadPoly(gbx, nfacets, color);
  transformPolyCoords(gbxPoly, triple(0, 0, act->length), 0);

  std::vector<mpoly *> *p = new std::vector<mpoly *>;
  p->push_back(motorPoly);
  p->push_back(gbxPoly);

  return p;
}
