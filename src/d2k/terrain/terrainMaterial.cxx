#define D2K_INTERNAL
#include <globals.h> 
#include <dyno.h>
#include <dynoAux.h>
#include <paramParser.h>
#include "terrainMaterial.h"

//////////////////////////////////////////////////////////////////////
// terrainMaterial
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// 
// int terrainMaterial::readParams(paramParser *p)
// 
//////////////////////////////////////////////////////////////////////

int terrainMaterial::readParams(paramParser *p) {
  int retval = 1;
  double gravity;

  int cohesionlessSinkage = 1;

  retval &= p->GET_ENUM(materialType);
  if (materialType != ROCK) {
    retval &= p->GET_DOUBLE(grainSize);
    retval &= p->GET_DOUBLE(bulkDensity);
    retval &= p->GET_DOUBLE(cohesion);
    retval &= p->GET_DOUBLE(internalFriction);
    retval &= p->GET_DOUBLE(gravity);
    p->QGET_INT(cohesionlessSinkage);
  } else {
    grainSize = 0.2;
    bulkDensity = 2600;
    cohesion = 1e6;
    internalFriction = 60;
    gravity = 9.8;
  }

  cohesion *= 1e3;
  internalFriction *= M_PI/180.0;
  tanPhi = tan(internalFriction);
  
  if (!retval) {
    logError("terrainMaterial::readParams");
    logPrintf("  one or more required parameters was missing\n");
    return 0;
  }
  
  if (materialType != terrainMaterial::ROCK) {
    retval &= p->GET_DOUBLE(Nc);
    retval &= p->GET_DOUBLE(Ng);
    retval &= p->GET_DOUBLE(Nq);
  }

  computeDerivedConstants(gravity);

  return retval;
}

//////////////////////////////////////////////////////////////////////
// 
// terrainMaterial::computeDerivedConstants(double gravity)
// 
//////////////////////////////////////////////////////////////////////

void terrainMaterial::computeDerivedConstants(double gravity) {
  cNc = cohesion*1000*Nc;
  gamma = bulkDensity*gravity;
  tanPhi = tan(internalFriction);
}

//////////////////////////////////////////////////////////////////////
// 
// double terrainMaterial::computeSinkage(double force, double width, 
//                                        double area)
// 
//////////////////////////////////////////////////////////////////////

double terrainMaterial::computeSinkage(double &force, double width, 
				       double area, double maxZw,
				       int assumeCohesionless) {
  // p = c*Nc + (gamma*zw)*Nq + 0.5*width*gamma*Ng

  if (assumeCohesionless < 0) assumeCohesionless = cohesionlessSinkage;

  double cNc2 = assumeCohesionless ? 0 : cNc;
  double temp = cNc2 + 0.5*width*gamma*Ng;
  double force2 = force > 0 ? force : 0;

  double zw = (force2/area - temp)/(gamma*Nq);
  if (zw < 0) zw = 0;
  else if (zw > maxZw) {
    zw = maxZw;
    if (force > 0) {
      force = area*(temp + gamma*zw*Nq);
    }
  }

  return zw;
}

//////////////////////////////////////////////////////////////////////
// 
// double terrainMaterial::computeSinkage(double &force, double width, 
//                                        double area, double dwDz,
//                                        double maxZw)
// 
//////////////////////////////////////////////////////////////////////

double terrainMaterial::computeSinkage(double &force, double width, 
				       double area, double dwdz,
				       double maxZw,
				       int assumeCohesionless) {

  // p = c*Nc + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng

  if (assumeCohesionless < 0) assumeCohesionless = cohesionlessSinkage;

  double cNc2 = assumeCohesionless ? 0 : cNc;
  double force2 = force > 0 ? force : 0;

  /*
  logPrintf("force: %.3f  width: %.3f   area: %.3f  dwdz: %.3f  maxZw: %.3f\n",
	    force, width, area, dwdz, maxZw);
  */

  double zw = (force2/area - cNc2 - 0.5*width*gamma*Ng)/
    (gamma * (Nq + 0.25*dwdz*Ng));

  /*
  double pmax = cNc2 + 0.5*width*gamma*Ng;
  logPrintf("pmax0: %.3f  pwheel: %.3f\n", pmax, force/area);

  pmax = cNc2 + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng;
  logPrintf("zw: %.3f --> pmax = %.3f\n", zw, pmax);
  */

  if (zw < 0) zw = 0;
  else if (zw > maxZw) {
    zw = maxZw;
    if (force > 0) {
      force = area*(cNc2 + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng);
    }
    //logPrintf("-->force: %.3f\n", force);
  }

  return zw;
}

double terrainMaterial::computeMaximumTraction(double area, double force) {
  if (force < 0) return 0;
  return cohesion*area + force*tanPhi;
}
