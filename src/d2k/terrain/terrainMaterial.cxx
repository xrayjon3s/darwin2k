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

  retval &= p->GET_ENUM(materialType);
  retval &= p->GET_DOUBLE(grainSize);
  retval &= p->GET_DOUBLE(bulkDensity);
  retval &= p->GET_DOUBLE(cohesion);
  retval &= p->GET_DOUBLE(internalFriction);
  retval &= p->GET_DOUBLE(gravity);

  internalFriction *= M_PI/180.0;
  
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
}

//////////////////////////////////////////////////////////////////////
// 
// double terrainMaterial::computeSinkage(double force, double width, 
//                                        double area)
// 
//////////////////////////////////////////////////////////////////////

double terrainMaterial::computeSinkage(double &force, double width, 
				       double area, double maxZw) {
  // p = c*Nc + (gamma*zw)*Nq + 0.5*width*gamma*Ng

  double temp = cNc + 0.5*width*gamma*Ng;

  double zw = (force/area - temp)/(gamma*Nq);
  if (zw < 0) zw = 0;
  else if (zw > maxZw) {
    zw = maxZw;
    force = area*(temp + gamma*zw*Nq);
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
				       double maxZw) {
  // p = c*Nc + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng

  /*
  logPrintf("force: %.3f  width: %.3f   area: %.3f  dwdz: %.3f  maxZw: %.3f\n",
	    force, width, area, dwdz, maxZw);
  */

  double zw = (force/area - cNc - 0.5*width*gamma*Ng)/
    (gamma * (Nq + 0.25*dwdz*Ng));

  /*
  double pmax = cNc + 0.5*width*gamma*Ng;
  logPrintf("pmax0: %.3f  pwheel: %.3f\n", pmax, force/area);

  pmax = cNc + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng;
  logPrintf("zw: %.3f --> pmax = %.3f\n", zw, pmax);
  */

  if (zw < 0) zw = 0;
  else if (zw > maxZw) {
    zw = maxZw;
    force = area*(cNc + (gamma*zw)*Nq + 0.5*(width + 0.5*dwdz*zw)*gamma*Ng);
    //logPrintf("-->force: %.3f\n", force);
  }

  return zw;
}


