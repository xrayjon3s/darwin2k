#define D2K_INTERNAL
#include <systemIncs.h>
#include <dyno.h>
#include <configuration.h>
#include <cfgComponent.h>
#include <dynoConstraint.h>
#include <sensors.h>

//////////////////////////////////////////////////////////////////////
//
// inclinometer class
//
//////////////////////////////////////////////////////////////////////
void inclinometer::setVectors(const triple &axis1, const triple &axis2,
			      const triple &Down) {
  v1 = normalize(axis1 ^ Down);
  v2 = normalize(axis2 ^ Down);
  down = normalize(Down);
}

int inclinometer::update(int &violated) {
  violated = 0;

  if (active && !l) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("inclinometer::update");
      logPrintf("  link l is NULL; deactivating\n");
    }
    active = 0;
    return 1;
  }

  v1world = l->Tdir(v1);
  v2world = l->Tdir(v2);
  downWorld = l->Tdir(down);
  
  theta1 = -atan2(gravity*v1, gravity*down);
  theta2 = -atan2(gravity*v2, gravity*down);

  return 1;
}


//////////////////////////////////////////////////////////////////////
//
// tetherAngleSensor class
//
//////////////////////////////////////////////////////////////////////
void tetherAngleSensor::setVectors(const triple &aa1, const triple &aa2,
				   const triple &la1, const triple &la2) {
  anchorAxis1 = normalize(aa1);
  anchorAxis2 = normalize(aa2);
  linkAxis1 = normalize(la1);
  linkAxis2 = normalize(la2);

  anchorZ = normalize(anchorAxis1 ^ anchorAxis2);
  linkZ = normalize(linkAxis1 ^ linkAxis2);
}

int tetherAngleSensor::update(int &violated) {
  violated = 0;

  if (active && !tc) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("tetherAngleSensor::update");
      logPrintf("  tetherConstraint tc is NULL; deactivating\n");
    }
    active = 0;
    return 1;
  }

  linkWorldAxis1 = tc->l->Tdir(linkAxis1);
  linkWorldAxis2 = tc->l->Tdir(linkAxis2);
  linkWorldZ = tc->l->Tdir(linkZ);

  double lz = tc->v*linkWorldZ;

  thetaLink1 = atan2(tc->v*linkWorldAxis2, lz);
  thetaLink2 = -atan2(tc->v*linkWorldAxis1, lz);

  lz = tc->v*anchorZ;

  thetaAnchor1 = atan2(tc->v*anchorAxis2, lz);
  thetaAnchor2 = -atan2(tc->v*anchorAxis1, lz);

  return 1;
}



