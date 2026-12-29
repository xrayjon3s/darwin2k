#define D2K_INTERNAL
#include <globals.h>
#include <dynoUser.h>
#include <darwin2k.h>
#include <sensors.h>

DEFINE_CLASS_ID(sensor);
DEFINE_CLASS_ID(inclinometer);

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

  theta1 = -atan2(gravity * v1world, gravity * downWorld);
  theta2 = -atan2(gravity * v2world, gravity * downWorld);

  return 1;
}
