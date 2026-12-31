#define D2K_INTERNAL
#include <globals.h>
#include "skyModules.h"
#include <synDB.h>

int initializeUserskyPMDB(void) {
  printf("Adding sky types.\n");
  fflush(stdout);
  addSkyModules();
  return 1;
}

MAKE_C_DB_COVER(skyPM);
