#include <systemIncs.h>
#include <ffModules.h>
#include <synDB.h>
#include <geometry.h>
#include <components.h>

int initializeUserEvalDB(void) {
  printf("Adding free-flyer types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, ffBase, NULL);
  ADD_DB_TYPE(module, MEETool, NULL);
  return 1;
} 
