#include <systemIncs.h>
#include <mathClasses.h>
#include <configuration.h>
#include <templateModules.h>

int initializeUserPMDB(void) {
  ADD_DB_TYPE(module, templateBase, NULL);
  return 1;
}
