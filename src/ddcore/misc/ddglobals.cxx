#define D2K_INTERNAL
#include <systemIncs.h>
#include <paramParser.h>
#include <synObject.h>
#include <time.h>

// from synObject stuff
DEFINE_CLASS_ID(synObject);  
int nextClassID;

static int timeInitialized = 0;
time_t time0;

// matrix stuff 
int ludVerboseLevel = SO_WARNINGS;
int svdVerboseLevel = SO_ERRORS;
int nullspaceVerboseLevel = SO_ERRORS;
int svdTryOrder = 0;

int parseDDGlobals(paramParser *p) {
  int bombOnError = 0;
  int bombOnWarning = 0;

  if (p->QGET_INT(bombOnError)) {
    setBombOnError(bombOnError);
  }
  if (p->QGET_INT(bombOnWarning)) {
    setBombOnWarning(bombOnWarning);
  }

  p->QGET_INT(nullspaceVerboseLevel);
  p->QGET_INT(ludVerboseLevel);
  p->QGET_INT(svdVerboseLevel);
  if (p->QGET_INT(svdTryOrder)) {
    logPrintf("svdTryOrder = %d\n", svdTryOrder);
  }

  return 1;
}

double getSecs(void) {
  if (!timeInitialized) {
    time0 = time(NULL);
    timeInitialized = 1;
  }
  time_t t = time(NULL);
  return difftime(t, time0);
}
