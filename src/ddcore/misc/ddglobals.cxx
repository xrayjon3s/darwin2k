#define D2K_INTERNAL
#include <systemIncs.h>
#include <paramParser.h>
#include <synObject.h>
#include <time.h>

// from synObject stuff
int nextClassID = 1;
DEFINE_CLASS_ID(synObject);

// matrix stuff
thread_local int ludVerboseLevel = SO_ERRORS;
thread_local int svdVerboseLevel = SO_ERRORS;
thread_local int nullspaceVerboseLevel = SO_ERRORS;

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

  return 1;
}

double getSecs(void) {
  static const time_t start = time(NULL);
  return difftime(time(NULL), start);
}
