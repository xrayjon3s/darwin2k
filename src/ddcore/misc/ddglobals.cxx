#define D2K_INTERNAL
#include <systemIncs.h>
#include <paramParser.h>
#include <synObject.h>

// from synObject stuff
DEFINE_CLASS_ID(synObject);  
int nextClassID;

// matrix stuff 
int ludVerboseLevel = SO_WARNINGS;
int svdVerboseLevel = SO_ERRORS;
int nullspaceVerboseLevel = SO_ERRORS;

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
