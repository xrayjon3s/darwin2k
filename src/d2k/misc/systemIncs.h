#ifndef INCsystemIncs_h
#define INCsystemIncs_h

/* SGI-specific headers */
#ifdef SGI
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <strings.h>
#include <bstring.h>
#endif

/* LINUX-specific headers */
#ifdef LINUX
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#define GET_TIME_OF_DAY_TWO_ARGS
#endif

/* d2k headers and #defines - all platforms */
#include <log.h>

#define RAD2DEG (180.0/M_PI)
#define DEG2RAD (M_PI/180.0)

#define sq(x) ((x)*(x))

#ifndef HUGE_VAL 
#define HUGE_VAL (1.0/0.0)
#endif

inline const char *copyString(const char *oldString) {
  if (!oldString) return NULL;
  char *newString = new char[strlen(oldString)+1];
  strcpy(newString, oldString);
  return newString;
}

#endif /* INCsystemIncs_h */

