//######################################################################
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
// 
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, 
// Boston, MA  02111-1307, USA.
//
//######################################################################

#ifndef INCsystemIncs_h
#define INCsystemIncs_h

/*MAKEDOC++ */

/// @name systemIncs.h - includes system-specific header files.

#ifdef HAVE_CONFIG_H
# include <config.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <strings.h>
#ifdef HAVE_STRING_H
# include <string.h>
#endif
#ifdef HAVE_BSTRING_H
# include <bstring.h>
#endif

/* ddcore headers and #defines - all platforms */
#ifdef D2K_INTERNAL
# include <log.h>
# include <ddglobals.h>
#else
# include <darwin2k/log.h>
# include <darwin2k/ddglobals.h>
#endif

/// Multiplier for converting radians to degrees
#define RAD2DEG (180.0/M_PI)

/// Multiplier for converting degrees to randians
#define DEG2RAD (M_PI/180.0)

/// Macro for squaring a number
#define sq(x) ((x)*(x))

#ifndef HUGE_VAL 
#define HUGE_VAL (1.0/0.0)
#endif

/// Allocates and copies oldString and returns it
inline char *copyString(const char *oldString) {
  if (!oldString) return NULL;
  char *newString = new char[strlen(oldString)+1];
  strcpy(newString, oldString);
  return newString;
}

/** returns the number of seconds of wall-clock time since the first call 
 * getSecs(). */
unsigned long getSecs(void);

/** The definitions for levels of program output.  Aside from SO_ERRORS
 * and SO_WARNINGS, these are mainly just conventions; However, in general
 * the higher you go, the more output you'll see.  Functions in dyno
 * will *always* print messages when errors are detected, regardless of
 * the verbose level.
 *<ul>
 *<li> SO_NONE = -1;     - print nothing
 *<li> SO_ERRORS = 0;      - only print errors
 *<li> SO_WARNINGS = 1;    - errors, warnings
 *<li> SO_INFO = 2;        - errors, warnings, occasional useful data
 *<li> SO_DEBUG = 3;       - full output; lots of data spewed (every sim step)
 *<li> SO_ULTRASPEW = 4;   - hope you have lots of free disk space
 *<li> SO_SUPER_ULTRA_MEGA_TURBO_SPEW = 5;  - just don't even go there
 *</ul>
 */
enum soVerboseLevels { 
  SO_NONE = -1,       // print nothing
  SO_ERRORS = 0,      // only print errors
  SO_WARNINGS = 1,    // errors, warnings
  SO_INFO = 2,        // errors, warnings, occasional useful data
  SO_DEBUG = 3,       // full output; lots of data spewed (every sim step)
  SO_ULTRASPEW = 4,    // hope you have lots of free disk space
  SO_SUPER_ULTRA_MEGA_TURBO_SPEW = 5  // just don't even go there
};

#endif /* INCsystemIncs_h */

