//////////////////////////////////////////////////////////////////////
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
//////////////////////////////////////////////////////////////////////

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

#include <globals.h>

#endif /* INCsystemIncs_h */

