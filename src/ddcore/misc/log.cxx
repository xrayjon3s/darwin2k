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
// CVS ID:
//   $Id: log.cxx,v 1.5 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: log.cxx,v $
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>

#include <stdarg.h>
#include <log.h>

static int bombOnError = 0;
static int bombOnWarning = 0;
static int logFileSet = 0;

FILE *logFP = stdout;
int ddStatusFlag = DD_OK;

void setBombOnError(int flag) {
  bombOnError = flag;
}

void setBombOnWarning(int flag) {
  bombOnWarning = flag;
}

int openLogFile(const char *filename) {
  logFP = fopen(filename, "w");
  if (!logFP) {
    printf("Couldn't open log file %s\n", filename);
    logFP = stdout;
    return 0;
  }

  logFileSet = 1;

  return 1;
}

void closeLogFile(void) {
  if (logFP && logFileSet) {
    fclose(logFP);
    logFP = NULL;
  }
}

void logPrintf(const char *fmt, ...) {
  va_list args;

  va_start(args, fmt);
  vprintf(fmt, args);
  if (logFileSet && logFP) {
    vfprintf(logFP, fmt, args);
    fflush(logFP);
  }
}

void _logError(const char *fmt, ...) {
  va_list args;

  ddStatusFlag = DD_ERROR;

  va_start(args, fmt);
  printf("\n****************************************\n");
  vprintf(fmt, args);
  printf("****************************************\n\n");
  if (logFileSet && logFP) {
    fprintf(logFP, "\n****************************************\n");
    vfprintf(logFP, fmt, args);
    fprintf(logFP, "****************************************\n\n");
    fflush(logFP);
  }
  if (bombOnError) {
    fflush(stdout);
    *((long *)0) = 69;
  }
}

void _logWarning(const char *fmt, ...) {
  va_list args;

  if (ddStatusFlag == DD_OK) ddStatusFlag = DD_WARNING;

  va_start(args, fmt);
  printf("\n----------------------------------------\n");
  vprintf(fmt, args);
  if (logFileSet && logFP) {
    fprintf(logFP, "\n----------------------------------------\n");
    vfprintf(logFP, fmt, args);
    fflush(logFP);
  }
  if (bombOnWarning) {
    fflush(stdout);
    *((long *)0) = 69;
  }
}


