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
#include <vector>
#include <log.h>

static thread_local int bombOnError = 0;
static thread_local int bombOnWarning = 0;
static thread_local int logFileSet = 0;
static thread_local bool logToStdout = true;
static thread_local void (*logHook)(const char *text) = NULL;

thread_local FILE *logFP = stdout;
thread_local int ddStatusFlag = DD_OK;

void setBombOnError(int flag) { bombOnError = flag; }

void setBombOnWarning(int flag) { bombOnWarning = flag; }

int openThreadLogFile(const char *filename) {
  logToStdout = false;
  return openLogFile(filename);
}

int openLogFile(const char *filename) {
  logFP = fopen(filename, "w");
  if (!logFP) {
    printf("Couldn't open log file %s\n", filename);
    logFP = stdout;
    logToStdout = true;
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

void setLogHook(void (*hook)(const char *text)) { logHook = hook; }

// Prints to stdout and, if one is open, to the log file.
static void vlogPrintf(const char *fmt, va_list args) {
  if (logFileSet && logFP) {
    va_list fileArgs;
    va_copy(fileArgs, args);
    vfprintf(logFP, fmt, fileArgs);
    va_end(fileArgs);
    fflush(logFP);
  }
  if (logHook) {
    va_list hookArgs;
    va_copy(hookArgs, args);
    int length = vsnprintf(NULL, 0, fmt, hookArgs);
    va_end(hookArgs);
    if (length >= 0) {
      std::vector<char> text(length + 1);
      va_copy(hookArgs, args);
      vsnprintf(text.data(), text.size(), fmt, hookArgs);
      va_end(hookArgs);
      logHook(text.data());
    }
  }
  if (logToStdout) vprintf(fmt, args);
}

void logPrintf(const char *fmt, ...) {
  va_list args;

  va_start(args, fmt);
  vlogPrintf(fmt, args);
  va_end(args);
}

void _logError(const char *fmt, ...) {
  va_list args;

  ddStatusFlag = DD_ERROR;

  logPrintf("\n****************************************\n");
  va_start(args, fmt);
  vlogPrintf(fmt, args);
  va_end(args);
  logPrintf("****************************************\n\n");
  if (bombOnError) {
    fflush(stdout);
    abort();
  }
}

void _logWarning(const char *fmt, ...) {
  va_list args;

  if (ddStatusFlag == DD_OK) ddStatusFlag = DD_WARNING;

  logPrintf("\n----------------------------------------\n");
  va_start(args, fmt);
  vlogPrintf(fmt, args);
  va_end(args);
  if (bombOnWarning) {
    fflush(stdout);
    abort();
  }
}
