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
//   $Id: log.h,v 1.7 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: log.h,v $
//   Revision 1.7  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.6  2002/02/05 14:47:07  underdog
//   (d2kDefaultLoggingOff): new function to override default Darwin2K
//   logging
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INClog_h
#define INClog_h

#include <stdio.h>

/**MAKEDOC++ */

/// the file pointer for the logging file
extern thread_local FILE *logFP;

/** error flag set by _logError and _logWarning.  See enum ddStatusValues
 * for values. */
extern thread_local int ddStatusFlag;

/** error flag values for ddStatusFlag. <ul>
 * <li> DD_ERROR = 0
 * <li> DD_WARNING = -1
 * <li> DD_OK = 1
 * </ul>
 */
enum ddStatusValues { DD_ERROR = 0, DD_WARNING = -1, DD_OK = 1 };

/// specifies whether a call to _logError should cause a core dump
void setBombOnError(int onOff);

/// specifies whether a call to _logWarning should cause a core dump
void setBombOnWarning(int onOff);

/// opens a log file for output and sets logFP to the resulting file pointer
int openLogFile(const char *filename);

/** opens a log file for the messages of the calling thread, which don't go to
 * the standard output any more. Each thread has its own log file. */
int openThreadLogFile(const char *filename);

/// closes the log file (if any) opened by openLogFile
void closeLogFile(void);

/// like printf, but prints to both logFP and stdout
void logPrintf(const char *fmt, ...);

/** sets a function that receives everything printed by logPrintf (and thus by
 * logError and logWarning) as well, e.g. to show it in a window; NULL for none
 */
void setLogHook(void (*hook)(const char *text));

/** logging function used by the logError() macro.  This sets
 * ddStatusFlag to DD_ERROR, and if setBombOnError() was last called with
 * a non-zero argument, writes to a NULL pointer to generate a core dump.
 * Users should use the logError() macro rather than calling this
 * function directly.  */
void _logError(const char *fmt, ...);

/** logging function used by the logWarning() macro.  This sets
 * ddStatusFlag to DD_WARNING (if it was not already DD_ERROR), and
 * if setBombOnWarning() was last called with
 * a non-zero argument, writes to a NULL pointer to generate a core dump.
 * Users should use the logWarning() macro rather than calling this
 * function directly.  */
void _logWarning(const char *fmt, ...);

/** Prints a message with the name of the supplied function, the
 * line in the source file, and the name of the source file.  The
 * normal idiom is something like this:
 * <pre>
 if (failed) {
   logError("myClass::myFunction");
   logPrintf("  something failed!\n");
   return 0;
 }
 </pre>
 * This will generate an error message that looks like this:
 <pre>


 ERROR: myClass::myFunction,
   line 203 in file /home/monkeyboy/src/badMonkey.c:
   something failed!

 </pre>
 */
#define logError(func) \
  _logError("ERROR: %s,\n  line %d in file %s:\n", func, __LINE__, __FILE__);
/** Prints a message with the name of the supplied function, the
 * line in the source file, and the name of the source file.  The
 * normal idiom is something like this:
 * <pre>
 if (failed) {
   logWarning("myClass::myFunction");
   logPrintf("  something almost failed!\n");
   return 0;
 }
 </pre>
 * This will generate an error message that looks like this:
 <pre>


 WARNING: myClass::myFunction,
   line 203 in file /home/monkeyboy/src/badMonkey.c:
   something almost failed!

 </pre>
 */
#define logWarning(func)                                               \
  _logWarning("WARNING: %s,\n  line %d in file %s:\n", func, __LINE__, \
              __FILE__);

void d2kDefaultLoggingOff(void);

#endif /* INClog_h */
