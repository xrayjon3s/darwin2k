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

#ifndef INClog_h
#define INClog_h

extern FILE *logFP;
extern int ddStatusFlag;

enum ddStatusValues { DD_ERROR = 0, DD_WARNING = -1, DD_OK = 1 } ;

void setBombOnError(int onOff);
void setBombOnWarning(int onOff);
int openLogFile(const char *filename);
void closeLogFile(void);
void logPrintf(const char *fmt, ...);
void _logError(const char *fmt, ...);
void _logWarning(const char *fmt, ...);

#define logError(func) _logError("ERROR: %s,\n  line %d in file %s:\n",\
                            func, __LINE__, __FILE__);
#define logWarning(func) _logWarning("WARNING: %s,\n  line %d in file %s:\n", \
				   func, __LINE__, __FILE__);

#endif /* INClog_h */
