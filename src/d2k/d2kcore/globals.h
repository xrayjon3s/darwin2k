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
//   $Id: globals.h,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: globals.h,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// NOTE: see globals.txt for further info on these variables
//
//////////////////////////////////////////////////////////////////////

#ifndef INCglobals_h
#define INCglobals_h

#ifdef D2K_INTERNAL
#include <systemIncs.h>
#include <ddglobals.h>
#else
#include <darwin2k/systemIncs.h>
#include <darwin2k/ddglobals.h>
#endif

class paramParser;

int d2kParseFile(paramParser *p, const char *filename);

//////////////////////////////////////////////////////////////////////
//
// All of the variables in this file are system-wide globals.  They
// are parsed automatically by paramParser::parseFile().  To explicitly
// parse them, use parseGlobals() below.  (That's what paramParser::
// parseFile uses.)
//
//////////////////////////////////////////////////////////////////////

int parseGlobals(paramParser *p);

//////////////////////////////////////////////////////////////////////
//
// verbose-level flags - how much does a given chunk of code spew?
//   See synObject.h for authoritative definitions for verboseLevel
//   values.
//
//////////////////////////////////////////////////////////////////////

extern int gldispVerboseLevel;      // GL display
extern int synIvDispVerboseLevel;   // Inventor display
extern int dynamicVerboseLevel;     // dynamic equations
extern int cfgVerboseLevel;         // general configuration stuff
extern int moduleVerboseLevel;      // modules
extern int constraintVerboseLevel;  // constraints
extern int dsolveVerboseLevel;      // constraint solving using DONLP2
extern int componentVerboseLevel;   // components (motors, gearheads, etc)
extern int metricVerboseLevel;      // for metrics

//////////////////////////////////////////////////////////////////////
//
// debugging file i/o
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// display
//
//////////////////////////////////////////////////////////////////////

// the next three variables are handy for creating images showing
// how modules, parts, and links fit together, as they add extra
// distance between the indicated types of connections.  Values <= 0
// are not used.
extern double MECHpartConnectionDist;
extern double MECHmoduleConnectionDist;
extern double MECHjointConnectionDist;

// a flag indicating whether or not fl_initialize has been called.
extern int formsInitialized;

//////////////////////////////////////////////////////////////////////
//
// simulation stuff
//
//////////////////////////////////////////////////////////////////////
extern double simTime;                // global simulation time
extern int preventInitialPose;        // when 1, all joints start in middle
extern double jointGlobalVtol;        // velocity threshold for "not moving"
extern int addDynamicJointFriction;   // include dynamic joint friction?
extern int addStaticJointFriction;    // include static joint friction?
extern int useKinematicFriction;      // include friction in power & torque
                                      // calculations for kinematic sim?
extern int addJointLimitConstraints;  // add constraints for joint limits?
extern int useSVDforSRI;              // use SVD or inverse for SRI?

//////////////////////////////////////////////////////////////////////
//
// breakpoints - these will call a function and start spewing debugging
// output when the corresponding debug counter reaches the specified
// number.  A value < 0 disables a breakpoint.
//
//////////////////////////////////////////////////////////////////////
extern int constraintDebugCount;
extern int constraintBreakpoint;

//////////////////////////////////////////////////////////////////////
//
// stuff you probably shouldn't touch unless you know what you're
// doing (affects simulation engine)
//
//////////////////////////////////////////////////////////////////////

// constraints
extern int constraintUseCorrections;
extern int constraintApplyImpulses;
extern int constraintComputeForces;
extern int constraintUseIter;
extern int constraintUseDonlp2;

extern int dsolveVerboseLevel;
extern int dsolveUseCorrections;
extern int dsolveApplyImpulses;
extern int dsolveComputeForces;
extern int dsolveBreakpoint;
extern int dsolveDebugCount;

#endif /* INCglobals_h */
