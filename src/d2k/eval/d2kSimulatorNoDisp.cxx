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
//   $Id: d2kSimulatorNoDisp.cxx,v 1.1 2002/01/26 19:37:23 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimulatorNoDisp.cxx,v $
//   Revision 1.1  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#include <evaluator.h>
#pragma hdrstop

void d2kSimulator::initDisplay(void) {}
void d2kSimulator::initGUI(void) { }
void d2kSimulator::closeGUI(void) { }
int d2kSimulator::updateGUI(void) { return 0; }
void d2kSimulator::setPauseState(int paused) {}
int d2kSimulator::updateDisplay(void) { return 0; } 
int d2kSimulator::parseDisplayVariables(paramParser *p) { return 1; }
int d2kSimulator::usingDisplay(void) { return 0; }
void d2kSimulator::cleanupDisplay(void) { }

synDisplay *createSynDisplay(d2kSimulator *) { return 0; }
