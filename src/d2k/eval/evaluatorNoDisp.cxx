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
//   $Id: evaluatorNoDisp.cxx,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: evaluatorNoDisp.cxx,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#include <evaluator.h>
#pragma hdrstop

void evaluator::initDisplay(void) {}
void evaluator::initGUI(void) { }
void evaluator::closeGUI(void) { }
int evaluator::updateGUI(void) { return 0; }
void evaluator::setPauseState(int paused) {}
int evaluator::updateDisplay(void) { return 0; } 
int evaluator::parseDisplayVariables(paramParser *p) { return 1; }
int evaluator::usingDisplay(void) { return 0; }
void evaluator::cleanupDisplay(void) { }

synDisplay *createSynDisplay(evaluator *) { return 0; }
