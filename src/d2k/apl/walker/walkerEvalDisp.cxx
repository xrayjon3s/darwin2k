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
//   $Id: walkerEvalDisp.cxx,v 1.7 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: walkerEvalDisp.cxx,v $
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <d2kComponent.h>
#include <paramParser.h>
#include <configuration.h>
#include <metrics.h>
#include <path.h>
#include <walkerEval.h>
#include <walkerComponents.h>
#include <synDB.h>
#include <path.h>
#include <dynoSolver.h>
#include <collision.h>
#include <ffController.h>
#include <matrixAux.h>
#include <time.h>
#include <bases.h>
#include <synIvDisp.h>


void walkerEvaluator::initDisplay(void) {
  int i;
  IvBodySystem *ibs = (IvBodySystem *)bs;
  /*
  for (i = 0; i < d2kComponents.n; i++) {
    d2kComponent *c = getComponent(i);
    if (IS_OF_TYPE(c, panelSection, 1)) {
      new payloadDisplay((payload *)c, ibs);
    }
  }
  */
  pathEvaluator::initDisplay();
}
