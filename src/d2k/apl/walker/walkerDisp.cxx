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
//   $Id: walkerDisp.cxx,v 1.7 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: walkerDisp.cxx,v $
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <dyno.h>
#include <mathClasses.h>
#include <dynoGeometry.h>
#include <paramParser.h>
#include <synIvDisp.h>
#include <walkerComponents.h>
#include <walkerEval.h>
#include <synDB.h>

int main(int argc, char *argv[]) {
  walkerEvaluator ev;

  initializeDB(initializeEvalDB);

  if (!ev.initializeAll(argv[1])) {
    printf("initializeAll(%s) failed.\n", argv[1]);
    exit(-1);
  }
  ev.bs = ev.createBodySystem();
  IvBodySystem *ibs = (IvBodySystem *)(ev.bs);
  panelSection *section = 
    (panelSection *)ev.getComponentByType(panelSection);

  ev.initDisplay();
  new payloadDisplay(section, ibs);
  while (1) {
    ibs->updateDisplay();
  }
}
