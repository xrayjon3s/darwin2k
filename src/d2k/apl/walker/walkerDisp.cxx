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

#include <systemIncs.h>
#include <mechanism.h>
#include <mathClasses.h>
#include <geometry.h>
#include <paramParse.h>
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
    (panelSection *)ev.getEvComponentByClassName(panelSection);

  ev.initDisplay();
  new payloadDisplay(section, ibs);
  while (1) {
    ibs->updateDisplay();
  }
}
