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
//   $Id: displayPayload.cxx,v 1.7 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: displayPayload.cxx,v $
//   Revision 1.7  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <time.h>
#include <globals.h>
#include <configuration.h>
#include <synDB.h>
#include <parseCfg.h>
#include <path.h>
#include <visPath.h>
#include <sriController.h>
#include <matrixAux.h>
#include <payload.h>
#include <synIvDisp.h>
#include <evaluator.h>
#include <pathEvaluator.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>

int initializeUserEvalDB(void) { return 1; }

int main(int argc, char *argv[]) {
  evaluator *ev;
  payload *p;

  initializeDB(initializeEvalDB);
  if (argc > 1) {
    ev = evaluator::createEvaluatorFromFile(argv[1]);
    if (ev) {
      if (!ev->initializeAll(argv[1])) {
        printf("ev->initializeAll failed.\n");
        exit(-1);
      }
    } else {
      printf("couldn't create evaluator from pfile %s\n", argv[1]);
      exit(-1);
    }
  }

  if (argc == 2) {
    p = getEvComponentByType(ev, payload, 1);
    if (!p) {
      printf("no payloads.\n");
      exit(-1);
    }
  } else if (argc == 3) {
    p = (payload *)ev->getEvComponentByLabel(argv[2]);
    if (!p) {
      printf("no payload named %s\n", argv[2]);
      exit(-1);
    }
  } else {
    printf("usage: %s eval-pfile <payload label>\n", argv[0]);
    exit(-1);
  }
  synIvDisplay *synDisp = new synIvDisplay;
  new payloadDisplay(p, synDisp);

  synDisp->drawScene();
  synDisp->viewer->viewAll();
  synDisp->drawScene();

  SoXt::mainLoop();

  return 1;
}
