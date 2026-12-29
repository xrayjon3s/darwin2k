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
//   $Id: evmain.cxx,v 1.9 2002/07/26 14:01:41 xrayjones Exp $
//
// Change history:
//   $Log: evmain.cxx,v $
//   Revision 1.9  2002/07/26 14:01:41  xrayjones
//   bug fix
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>
#include <evaluator.h>
#pragma hdrstop

#include <rtc.h>
#include <unistd.h>
#include <synDB.h>
#include <evcomm.h>

extern int initializeEvalDB(void);

char moduleName[100];
int useDisplay = 0;

int main(int argc, char *argv[]) {
  char hostName[100];
  double start, end, elapsed;
  double evalStart, evalEnd;
  int numEvals = 0;

  initializeDB(initializeEvalDB);

  nice(40);
  if (gethostname(hostName, 100) == 0) {
    char *end = strchr(hostName, '.');
    if (end) *end = 0;
    sprintf(moduleName, "eval-%s-%d", hostName, getpid());
  } else {
    sprintf(moduleName, "eval-%u-%d", gethostid(), getpid());
  }

  evaluator *ev = initComm(moduleName);

  if (!ev) {
    logPrintf("Failed to initialize evaluator.  Exiting.\n");
    exit(-1);
  }
  evalStart = getSecs();
  while (!receiveKillMessage()) {
    if (sendReadyMessage(ev)) {
      ddStatusFlag = DD_OK;
      start = getSecs();
      ev->resetTimer();
      ev->evaluateConfiguration();
      end = getSecs();
      numEvals++;
      logPrintf("[%d] evaluation time: %.3fs\n", numEvals, end - start);
      elapsed += end - start;
      logPrintf("average time per eval: %.3fs\n", elapsed / numEvals);
      logPrintf("duty cycle: %.1fs / %.1fs = %.3f%\n", elapsed, end - evalStart,
                elapsed / (end - evalStart));

      sendResultMessage(ev);
    }
  }

  delete ev;
  rtcIdle(0.1);
  rtcCloseCommunications();

  return 0;
}
