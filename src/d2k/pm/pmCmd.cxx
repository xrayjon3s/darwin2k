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
//   $Id: pmCmd.cxx,v 1.4 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: pmCmd.cxx,v $
//   Revision 1.4  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <ptrList.h>
#include <pdb.h>
#include <messages.h>
#include <rtc.h>

#define PM_COMMANDER "PM Commander"

static char *serverName;
static pmCmdMsg cmdMsg;

int commEstablished = 0;

int sendMsg(void) {
  if (RTC_IS_OK(rtcSendMessage(PM_NAME, PM_CMD_MSG_ID, &cmdMsg))) {
    logPrintf("sent command\n");
    return 1;
  } 
  
  logError("sendMsg");
  logPrintf("  failed to send command message\n");
  return 0;
}


int initComm(void) {
  int i;
  logPrintf("opening communications\n");
  
  RTC_MESSAGE_TYPE msgs[] = {
    {EVAL_READY_MSG_NAME, EVAL_READY_MSG_FMT,
       EVAL_READY_MSG_ID, RTC_QUEUE},
      {CFG_MSG_NAME, CFG_MSG_FMT, CFG_MSG_ID,
	 RTC_QUEUE},
	{EVAL_RESULT_MSG_NAME, EVAL_RESULT_MSG_FMT,
	   EVAL_RESULT_MSG_ID, RTC_QUEUE},
	  {EVAL_INIT_MSG_NAME, EVAL_INIT_MSG_FMT,
	     EVAL_INIT_MSG_ID, RTC_NO_QUEUE},
	    {EVAL_STARTUP_MSG_NAME, EVAL_STARTUP_MSG_FMT,
	       EVAL_STARTUP_MSG_ID, RTC_QUEUE},
	      {METRIC_SPEC_MSG_NAME, METRIC_SPEC_MSG_FMT,
		 METRIC_SPEC_MSG_ID, RTC_NO_QUEUE},
		{EVAL_KILL_MSG_NAME, EVAL_KILL_MSG_FMT,
		   EVAL_KILL_MSG_ID, RTC_NO_QUEUE},
		  {PM_CMD_MSG_NAME, PM_CMD_MSG_FMT,
		     PM_CMD_MSG_ID, RTC_QUEUE}
  };

  logPrintf("Opening communications.\n");

  serverName = getenv("RTCHOST");
  if (!serverName) serverName = "localhost";

  logPrintf("RTCserver: %s\n", serverName);

#if (RTC_MINOR_VERSION <= 5)
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, 
					     PM_COMMANDER, 1, 0))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#else
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, 
					     PM_COMMANDER, 1, 0, 60))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#endif
  rtcRegisterMessages(8, msgs);

  logPrintf("Connecting to PM\n");
  for (i = 0; i < 10 && RTC_IS_NOT_OK(rtcConnect(PM_NAME, 5.0)); i++) {
    rtcIdle(0.1);
    logPrintf("waiting...\n");
  }

  if (RTC_IS_NOT_OK(rtcConnectionAlive(PM_NAME))) {
    logError("initComm");
    logPrintf("Couldn't connect to PM.\n");
    return 0;
  }

  commEstablished = 1;
  return 1;
}

void usage(void) {
  fprintf(stderr, "usage: pmCmd exit\n");
  fprintf(stderr, " or    pmCmd next\n");
  fprintf(stderr, " or    pmCmd save\n");
  fprintf(stderr, " or    pmCmd set <variable-name> <value>");
  fprintf(stderr, " or    pmCmd decimate feasible\n");
  fprintf(stderr, " or    pmCmd decimate optimal\n");
  fprintf(stderr, " or    pmCmd decimate <newSize>\n");
  exit(-1);
}

int main(int argc, char *argv[]) {
  if (argc < 2 || argc > 4) {
    usage();
  }

  if (!initComm()) {
    exit(-1);
  }

  int goodCmd = 0;

  cmdMsg.str[0] = 0;
  cmdMsg.ival = 0;
  cmdMsg.dval = 0;
  cmdMsg.cmd = pmCmdMsg::EMPTY;

  if (!strcmp(argv[1], "exit") && argc == 2) {
    goodCmd = 1;
    cmdMsg.cmd = pmCmdMsg::EXIT;
  } else if (!strcmp(argv[1], "next") && argc == 2) {
    goodCmd = 1;
    cmdMsg.cmd = pmCmdMsg::NEXT_GROUP;
  } else if (!strcmp(argv[1], "set") && argc == 4) {
    cmdMsg.cmd = pmCmdMsg::SET_VAR;
    goodCmd = 1;
    strncpy(cmdMsg.str, argv[2], 100);
    cmdMsg.dval = atof(argv[3]);
    cmdMsg.ival = atoi(argv[3]);
  } else if (!strcmp(argv[1], "save") && argc == 2) {
    cmdMsg.cmd = pmCmdMsg::WRITE_SETS;
    goodCmd = 1;
  } else if (!strcmp(argv[1], "decimate") && argc == 3) {
    cmdMsg.cmd = pmCmdMsg::DECIMATE;
    if (!strcmp(argv[2], "feasible")) {
      goodCmd = 1;
      cmdMsg.ival = 0;
    } else if (!strcmp(argv[2], "optimal")) {
      goodCmd = 1;
      cmdMsg.ival = -1;
    } else {
      cmdMsg.ival = atoi(argv[2]);
      if (cmdMsg.ival > 0) {
	goodCmd = 1;
      } else {
	logPrintf("bad newSize: %d (must be > 0)\n", cmdMsg.ival);
      }
    }
  } else if (!strcmp(argv[1], "test") && argc == 2) {
    goodCmd = 1;
    cmdMsg.cmd = pmCmdMsg::EMPTY;
  }

  if (!goodCmd) usage();
  sendMsg();

  return 1;
}
