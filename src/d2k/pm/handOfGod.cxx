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
//   $Id: handOfGod.cxx,v 1.6 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: handOfGod.cxx,v $
//   Revision 1.6  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <ptrList.h>
#include <pdb.h>
#include <messages.h>
#include <synDB.h>
#include <rtc.h>
#include <parseCfg.h>
#include <dynamicLibs.h>
#include <paramParser.h>

#define GOD "The Hand of GOD"

static char *serverName;
static cfgMsgData cfgMsg;

int cfgsSent = 0;
int resultsRecvd = 0;
int commEstablished = 0;

void sendCfg(configuration *cfg) {
  storeCfg(cfg, cfgMsg.str);
  
  cfgMsg.id = cfg->id;
  cfgMsg.numModules = cfg->numPrototypes();

  if (RTC_IS_OK(rtcSendMessage(PM_NAME, CFG_MSG_ID, &cfgMsg))) {
    logPrintf("sent cfg\n");
  } else {
    logError("sendCfg");
    logPrintf("  failed to send configuration\n");
  }
}


void initComm(void) {
  int i;
  logPrintf("opening communications\n");
  
  RTC_MESSAGE_TYPE msgs[] = {{EVAL_READY_MSG_NAME, EVAL_READY_MSG_FMT,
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
			      EVAL_KILL_MSG_ID, RTC_NO_QUEUE}
  };
		
  logPrintf("Opening communications.\n");

  serverName = getenv("RTCHOST");
  if (!serverName) serverName = "localhost";

  logPrintf("RTCserver: %s\n", serverName);

#if (RTC_MINOR_VERSION <= 5)
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, GOD, 1, 0))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#else
  while (RTC_IS_NOT_OK(rtcOpenCommunications(serverName, GOD, 1, 0, 60))) {
    logPrintf("Waiting for RTC server...\n");
    fflush(stdout);
  }
#endif
  rtcRegisterMessages(7, msgs);

  logPrintf("Connecting to PM\n");
  for (i = 0; i < 10 && RTC_IS_NOT_OK(rtcConnect(PM_NAME, 5.0)); i++) {
    rtcIdle(0.1);
    logPrintf("waiting...\n");
  }

  if (RTC_IS_NOT_OK(rtcConnectionAlive(PM_NAME))) {
    logError("initComm");
    logPrintf("Couldn't connect to PM.\n");
    exit(-1);
  }

  commEstablished = 1;
}


int main(int argc, char *argv[]) {
  int numTaskParams;
  const char *componentDBFilename;
  componentDB *compDB = NULL;
  paramParser parser;

  if (argc != 2 && argc != 3) {
    fprintf(stderr, "usage: handOfGod next\n");
    fprintf(stderr, "usage: handOfGod stats\n");
    fprintf(stderr, "usage: handOfGod files\n");
    fprintf(stderr, " or    handOfGod <pm-file> <cfg-file>\n");
    exit(-1);
  }

  initializeDB(NULL);

  if (argc == 2) {
    logError("commands not implemented");
    exit(-1);
    initComm();
    //sendCommand(argv[1]);
    //exit(0);
  }

  const char *pmFile = argv[1];
  const char *cfgFile = argv[2];

  //
  // parse .p file
  //
  if (!d2kParseFile(&parser, pmFile)) {
    logError("readFiles");
    logPrintf("  couldn't parse file %s\n", pmFile);
    return 0;
  }
  if (!loadDynamicLibs(&parser, INITIALIZE_PM_TYPES)) {
    logWarning("readFiles");
    logPrintf("  Couldn't load dynamic libraries\n");
    logPrintf("  (This may be OK, but any unknown classes\n");
    logPrintf("  that may occur later are probably caused\n");
    logPrintf("  by this.)\n");
  }

  parser.pushContext("populationManager");

  if (!parser.GET_INT(numTaskParams)) {
    logError("main");
    logPrintf("  couldn't read numTaskParams from %s\n", pmFile);
    exit(-1);
  }

  if (parser.GET_STRING(componentDBFilename)) {
    if (!(compDB = parseComponentFile(componentDBFilename))) {
      logError("main");
      logPrintf("  couldn't parse componentDB file %s\n", componentDBFilename);
      exit(-1);
    } 
  }

  FILE *fp;
  configuration *cfg;

  if (!(fp = fopen(cfgFile, "r"))) {
    logError("main");
    logPrintf("  couldn't open cfg file %s\n", cfgFile);
    exit(-1);
  }

  while (1) {
    if (!(cfg = readConfigurationFile(fp, compDB))) {
      logError("main");
      logPrintf("  couldn't parse cfg file %s\n", cfgFile);
      exit(-1);
    }
    if (numTaskParams > 0 &&
	!(cfg->taskParams = readParameterList(fp, numTaskParams))) {
      logError("main");
      logPrintf("  couldn't read task parameters for configuration\n");
      exit(-1);
    }
    logPrintf("read cfg:\n");
    writeCfg(cfg, stdout);
    if (!commEstablished) initComm();
    sendCfg(cfg);
  }

  return 1;
}
