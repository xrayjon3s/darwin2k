#include <evlocal.h>
#pragma hdrstop

#include <rtc.h>
#include <unistd.h>
#include <synDB.h>
#include <evcomm.h>


extern int initializeEvalDB(void);

char moduleName[100];
int useDisplay = 0;

void main(int argc, char *argv[]) {
  char hostName[100];

  initializeDB(initializeEvalDB);

  nice(40);
  if (gethostname(hostName, 100) == 0) {
    char *end = strchr(hostName, '.');  
    if (end) *end = 0;
    sprintf(moduleName, "eval-%s-%d", hostName, getpid());
  } else {
    sprintf(moduleName, "eval-%x-%d", gethostid(), getpid());
  }

  evaluator *ev = initComm(moduleName);
  
  if (!ev) {
    logPrintf("Failed to initialize evaluator.  Exiting.\n");
    exit(-1);
  }
  while (!receiveKillMessage()) {
    if (sendReadyMessage(ev)) {
      ev->evaluateConfiguration();
      sendResultMessage(ev);
    }
  } 

  delete ev;
  rtcIdle(0.1);
  rtcCloseCommunications();
}







