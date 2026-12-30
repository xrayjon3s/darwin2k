// Stand-ins for what the programs provide: the connection to the evaluators,
// in pmeval.cxx or pmcomm.cxx.
#define D2K_INTERNAL
#include <pm.h>

int cfgsSent, resultsRecvd, numEvaluators;

void initComm(void) {}
void pmMessageIdle(double) {}
int handleMessages(pmObject *) { return 0; }
void setActiveMetrics(char *, int) {}
void sendCfg(configuration *, const char *) {}
void sendKillMessage(void) {}
void handleNewConnections(pmObject *) {}
void handleReadyMessages(pmObject *) {}
int handleResultMessages(pmObject *) { return 0; }
void resetTimer(void) {}
