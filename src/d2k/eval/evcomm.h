#ifndef INCevalComm_h
#define INCevalComm_h

class evaluator;
#include <messages.h>

int sendReadyMessage(evaluator *ev);
void sendResultMessage(evaluator *ev);
int receiveKillMessage(void);
evaluator *initComm(char *moduleName);

#endif /* INCevalComm_h */
