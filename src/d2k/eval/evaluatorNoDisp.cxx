#include <evlocal.h>
#pragma hdrstop

void evaluator::initDisplay(void) {}
void evaluator::initGUI(void) { }
void evaluator::closeGUI(void) { }
int evaluator::updateGUI(void) { return 0; }
void evaluator::setPauseState(int paused) {}
int evaluator::updateDisplay(void) { return 0; } 
int evaluator::parseDisplayVariables(paramParser *p) { return 1; }
int evaluator::usingDisplay(void) { return 0; }
void evaluator::cleanupDisplay(void) { }

synDisplay *createSynDisplay(evaluator *) { return 0; }
