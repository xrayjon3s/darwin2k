#include <ctrlLocal.h>
#pragma hdrstop

DEFINE_CLASS_ID(controller);

controller::controller(void) {
  cfg = NULL;

  _maxDt = 0.06;
}

controller::~controller(void) {
  cfg = NULL;
}

int controller::init(configuration *Cfg) {
  cfg = Cfg;
  
  accCmd.resize(cfg->acc->size());
  Tcmd.resize(cfg->acc->size());

  accCmd = 0;
  Tcmd = 0;

  return 1;
}

int controller::readParams(paramParser *parser) {
  parser->QGET_INT(verboseLevel);
  if (!parser->getDouble("maxDt", _maxDt) && verboseLevel >= SO_WARNINGS) {
    logWarning("controller::readParams");
    logPrintf("  no maxDt supplied; using default of %g\n", _maxDt);
  }
  return 1;
}

