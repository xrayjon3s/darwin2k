#include <systemIncs.h>
#include <mathClasses.h>
#include <configuration.h>
#include <evaluator.h>
#include <evComponent.h>
#include <templateEvaluator.h>

// this macro is needed to support runtime typing
DEFINE_CLASS_ID(templateEvaluator);

templateEvaluator::templateEvaluator(void) {
}

templateEvaluator::~templateEvaluator(void) {
}

int templateEvaluator::readParams(const char *fname) {
  int retval = evaluator::readParams(fname);
  if (!retval) {
    logError("%s::readParams\n");
    logPrintf("  evaluator::readParams(%s) failed.\n", filename);
  }
  EVparser.pushContext("templateEvaluator");

  //
  // insert code for reading parameters here. set retval to 0 if
  // any fatal errors occur (i.e. not being able to read a 
  // required parameter). examples:
  //
  // double dvar;
  // retval &= EVparser.GET_DOUBLE(dvar);
  //   or
  // retval &= EVparser.getDouble("dvar", dvar);
  //
  //
  // int ivar;
  // retval &= EVparser.GET_INT(ivar);
  //   or
  // retval &= EVparser.getInt("ivar", ivar);
  //
  // note that if the variable in the p-file has the same name
  // as the variable whose value is being read, you can use the
  // GET_<type> macro.
  //
  // also note that if you have a default value for a variable,
  // you can do something like this:
  //
  // int ivar = 1;
  // EVparser.QGET_INT(ivar);
  //   or
  // EVparser.getInt("iver", ivar, 1);
  //
  // this will cause EVparser to be quiet (i.e. not report errors)
  // when reading ivar.  
  //

  EVparser.popContext();
  return retval;
}

int templateEvaluator::postComponentInit(void) {
  //
  // code that should be executed after evInit() has been called 
  // for all evComponents goes here.  
  //
  return 1;
}

int templateEvaluator::init(configuration *Cfg) {
  int retval = evaluator::init(Cfg);
  //
  // insert any code that does initialization based on cfg, such
  // as allocating memory
  //
  return retval;
}

int templateEvaluator::setVariables(const ptrList *taskParams) {
  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam = 
      (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;
    //
    // insert code here for reading the value of p and
    // assigning it to a variable based on varname.
    // 
    // example:
    // 
    // if (!strcmp(varname, "originPosX")) {
    //   origin(0) = p->val;
    // } else if (!strcmp(varname, "originPosY")) {
    //  ...
    // }
  }
  return 1;
}

int templateEvaluator::cleanup(void) {
  //
  // delete any memory allocated by init()	
  //
  return evaluator::cleanup();
}

int templateEvaluator::evaluateConfiguration(void) {
  //
  // insert code to evaluate cfg here
  //
  return 1;
}

int initializeUserEvalDB(void) {
  // add evaluators, evComponents, modules, and other types to database
  ADD_DB_TYPE(evaluator, templateEvaluator, NULL);
  ADD_DB_TYPE(evComponent, templateEvComponent, NULL);
  ADD_DB_TYPE(module, templateBase, NULL);
  return 1;
}
