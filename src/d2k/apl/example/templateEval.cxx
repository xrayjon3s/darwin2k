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
//   $Id: templateEval.cxx,v 1.6 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: templateEval.cxx,v $
//   Revision 1.6  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <mathClasses.h>
#include <configuration.h>
#include <evaluator.h>
#include <d2kComponent.h>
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
  theSimParser.pushContext("templateEvaluator");

  //
  // insert code for reading parameters here. set retval to 0 if
  // any fatal errors occur (i.e. not being able to read a 
  // required parameter). examples:
  //
  // double dvar;
  // retval &= theSimParser.GET_DOUBLE(dvar);
  //   or
  // retval &= theSimParser.getDouble("dvar", dvar);
  //
  //
  // int ivar;
  // retval &= theSimParser.GET_INT(ivar);
  //   or
  // retval &= theSimParser.getInt("ivar", ivar);
  //
  // note that if the variable in the p-file has the same name
  // as the variable whose value is being read, you can use the
  // GET_<type> macro.
  //
  // also note that if you have a default value for a variable,
  // you can do something like this:
  //
  // int ivar = 1;
  // theSimParser.QGET_INT(ivar);
  //   or
  // theSimParser.getInt("iver", ivar, 1);
  //
  // this will cause theSimParser to be quiet (i.e. not report errors)
  // when reading ivar.  
  //

  theSimParser.popContext();
  return retval;
}

int templateEvaluator::postComponentCreationHook(void) {
  //
  // code that should be executed after simInit() has been called 
  // for all d2kComponents goes here.  
  //
  return 1;
}

int templateEvaluator::init(ptrList *Cfgs) {
  int retval = evaluator::init(Cfgs);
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
  // add evaluators, d2kComponents, modules, and other types to database
  ADD_DB_TYPE(evaluator, templateEvaluator, NULL);
  ADD_DB_TYPE(d2kComponent, templateEvComponent, NULL);
  ADD_DB_TYPE(module, templateBase, NULL);
  return 1;
}
