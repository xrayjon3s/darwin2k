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
//   $Id: templateEvComponent.cxx,v 1.8 2002/01/25 23:27:10 xrayjones Exp $
//
// Change history:
//   $Log: templateEvComponent.cxx,v $
//   Revision 1.8  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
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
DEFINE_CLASS_ID(templateEvComponent);

int templateEvComponent::simInit(evaluator *ev) {
  int retval = d2kComponent::simInit(ev);
  //
  // insert code here that should be called once after all d2kComponents
  // have been created, and after parameters have been read.  for 
  // example, if this d2kComponent has to know about some other evComponent,
  // that code would go here and would look something like this:
  //
  // d2kComponent *otherComponent = sim->getComponentByLabel("label");
  //   or
  // d2kComponent *otherComponent = 
  //   sim->getComponentByType(otherClassName, derivedClassIsOk);
  //   or
  //  ptrList otherComponents;
  //  sim->getComponentsByType(otherComponents, otherClassName, 
  //                                 derivedClassIsOk);
  //   
  //
  return retval;
}

int templateEvComponent::init(ptrList *Cfgs) {
  int retval = d2kComponent::init(Cfgs);
  //
  // insert code here that allocates memory or performs other initialization
  // before simulating each configuration. set retval to 1 on success, 0 on 
  // fatal error
  //
  return retval;
}

int templateEvComponent::cleanup(void) {
  // 
  // insert code here for freeing memory or performing other cleanup
  // for things done in init();
  //
  return d2kComponent::cleanup();
}

int templateEvComponent::readParams(paramParser *p) { 
  int retval = d2kComponent::readParams(p);

  //
  // insert code for reading parameters here from p-files. set retval 
  // to 0 if any fatal errors occur (i.e. not being able to read a 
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

  return retval;
}

int templateEvComponent::setVariables(const ptrList *taskParams) {
  int retval = controller::setVariables(taskParams);
  
  for (int i = 0; i < taskParams->n; i++) {
    const taskParamRecord *taskParam = 
      (const taskParamRecord *)(taskParams->list[i]);
    const param *p = taskParam->p;
    const char *varname = taskParam->varName;

    // 
    // insert code here for reading task parameter values from p.
    // examples:
    // 
    // if (!strcmp(varname, "mu")) {
    //   mu = p->val;
    // } else if (!strcmp(varname, "numPts")) {
    //   numPts = p->ival;
    // } else {
    //   ...
    // }
    //
    // set retval to 0 if fatal error occurs
  }

  return retval;
}

int templateEvComponent::update(int &violated) {
  //
  // insert code here that should be called at each simulation time step.
  // return 0 on fatal error, 1 o/w
  //
  violated = 0;
  return 1;
}
