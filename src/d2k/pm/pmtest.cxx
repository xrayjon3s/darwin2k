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
//   $Id: pmtest.cxx,v 1.5 2002/03/07 21:24:58 xrayjones Exp $
//
// Change history:
//   $Log: pmtest.cxx,v $
//   Revision 1.5  2002/03/07 21:24:58  xrayjones
//   Fixes for gcc3
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <time.h>

#include <pdb.h>
#include <configuration.h>
#include <parseCfg.h>
#include <cfgFilter.h>
#include <pmutil.h>

#define SIZE 100
char *dummyCfgStr[] = {
  "(testBase ((var 0.1 0.8 3 4)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 4))"
	     "nil)",
  NULL
};

char *cfgStr[] = {
  "(testBase ((var 0.1 0.8 3 4)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 4))"
	     "((const 0 (1 0 left (var 0.0 270.0 2 0)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (2 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "((var 1 (3 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "())",
  NULL
};

char *cfgStr2[] = {
  "(testBase ((var 0.1 0.8 3 3)"
             "(var 0.1 0.8 3 3)"
	     "(var 0.1 0.8 3 3))"
	     "((var 0 (1 0 right (var 0.0 270.0 2 0)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (2 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (2 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "((var 1 (3 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 15))"
               "((var 1 (4 0 right (const 0.0 270.0 2 1)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "())",
  NULL
  };

char *cfgStr3[] = {
  "(testBase ((var 0.1 0.8 3 3)"
             "(var 0.1 0.8 3 4)"
	     "(var 0.1 0.8 3 5))"
	     "((var 0 (1 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "((var 1 (2 0 right (const 0.0 270.0 2 1)))))",
  "(dualArmBase ((var 0.1 0.8 3 1)"
                "(var 0.1 0.8 3 5))"
               "((var 1 (3 0 left (var 0.0 270.0 2 0)))"
               "(var 2 (3 0 right (var 0.0 270.0 2 0)))))",
  "(elbowJoint ((var 0.1 0.8 3 1)"
               "(var 0.1 0.8 3 1)"
	       "(var 0.1 0.75 4 1))"
               "((var 1 (4 0 right (const 0.0 270.0 2 1)))))",
  "(inlineRevolute ((var 0.1 0.8 3 1)" 
                   "(var 0.1 0.8 3 1)"
                   "(var 0.1 0.75 4 5))"
                   "((var 1 (5 0 right (var 0.0 270.0 2 0)))))",
  "(prismaticBeam3 ((var 1 1 4 11)"
                   "(var 0.1 0.5 3 3))"
                   "())",
  NULL
};

#if 0
int main(void) {
  BodySystem bs;
  extern int allocCount, tabcount, ptscount;
  allocCount = tabcount = ptscount = 0; 

  configuration *cfg = parseConfigurationStrings(dummyCfgStr);
  cfg->init(bs);	

  delete cfg;

  printf("allocCount: %d\n", allocCount);
  printf("tabCount: %d\n", tabcount);
  printf("ptscount: %d\n", ptscount);
}
#else

void main(void) {
  int i;
  populationDB pdb(SIZE, 1);
  ptrList *embryos;
  ptrList *pop;
  ptrList *filters;

  extern int allocCount, tabcount, ptscount;
  allocCount = tabcount = ptscount = 0; 

  embryos = new ptrList;
  pop = new ptrList;
  filters = new ptrList;

  embryos->addPtr(parseConfigurationStrings(cfgStr));
  embryos->addPtr(parseConfigurationStrings(cfgStr2));
  embryos->addPtr(parseConfigurationStrings(cfgStr3));

  filters->addPtr(new dofFilter(2, 30));
  //filters->addPtr(new endPointFilter(2));
  filters->addPtr(new massFilter(0, 20000));

  generatePopulation(embryos, SIZE, pop, filters);

  for (i = 0; i < pop->n; i++) {
    delete (configuration *)(pop->list[i]);
  }
  delete pop;
  delete embryos;
  
  for (i = 0; i < filters->n; i++) {
    delete (cfgFilter *)(filters->list[i]);
  }
  delete filters;

  printf("allocCount: %d\n", allocCount);
  printf("tabCount: %d\n", tabcount);
  printf("ptscount: %d\n", ptscount);

  return 1;
}


#endif
