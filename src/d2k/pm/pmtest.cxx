#include <systemIncs.h>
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
void main(void) {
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
}


#endif
