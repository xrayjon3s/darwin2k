#include <stackLocal.h>
#pragma hdrstop

#include <stackerPath.h>
#include <synDB.h>
#include <geometry.h>
#include <components.h>



int initializeUserEvalDB(void) {
  printf("Adding stacker types.\n");
  fflush(stdout);

  // add modules
  ADD_DB_TYPE(module, stackerBase, NULL);
  ADD_DB_TYPE(module, stackerGantry,
	      stackerGantry::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerTranslator, 
	      stackerTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerVTranslator, 
	      stackerVTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerGripper, NULL);

  // add stackerPath
  ADD_DB_TYPE(evComponent, stackerPath, NULL);
  return 1;
} 
