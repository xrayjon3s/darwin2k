//////////////////////////////////////////////////////////////////////
//
// SKELETON - An evaluation module for Darwin2K
// Copyright (C) <year> <name>
// 
// PUT LICENSE HERE
//////////////////////////////////////////////////////////////////////

#include "skeletonLocal.h"
#pragma hdrstop

#include <synDB.h>
#include <dynoUser.h>
#include <dynoAux.h>
#include <components.h>
#include <matrixAux.h>

int initializeUserskeletonPMDB(void) {
  // you'll need a line like this for each module.
  // ADD_DB_TYPE(module, skeletonModule, NULL);

  return 1;
}

MAKE_C_DB_COVER(skeletonPM);
