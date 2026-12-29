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
//   $Id: synDB.cxx,v 1.2 2003/02/12 21:17:01 xrayjones Exp $
//
// Change history:
//   $Log: synDB.cxx,v $
//   Revision 1.2  2003/02/12 21:17:01  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.9  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <synDB.h>
#include <d2kComponent.h>

DEFINE_CLASS_ID(d2kComponent);
synDB theSynDB;

dbClassList::dbClassList(const char *typeName) {
  char *str = new char[strlen(typeName) + 1];
  strcpy(str, typeName);
  objTypeName = str;
  objList = new ptrList(20);
  currentObjectID = 0;
}

dbClassList::~dbClassList(void) {
  for (int i = 0; i < objList->n; i++) {
    delete (dbClassEntry *)(objList->list[i]);
  }
  delete[] objTypeName;
  delete objList;
}

int dbClassList::objClassID(const char *className) const {
  for (int i = 0; i < objList->n; i++) {
    const dbClassEntry *entry = (dbClassEntry *)(objList->list[i]);
    if (!strcmp(className, (*(entry->nameFunc))())) {
      return entry->classID;
    }
  }

  logError("dbClassList::objClassID");
  logPrintf("  no entry for class %s in %s table.\n", className, objTypeName);
  return -1;
}

synObject *dbClassList::createByName(const char *name, void *data) {
  int i;
  dbClassEntry *entry;

  for (i = 0; i < objList->n; i++) {
    entry = (dbClassEntry *)(objList->list[i]);
    const char *temp = (*(entry->nameFunc))();

    // end is computed this way 'cause some type names
    // may share substrings, i.e. offroadChassis and offroadChassis4WS

    if (!strcmp(name, temp)) {
      if (entry->initFunc && !entry->typeInitialized) {
        if (!(*entry->initFunc)()) {
          logError("dbClassList::initTypes");
          logPrintf("%s class %s initialization returned 0.\n", objTypeName,
                    (*entry->nameFunc)());
          return NULL;
        }
        entry->typeInitialized = 1;
      }
      synObject *o = (*(entry->constructorCover))();
      return o;
    }
  }
  logError("dbClassList::createByName");
  logPrintf("  unknown %s type %s\n", objTypeName, name);
  return NULL;
}

int dbClassList::initTypes(void) {
  int numFailed = 0;

  for (int i = 0; i < objList->n; i++) {
    dbClassEntry *entry = (dbClassEntry *)(objList->list[i]);
    if (entry->initFunc && !entry->typeInitialized) {
      if (!(*entry->initFunc)()) {
        logError("dbClassList::initTypes");
        logPrintf("%s class %s initialization returned 0.\n", objTypeName,
                  (*entry->nameFunc)());
        numFailed++;
      } else {
        entry->typeInitialized = 1;
      }
    }
  }

  if (numFailed) {
    logPrintf("  %d %s class(es) failed to initialize.\n", numFailed,
              objTypeName);
  }

  return numFailed;
}

//////////////////////////////////////////////////////////////////////
//
//  synDB methods
//
//////////////////////////////////////////////////////////////////////

synDB::synDB(void) {
  dbClasses = new ptrList(10);
  numClasses = 0;
}

synDB::~synDB(void) {
  int i;

  for (i = 0; i < dbClasses->n; i++) {
    delete getClassDB(i);
  }

  delete dbClasses;
}

dbClassList *synDB::getClassDB(const char *className) const {
  int i;

  for (i = 0; i < dbClasses->n; i++) {
    dbClassList *l = getClassDB(i);
    if (!strcmp(className, l->objTypeName)) {
      return l;
    }
  }

  return NULL;
}

int synDB::objClassID(const char *genName, const char *specName) const {
  int i;

  for (i = 0; i < dbClasses->n; i++) {
    const dbClassList *l = getClassDB(i);
    if (!strcmp(genName, l->objTypeName)) {
      return l->objClassID(specName);
    }
  }
  return -1;
}

int synDB::initTypes(void) {
  int numFailed = 0;

  for (int i = 0; i < dbClasses->n; i++) {
    dbClassList *list = (dbClassList *)(dbClasses->list[i]);

    numFailed += list->initTypes();
  }

  if (numFailed) {
    logError("synDB::initTypes");
    logPrintf("  %d class(es) failed to initialize.\n", numFailed);
    return 0;
  }

  return 1;
}
