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
//   $Id: synDB.h,v 1.2 2002/01/31 07:51:45 xrayjones Exp $
//
// Change history:
//   $Log: synDB.h,v $
//   Revision 1.2  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsynDB_h
#define INCsynDB_h

#ifdef D2K_INTERNAL
#include <synObject.h>
#include <containers.h>
#else
#include <darwin2k/synObject.h>
#include <darwin2k/containers.h>
#endif

class dbClassEntry {
 public:
  classNameFP nameFunc;
  classConstructorFP constructorCover;
  classInitFP initFunc;
  int index;
  int classID;
  int typeInitialized;

  dbClassEntry(classNameFP name, classConstructorFP constructor,
               classInitFP init) {
    nameFunc = name;
    constructorCover = constructor;
    initFunc = init;
    index = -1;
    typeInitialized = 0;
  }
};

class dbClassList {
 protected:
  friend class synDB;

  std::vector<std::unique_ptr<dbClassEntry>> objList;
  int currentObjectID;
  int index;

 public:
  const char *objTypeName;

  dbClassList(const char *typeName);
  ~dbClassList(void);

  int initTypes(void);

  virtual synObject *createByName(const char *className, void *data = NULL);
  inline void addType(classNameFP name, classConstructorFP constructor,
                      classSetIDFP setID, classInitFP init);

  int numEntries(void) { return isize(objList); }
  dbClassEntry *getEntry(int i) { return objList[i].get(); }
  int objClassID(const char *className) const;
};

class synDB {
  friend class dbClassEntry;
  friend class dbClassList;

 protected:
  std::vector<std::unique_ptr<dbClassList>> dbClasses;
  int numClasses;

 public:
  synDB(void);
  ~synDB(void);

  int initTypes(void);

  dbClassList *getClassDB(const char *className) const;
  dbClassList *getClassDB(int i) const { return dbClasses[i].get(); }
  int numDBClasses(void) const { return isize(dbClasses); }
  int addDBClass(dbClassList *list) {
    list->index = isize(dbClasses);
    dbClasses.emplace_back(list);
    return list->index;
  }

  int objClassID(const char *generalClassName,
                 const char *specificClassName) const;
};

extern synDB theSynDB;

typedef int (*dbInitFunc)(void);

// adds core DB types and sets up the DB.  calls initFunc after
// initializing class lists, but before calling synDB::initTypes
int initializeDB(dbInitFunc initFunc = NULL);

// initializeUserEvalDB is called by initializeEvalDB() [evconfig.cxx]
// initializeUserPMDB is called by main() [pmmain.cxx]
extern int initializeUserEvalDB(void);  // this should be defined by the user
extern int initializeUserPMDB(void);    // this should be defined by the user

// note: the macro DECLARE_DB_TYPE is defined in synMacros.h

DECLARE_DB_TYPE(d2kSimulator, D2kSimulator, D2K_SIMULATOR);
DECLARE_DB_TYPE(component, Component, COMPONENT);
DECLARE_DB_TYPE(metric, Metric, METRIC);
DECLARE_DB_TYPE(module, Module, MODULE);
DECLARE_DB_TYPE(cfgFilter, CfgFilter, CFG_FILTER);
DECLARE_DB_TYPE(d2kComponent, D2kComponent, D2K_COMPONENT);
DECLARE_DB_TYPE(pmComponent, PmComponent, PM_COMPONENT);

#ifdef D2K_INTERNAL
#include <componentDB.h>
#else
#include <darwin2k/componentDB.h>
#endif

inline void dbClassList::addType(classNameFP name,
                                 classConstructorFP constructor,
                                 classSetIDFP setID, classInitFP init) {
  dbClassEntry *entry = new dbClassEntry(name, constructor, init);
  entry->index = isize(objList);
  objList.emplace_back(entry);
  entry->classID = (*setID)();
}

#endif /* INCsynDB_h */
