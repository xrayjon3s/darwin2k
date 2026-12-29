//######################################################################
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
//   $Id: synMacros.h,v 1.12 2002/01/29 07:16:23 xrayjones Exp $
//
// Change history:
//   $Log: synMacros.h,v $
//   Revision 1.12  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.11  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCsynMacros_h
#define INCsynMacros_h

#define FIXME()

extern int nextClassID;

/** @name synMacros.h
 * @memo Macros for runtime synObject typing.
 * @doc Subclasses of synObject that need runtime typing should use
 * the DEFINE_CLASS_ID, DECLARE_PARENT_CLASS*, and
 * MAKE_COVER_FUNCTIONS macros.  See the individual macro descriptions
 * for examples.
 */

//@{

/// This macro should be used in one source file for every derived class.
#define DEFINE_CLASS_ID(classname) int classname::staticClassID = -1;

/** Returns 1 if obj belongs to the specified class (or derived class,
 * if derivedOk is 1 */
#define IS_OF_TYPE(obj, classname, derivedOk) \
  obj->isOfType(classname::setStaticClassID(), derivedOk)

/** creates runtime typing methods for non-abstract classes
 * derived from synObject.  Classes which have a constructor with
 * no arguments should use this macro; classes without a no-argument
 * constructor should use the MAKE_COVER_FUNCTION_NO_CONS() macro.
 * Abstract base classes should use MAKE_ABSTRACT_COVER_FUNCTIONS().
 * This macro should be used in the public section of a derived class's
 * class definition:
 * <pre>

 class foo : public synObject {
 public:
   MAKE_COVER_FUNCTIONS(foo);
   DECLARE_PARENT_CLASS(synObject);
   ...
   foo(void);
 }
 </pre>
 * The declares or defines the following members in accordance with the
 * synObject API:
 * <pre>

 static int staticClassID;
 static synObject *constructorCover(void);
 static const char *staticClassName(void);
 virtual const char *className(void);
 virtual int classID(void);
 virtual synObject *copy(void);
 </pre>
 *
 */
#define MAKE_COVER_FUNCTIONS(classname)                                  \
  static int staticClassID;                                              \
  inline static synObject *constructorCover(void) {                      \
    return (synObject *)new classname;                                   \
  }                                                                      \
  inline static const char *staticClassName(void) { return #classname; } \
  inline virtual const char *className(void) const {                     \
    return staticClassName();                                            \
  }                                                                      \
  inline virtual int classID(void) const { return staticClassID; }       \
  inline virtual synObject *copy(void) const {                           \
    synObject *m = new classname(*this);                                 \
    return m;                                                            \
  }

/** creates runtime typing methods for abstract base classes
 * derived from synObject.  Abstact base classes should use this
 * macro instead of MAKE_COVER_FUNCTIONS.
 * <pre>

 class foo : public synObject {
 public:
   MAKE_ABSTRACT_COVER_FUNCTIONS(foo);
   DECLARE_PARENT_CLASS(synObject);
   ...
   virtual int pureVirtualMethod(void) = 0;
 }
 </pre>
 * The declares or defines the following members in accordance with the
 * synObject API:
 * <pre>

 static int staticClassID;
 static const char *staticClassName(void);
 virtual const char *className(void);
 virtual int classID(void);
 virtual synObject *copy(void);
 </pre>
 *
 */
#define MAKE_ABSTRACT_COVER_FUNCTIONS(classname)                         \
  static int staticClassID;                                              \
  inline static const char *staticClassName(void) { return #classname; } \
  inline virtual const char *className(void) const {                     \
    return staticClassName();                                            \
  }                                                                      \
  inline virtual int classID(void) const { return staticClassID; }

/** creates runtime typing methods for non-abstract classes
 * derived from synObject.  Classes which do <em>not</em> have a
 * constructor with no arguments should use this macro; classes
 * with a no-argument constructor should use the MAKE_COVER_FUNCTION() macro.
 * Abstract base classes should use MAKE_ABSTRACT_COVER_FUNCTIONS().
 * This macro should be used in the public section of a derived class's
 * class definition:
 * <pre>

 class foo : public synObject {
 public:
   MAKE_COVER_FUNCTIONS_NO_CONS(foo);
   DECLARE_PARENT_CLASS(synObject);
   ...
   foo(int bar);
 }
 </pre>
 * The declares or defines the following members in accordance with the
 * synObject API:
 * <pre>
 static int staticClassID;
 static const char *staticClassName(void);
 virtual const char *className(void);
 virtual int classID(void);
 </pre>
 *
 */
#define MAKE_COVER_FUNCTIONS_NO_CONS(classname)                          \
  static int staticClassID;                                              \
  inline static const char *staticClassName(void) { return #classname; } \
  inline virtual const char *className(void) const {                     \
    return staticClassName();                                            \
  }                                                                      \
  inline virtual int classID(void) const { return staticClassID; }       \
  inline virtual synObject *copy(void) const {                           \
    fprintf(stderr, "%s::copy should not be called!\n", #classname);     \
    fflush(stderr);                                                      \
    return NULL;                                                         \
  }

/** Macro for runtime inheritance queries.  This macro should be used
 * in the class definition of a derived class of synObject.  See
 * the MAKE_COVER_FUNCTIONS documentation for an example. */
#define DECLARE_PARENT_CLASS(parentClassname)                     \
  inline virtual int isOfType(int typeNum, int derivedOk) const { \
    if (staticClassID == -1) setStaticClassID();                  \
    if (typeNum == staticClassID) return 1;                       \
    if (derivedOk) return parentClassname::isOfType(typeNum, 1);  \
    return 0;                                                     \
  }                                                               \
  inline static int setStaticClassID(void) {                      \
    if (staticClassID < 0) {                                      \
      parentClassname::setStaticClassID();                        \
      staticClassID = nextClassID++;                              \
    }                                                             \
    return staticClassID;                                         \
  }

/** Like DECLARE_PARENT_CLASS, but for classes that use multiple inheritance
 * from 2 base classes. */
#define DECLARE_PARENT_CLASSES(parentClass1, parentClass2)        \
  inline virtual int isOfType(int typeNum, int derivedOk) const { \
    if (typeNum == classID) return 1;                             \
    if (derivedOk) {                                              \
      if (parentClass1::isOfType(typeNum, 1)) return 1;           \
      return (parentClass1::isOfType(typeNum, 1) ||               \
              parentClass2::isOfType(typeNum, 1));                \
    }                                                             \
    return 0;                                                     \
  }                                                               \
  inline static int setStaticClassID(void) {                      \
    if (staticClassID < 0) {                                      \
      parentClass1::setStaticClassID();                           \
      parentClass2::setStaticClassID();                           \
      staticClassID = nextClassID++;                              \
    }                                                             \
    return staticClassID;                                         \
  }

/** Like DECLARE_PARENT_CLASS, but for classes that use multiple inheritance
 * from 3 base classes. */
#define DECLARE_PARENT_CLASSES3(parentClass1, parentClass2, parentClass3) \
  inline virtual int isOfType(int typeNum, int derivedOk) const {         \
    if (typeNum == classID) return 1;                                     \
    if (derivedOk) {                                                      \
      return (parentClass1::isOfType(typeNum, 1) ||                       \
              parentClass2::isOfType(typeNum, 1) ||                       \
              parentClass3::isOfType(typeNum, 1));                        \
    }                                                                     \
    return 0;                                                             \
  }                                                                       \
  inline static int setStaticClassID(void) {                              \
    if (staticClassID < 0) {                                              \
      parentClass1::setStaticClassID();                                   \
      parentClass2::setStaticClassID();                                   \
      parentClass3::setStaticClassID();                                   \
      staticClassID = nextClassID++;                                      \
    }                                                                     \
    return staticClassID;                                                 \
  }

/** @name Macros for interface with synDB database
 * note: classType should be the name of the base class (i.e. the
 * class derived from synDB that is common to all the subclasses in
 * the list), such as "module", "component", "metric", or "evaluator".
 * or whatever the base class is.  ClassType should be the same
 * but w/ the first letter capitalized, allowing consistency with
 * the naming convention.  Similarly, CLASS_TYPE should be all
 * uppercase with underscores separating words.  (really, classType is
 * the only crucial one since createClassTypeByName is typecasted to it)
 */
//@{
/// defines a new type of list in the synDB.
#define DECLARE_DB_TYPE(classType, ClassType, CLASS_TYPE)                     \
  class classType;                                                            \
  extern dbClassList *classType##DBList;                                      \
                                                                              \
  inline int num##ClassType##Types(void) {                                    \
    return classType##DBList->numEntries();                                   \
  }                                                                           \
                                                                              \
  inline classType *create##ClassType##ByName(const char *name) {             \
    return (classType *)classType##DBList->createByName(name);                \
  }                                                                           \
  int initialize##ClassType##Classes(void);                                   \
  inline int create##ClassType##DBList(void) {                                \
    if (classType##DBList) {                                                  \
      fprintf(stderr,                                                         \
              "warning:: create##ClassType##DBList() was already called.\n"); \
      return 0;                                                               \
    }                                                                         \
    classType##DBList = new dbClassList(#classType);                          \
    theSynDB.addDBClass(classType##DBList);                                   \
    return 1;                                                                 \
  }

/** Adds hooks for runtime construction-by-name for a new synObject
 * derived class */
#define ADD_DB_TYPE(baseClass, classname, initFunc)       \
  baseClass##DBList->addType(classname::staticClassName,  \
                             classname::constructorCover, \
                             classname::setStaticClassID, initFunc);
//@}

/** @name Macros for defining objects with "recycled memory"
 * Many types of small data structures are characterized by high
 * allocation and deallocation rates.  For these objects, using the
 * normal memory allocation mechanisms can result in a significant performance
 * hit while simultaneously increasing memory fragmentation. To overcome
 * these problems, two macros are provided which will save deallocated
 * objects in a linked list so that they can be re-used without having
 * to actually reallocate memory via malloc() and friends.  malloc() is
 * only called when the list of previously freed objects is empty.  When
 * defining a new class that uses recycled memory, there are 3 simple
 * steps:
 * <br>
 * <ul>
 * <li> use the DEFINE_ALLOCATION_LIST macro below in the class declaration
 * <li> make sure the class has a 'next' member
 * <li> use the DEFINE_ALLOCATION_OPERATORS macro in a source file for
 * the class
 * </ul>
 * <br>
 * To really deallocate the memory currently used in the list of freed
 * objects, call [classname]::deleteFreeList().
 *
 */
//@{

/// Macro for recycled memory; used in a class's constructor
#define DEFINE_ALLOCATION_LIST(classname) \
  classname *classname::freeList = 0;     \
  void classname::deleteFreeList(void) {  \
    while (freeList) {                    \
      classname *temp = freeList->next;   \
      free(freeList);                     \
      freeList = temp;                    \
    }                                     \
  }

/// Macro for recycled memory; used in a source file
#define DEFINE_ALLOCATION_OPERATORS(classname)     \
  static classname *freeList;                      \
  static void deleteFreeList(void);                \
  inline void *operator new(size_t size) {         \
    if (freeList) {                                \
      classname *temp = freeList;                  \
      freeList = freeList->next;                   \
      temp->next = 0L;                             \
      return (void *)temp;                         \
    } else {                                       \
      classname *temp = (classname *)malloc(size); \
      temp->next = 0L;                             \
      return (void *)temp;                         \
    }                                              \
  }                                                \
  inline void operator delete(void *obj) {         \
    ((classname *)obj)->next = freeList;           \
    freeList = (classname *)obj;                   \
  }
//@}

/** This macro makes a C cover function for the initializeUserEvalDB
 * or initializeUserPMDB functions, which are used by Darwin2K as
 * entry points for runtime libraries. */
#define MAKE_C_DB_COVER(which)            \
  extern "C" {                            \
  int initializeUser##which##DB_C(void) { \
    return initializeUser##which##DB();   \
  }                                       \
  }

//@}

#endif /* INCsynMacros_h */
