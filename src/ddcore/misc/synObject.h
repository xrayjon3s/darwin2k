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
//   $Id: synObject.h,v 1.8 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: synObject.h,v $
//   Revision 1.8  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.7  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/**
 * @name synObject.h
 * @memo Header file for the synObject core class
 */
//@{

#ifndef INCsynObject_h
#define INCsynObject_h

#ifdef D2K_INTERNAL
#include <systemIncs.h>
#include <synMacros.h>
#else
#include <darwin2k/systemIncs.h>
#include <darwin2k/synMacros.h>
#endif

/**
 * The synObject serves as a base class for objects that need runtime
 * typing.
 */
class synObject {
 protected:
  synObject(void) {
    objectID = -1;
    verboseLevel = SO_ERRORS;
  }

 public:
  /// a unique ID for the class
  static int staticClassID;

  /// an ID for user-defined tracking
  int objectID;

  /** the (class-dependent) amount of output desired from the object.
   * see systemIncs.h for definitions
   */
  int verboseLevel;

  /// virtual destructor
  virtual ~synObject(void) {}

  /// returns a string containing exactly the class's name
  virtual const char *className(void) const = 0;

  /// returns a copy of the object
  virtual synObject *copy(void) const = 0;

  /** determines if the object is of the indicated type.
   * typeNum should be the staticClassID of the class, and
   * derivedOk indicates whether it is OK for the object
   * to belong to a class derived from the indicated class.
   * See also the IS_OF_TYPE macro in synMacros.h.
   */
  virtual int isOfType(int typeNum, int derivedOk) const {
    return (typeNum == staticClassID);
  }

  /// sets the staticClassID during initialization.
  static int setStaticClassID(void) {
    if (staticClassID <= 0) staticClassID = nextClassID++;
    return staticClassID;
  }

  /// returns a unique ID for the class
  virtual int classID(void) const = 0;
};

///@name hooks for runtime typing and construction-by-classname
//@{
/// class initialization function pointer
typedef int (*classInitFP)(void);

/// classname function pointer
typedef const char *(*classNameFP)(void);

/// class ID initialization function pointer
typedef int (*classSetIDFP)(void);

/// class constructor function pointer
typedef synObject *(*classConstructorFP)(void);

//@}

//@}

#endif /* INCsynObject_h */
