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
//   $Id: dynoDisp.h,v 1.6 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: dynoDisp.h,v $
//   Revision 1.6  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCdynoDisp_h
#define INCdynoDisp_h


#ifdef D2K_INTERNAL
# include <ptrList.h>
# include <synObject.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/synObject.h>
#endif

class objDisplay;
class mechanism;
class paramParser;
class dynamicSystem;

class dynoDisplay : public synObject {
public:  
  enum axesDisplayType { NONE = 0, FREE = 1, PARTS = 2, USED = 4};
  
  int xsize, ysize;
  int _paused;
  int recording, frameCount;
  const char *baseFileName;
  ptrList freeAxes, partAxes, usedAxes;
  enum axesDisplayType showAxes;
  const char *name;
  ptrList *objDisplays;
  int objDisplaysDirty;
  int verboseLevel;
  int displayPoints;
  int displayPaths;
  

  MAKE_ABSTRACT_COVER_FUNCTIONS(dynoDisplay);
  DECLARE_PARENT_CLASS(synObject);

  dynoDisplay(int Xsize = -1, int Ysize = -1);
  virtual ~dynoDisplay(void);
  
  virtual void addMechanism(mechanism *mech,
			    enum axesDisplayType showAxes = NONE) = 0;
  virtual void removeMech(mechanism *mech) = 0;
  virtual void print(const char *fname) = 0;
  virtual void drawScene(void) = 0;
  virtual int updateDisplay(void) = 0;
  virtual int paused(void) = 0;
  virtual void showConnectors(enum axesDisplayType showAxes) = 0;
  virtual int setSize(int xsize, int ysize) = 0;
  
  virtual void addObjDisplay(objDisplay *obj);
  virtual void removeObjDisplay(objDisplay *obj);
  virtual int updateObjDisplay(synObject *o);
  virtual void checkObjDisplays(void);
    
  virtual void renderFramesToFiles(const char *BaseName) = 0;
  virtual void stopFileRendering(void) = 0;
  virtual int saveFrame(const char *filename, int saveRange = 0) = 0;
  virtual void saveViewpoint(void) = 0;
  virtual int restoreViewpoint(void) = 0;
  virtual void printViewpoint(FILE *fp) = 0;
  virtual void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void) = 0;

  // convenience functions
  objDisplay *getObjDisplay(int i) {
    return (objDisplay *)(objDisplays->list[i]);
  }
  inline objDisplay *getObjDisplay(synObject *object);
};


//////////////////////////////////////////////////////////////////////
// object displays
//////////////////////////////////////////////////////////////////////
class objDisplay : public synObject {
protected:
  objDisplay(synObject *O, dynoDisplay *SynDisp) {
    dirty = 1;
    o = O;
    dynoDisp = SynDisp;
    if ( dynoDisp ) {
      dynoDisp->addObjDisplay(this);
    }
    verboseLevel = SO_WARNINGS;
  }

public:
  synObject *o;
  dynoDisplay *dynoDisp;
  int dirty;
  int verboseLevel;

  MAKE_ABSTRACT_COVER_FUNCTIONS(objDisplay);
  DECLARE_PARENT_CLASS(synObject);
  
  virtual ~objDisplay(void) {
    if ( dynoDisp ) {
      dynoDisp->removeObjDisplay(this);
    }
  }
  virtual int makeDisplay(void) { dirty = 0; return 1; }
  virtual int updateAndDraw(void) { return 1; }
};


inline objDisplay *dynoDisplay::getObjDisplay(synObject *object) {
  for (int i = 0; i < objDisplays->n; i++) {
    if (getObjDisplay(i)->o == object) return getObjDisplay(i);
  }
  return NULL;
}

dynoDisplay *initDisplay(dynamicSystem *ds, paramParser *parser);

int createObjDisplay(synObject *c, dynoDisplay *d);


#endif /* INCdynoDisp_h */

