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
//   $Id: synDisp.h,v 1.16 2002/01/27 06:38:34 xrayjones Exp $
//
// Change history:
//   $Log: synDisp.h,v $
//   Revision 1.16  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.15  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsynDisp_h
#define INCsynDisp_h

#ifdef D2K_INTERNAL
#include <ptrList.h>
#include <synObject.h>
#else
#include <darwin2k/ptrList.h>
#include <darwin2k/synObject.h>
#endif

class objDisplay;
class d2kSimulator;
class configuration;
class paramParser;

class synDisplay : public synObject {
 public:
  enum axesDisplayType { NONE = 0, FREE = 1, PARTS = 2, USED = 4 };

  d2kSimulator *sim;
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
  ptrList cfgs;

  MAKE_ABSTRACT_COVER_FUNCTIONS(synDisplay);
  DECLARE_PARENT_CLASS(synObject);

  synDisplay(d2kSimulator *Sim = NULL, int Xsize = -1, int Ysize = -1);
  virtual ~synDisplay(void);

  virtual void addCfg(configuration *cfg,
                      enum axesDisplayType showAxes = synDisplay::NONE) = 0;
  virtual void removeCfg(configuration *cfg) = 0;
  virtual void print(const char *fname) = 0;
  virtual void drawScene(void) = 0;
  virtual void updateDisplay(void) = 0;
  virtual void mainLoop(void) = 0;
  virtual int paused(void) = 0;
  virtual void showConnectors(enum axesDisplayType showAxes) = 0;
  virtual int setSize(int xsize, int ysize) = 0;
  virtual void resetViewpoint(void) = 0;

  virtual void addObjDisplay(objDisplay *obj);
  virtual void removeObjDisplay(objDisplay *obj);
  virtual int updateObjDisplay(synObject *o);
  virtual void checkObjDisplays(void);

  virtual void renderFramesToFiles(const char *BaseName,
                                   int startingFrameNumber = 0) = 0;
  virtual void stopFileRendering(void) = 0;
  virtual int saveFrame(const char *filename, int saveRange = 0) = 0;
  virtual void saveViewpoint(void) = 0;
  virtual int restoreViewpoint(void) = 0;
  virtual void printViewpoint(FILE *fp) = 0;
  virtual void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void) = 0;

  // convenience functions
  inline objDisplay *getObjDisplay(int i) {
    return (objDisplay *)(objDisplays->list[i]);
  }
  inline objDisplay *getObjDisplay(void *object);

  inline configuration *getCfg(int i) { return (configuration *)cfgs(i); }
};

//////////////////////////////////////////////////////////////////////
// object displays
//////////////////////////////////////////////////////////////////////
class objDisplay : public synObject {
 protected:
  objDisplay(void *O, synDisplay *SynDisp) {
    dirty = 1;
    visible = 1;
    o = O;
    synDisp = SynDisp;
    synDisp->addObjDisplay(this);
  }

 public:
  void *o;
  synDisplay *synDisp;
  int dirty;
  int visible;

  MAKE_ABSTRACT_COVER_FUNCTIONS(objDisplay);
  DECLARE_PARENT_CLASS(synObject);

  virtual ~objDisplay(void) { synDisp->removeObjDisplay(this); }
  virtual int makeDisplay(void) {
    dirty = 0;
    return 1;
  }
  virtual int updateAndDraw(void) { return 1; }
};

inline objDisplay *synDisplay::getObjDisplay(void *object) {
  for (int i = 0; i < objDisplays->n; i++) {
    if (getObjDisplay(i)->o == object) return getObjDisplay(i);
  }
  return NULL;
}

synDisplay *initDisplay(d2kSimulator *ev, ptrList *cfgs, paramParser *parser,
                        const char *name = NULL);

int createObjDisplay(synObject *c, synDisplay *d);

#endif /* INCsynDisp_h */
