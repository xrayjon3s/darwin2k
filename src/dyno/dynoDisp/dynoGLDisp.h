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
//////////////////////////////////////////////////////////////////////

#ifndef INCdynoGLDisp_h
#define INCdynoGLDisp_h

#include <forms.h>
#ifdef D2K_INTERNAL
# include <dyno.h>
# include <dynoCollision.h>
# include <dynoInfluence.h>
# include <ptrList.h>
# include <dynoDisp.h>
# include <dynoGLForm.h>
#else
# include <darwin2k/ptrList.h>
# include <darwin2k/dynoDisp.h>
# include <darwin2k/dynoGLForm.h>
#endif

class tmatrix;
class link;
class mpoly;
class paramParser;
class linkGLDisplay;
class objGLDisplay;
class dynoCollisionDetector;

class dynoGLParams {
public:
  float background[3];
  triple eyePos;
  triple lookAt;
  triple vup;
  double nearClip, farClip, fov;
  int xsize, ysize;
  int useLowDetail;
  int smoothShading;
  int drawWorldAxes;
  int verboseLevel;

  dynoGLParams(void) {
    verboseLevel = SO_WARNINGS;
    useLowDetail = 0;
    smoothShading = 1;
    eyePos = triple(0, 0, 1);
    lookAt = triple(0, 0, 0);
    vup = triple(0, 1, 0);
    nearClip = 0.1;
    farClip = 20;
    background[0] = background[1] = background[2] = 0;
    fov = 70.0;
    drawWorldAxes = 0;
    xsize = 640; ysize = 480;
  }
};


//////////////////////////////////////////////////////////////////////
// dynoGLDisplay - display code for openGL display
//////////////////////////////////////////////////////////////////////
class dynoGLDisplay : public dynoDisplay {
public:  
  FD_dynoGLForm *glform;
  dynoGLParams params;
  ptrList *linkDisplays;
  Window glwin;
  int viewport[4];
  int manipulateScene, draggingActive;
  triple viewTranslation;
  
  MAKE_COVER_FUNCTIONS_NO_CONS(dynoGLDisplay);
  DECLARE_PARENT_CLASS(dynoDisplay);

  dynoGLDisplay(int Xsize = -1, int Ysize = -1,
	       const char *Name = NULL);
  ~dynoGLDisplay(void);

  virtual void addMechanism(mechanism *mech,
			    enum axesDisplayType showAxes = dynoDisplay::NONE);
  virtual void removeMech(mechanism *mech);

  virtual void print(const char *fname);
  virtual void drawScene(void);
  virtual void updateDisplay(void);
  virtual int paused(void);
  virtual void showConnectors(enum axesDisplayType showAxes);
  virtual int loadProjectionMatrix(void);
  virtual int setSize(int xsize, int ysize);
  
  virtual void renderFramesToFiles(const char *BaseName);
  virtual void stopFileRendering(void);
  virtual int saveFrame(const char *filename, int saveRange = 0);
  virtual void saveViewpoint(void);
  virtual int restoreViewpoint(void);
  virtual void printViewpoint(FILE *fp);
  virtual void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void);
  virtual void drawAxes(void);

  void setUpScene(void);
  void destroyDisplay(linkGLDisplay *bd);
  static void parseGLDisplayVariables(paramParser *p, dynoGLParams *params);

  // convenience functions
  linkGLDisplay *getLinkDisplay(int i) {
    return (linkGLDisplay *)(linkDisplays->list[i]);
  }
  void removeLinkDisplay(linkGLDisplay *ld) {
    linkDisplays->removePtr(ld);
  }

  // callbacks
  static int canvasExposeCB(FL_OBJECT *obj, Window win, int w, int h, 
			    XEvent *xev, void *ud);
  static int canvasButtonCB(FL_OBJECT *obj, Window win, int w, int h, 
			    XEvent *xev, void *ud);
  static int canvasMotionCB(FL_OBJECT * obj, Window win, int w, int h, 
			    XEvent *xev, void *ud);
  static int canvasResizeCB(FL_OBJECT * obj, Window win, int w, int h, 
			    XEvent *xev, void *ud);
  static int canvasKeyCB(FL_OBJECT *ob, Window win, int w, int h, 
			 XEvent *xev, void *ud);
};


//////////////////////////////////////////////////////////////////////
// link display
//////////////////////////////////////////////////////////////////////
class linkGLDisplay : public synObject {
public:  
  dynoGLDisplay *dynoDisp;
  link *b;
  mechanism *mech;
  unsigned long listID;
  tmatrix centerOffset, xform;

  MAKE_COVER_FUNCTIONS_NO_CONS(linkGLDisplay);
  DECLARE_PARENT_CLASS(synObject);
  
  linkGLDisplay(mechanism *mech, link *b, dynoGLDisplay *dynoDisp);
  ~linkGLDisplay(void);

  int makeDisplay(enum dynoGLDisplay::axesDisplayType showAxes = 
		     dynoGLDisplay::NONE,
		     int useLowDetail = 0);
  void makeMPolyDisplay(ptrList *mpolyList);

  int updateAndDraw(void);
  void adjustPoseForCenter(void);
};


//////////////////////////////////////////////////////////////////////
// synObject displays
//////////////////////////////////////////////////////////////////////
class objGLDisplay : public objDisplay {
protected:
  objGLDisplay(synObject *O, dynoGLDisplay *SynDisp) : 
    objDisplay(O, SynDisp) {
      listID = 0;
  }
  
public:
  unsigned long listID;

  MAKE_ABSTRACT_COVER_FUNCTIONS(objGLDisplay);
  DECLARE_PARENT_CLASS(objDisplay);
  
  virtual int makeDisplay(void) { return 1; }
  dynoGLDisplay *disp(void) { return (dynoGLDisplay *)dynoDisp; }
  virtual int updateAndDraw(void);
};


//////////////////////////////////////////////////////////////////////
// mpolyGLDisplay 
//////////////////////////////////////////////////////////////////////
class mpolyGLDisplay : public objGLDisplay {
public:
  mpolyGLDisplay(mpoly *MP, dynoGLDisplay *SynDisp) : 
    objGLDisplay(NULL, SynDisp) {
    mp = MP;
  }
  
  mpoly *mp;

  MAKE_COVER_FUNCTIONS_NO_CONS(mpolyGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);
  
  virtual int makeDisplay(void);
};


//////////////////////////////////////////////////////////////////////
//
// dynoCollisionGLDisplay 
//
//////////////////////////////////////////////////////////////////////
class dynoCollisionGLDisplay : public objGLDisplay {
public:
  dynoCollisionGLDisplay(dynoCollisionDetector *DC, dynoGLDisplay *SynDisp) : 
    objGLDisplay(DC, SynDisp) {
    dc = DC;
  }
  
  dynoCollisionDetector *dc;

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoCollisionGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);
  
  virtual int makeDisplay(void);
};

#endif /* INCdynoGLDisp_h */
