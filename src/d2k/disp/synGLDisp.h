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
//   $Id: synGLDisp.h,v 1.24 2003/07/11 06:51:44 xrayjones Exp $
//
// Change history:
//   $Log: synGLDisp.h,v $
//   Revision 1.24  2003/07/11 06:51:44  xrayjones
//   Added pointGLDisplay
//
//   Revision 1.23  2002/01/27 17:28:57  xrayjones
//   Added pathGLDisplay
//
//   Revision 1.22  2002/01/27 17:02:20  xrayjones
//   Fixed collisionDetector bug
//
//   Revision 1.21  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsynGLDisp_h
#define INCsynGLDisp_h

#include <forms.h>
#ifdef D2K_INTERNAL
#include <containers.h>
#include <synDisp.h>
#include <synGLForm.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/synDisp.h>
#include <darwin2k/synGLForm.h>
#endif

class tmatrix;
class link;
class payload;
class obstacle;
class tetherConstraint;
class polyhedronObstacle;
class d2kSimulator;
class configuration;
class paramParser;
class linkGLDisplay;
class objGLDisplay;
class path;

class synGLParams {
 public:
  float background[3];
  triple eyePos;
  triple lookAt;
  triple vup;
  double nearClip, farClip, fov;
  int xsize, ysize;
  int useLowDetail;
  int displayBPolys;
  int smoothShading;
  int drawWorldAxes;
  int relativeToBase;

  int displayConnectionForces;
  double forceScale;
  double momentScale;

  synGLParams(void) {
    useLowDetail = 1;
    displayBPolys = 0;
    smoothShading = 1;
    eyePos = triple(0, 0, 1);
    lookAt = triple(0, 0, 0);
    vup = triple(0, 1, 0);
    nearClip = 0.1;
    farClip = 20;
    background[0] = background[1] = background[2] = 0;
    fov = 70.0;
    drawWorldAxes = 0;
    xsize = 640;
    ysize = 480;
    relativeToBase = 0;
    displayConnectionForces = 0;
    forceScale = 0.1;
    momentScale = 0.1;
  }
};

//////////////////////////////////////////////////////////////////////
// synGLDisplay - display code for openGL display
//////////////////////////////////////////////////////////////////////
class synGLDisplay : public synDisplay {
 public:
  FD_synGLForm *glform;
  synGLParams params;
  std::vector<linkGLDisplay *> *linkDisplays;
  Window glwin;
  int viewport[4];
  int manipulateScene, draggingActive;
  triple viewTranslation;

  MAKE_COVER_FUNCTIONS_NO_CONS(synGLDisplay);
  DECLARE_PARENT_CLASS(synDisplay);

  synGLDisplay(d2kSimulator *Sim = NULL, int Xsize = -1, int Ysize = -1,
               const char *Name = NULL);
  ~synGLDisplay(void);

  virtual void addCfg(configuration *cfg,
                      enum axesDisplayType showAxes = synDisplay::NONE);
  virtual void removeCfg(configuration *cfg);

  virtual void print(const char *fname);
  virtual void drawScene(void);
  virtual void updateDisplay(void);
  virtual void mainLoop(void);
  virtual int paused(void);
  virtual void showConnectors(enum axesDisplayType showAxes);
  virtual int loadProjectionMatrix(void);
  virtual int setSize(int xsize, int ysize);
  virtual void resetViewpoint(void);

  virtual void renderFramesToFiles(const char *BaseName, int startingFrame = 0);
  virtual void stopFileRendering(void);
  virtual int saveFrame(const char *filename, int saveRange = 0);
  virtual void saveViewpoint(void);
  virtual int restoreViewpoint(void);
  virtual void printViewpoint(FILE *fp);
  virtual void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void);
  virtual void drawAxes(void);
  virtual void drawConnectionForces(void);

  void setUpScene(void);
  void destroyDisplay(linkGLDisplay *bd);
  static void parseGLDisplayVariables(paramParser *p, synGLParams *params);

  // convenience functions
  inline linkGLDisplay *getLinkDisplay(int i) { return (*linkDisplays)[i]; }
  inline void removeLinkDisplay(linkGLDisplay *ld) {
    removeValue(*linkDisplays, ld);
  }

  // callbacks
  static int canvasExposeCB(FL_OBJECT *obj, Window win, int w, int h,
                            XEvent *xev, void *ud);
  static int canvasButtonCB(FL_OBJECT *obj, Window win, int w, int h,
                            XEvent *xev, void *ud);
  static int canvasMotionCB(FL_OBJECT *obj, Window win, int w, int h,
                            XEvent *xev, void *ud);
  static int canvasResizeCB(FL_OBJECT *obj, Window win, int w, int h,
                            XEvent *xev, void *ud);
  static int canvasKeyCB(FL_OBJECT *ob, Window win, int w, int h, XEvent *xev,
                         void *ud);
};

//////////////////////////////////////////////////////////////////////
// link display
//////////////////////////////////////////////////////////////////////
class linkGLDisplay : public synObject {
 public:
  synGLDisplay *synDisp;
  link *b;
  configuration *cfg;
  unsigned long listID;
  tmatrix centerOffset, xform;
  int visible;

  MAKE_COVER_FUNCTIONS_NO_CONS(linkGLDisplay);
  DECLARE_PARENT_CLASS(synObject);

  linkGLDisplay(configuration *cfg, link *b, synGLDisplay *synDisp);
  ~linkGLDisplay(void);

  int makeDisplay(
      enum synGLDisplay::axesDisplayType showAxes = synGLDisplay::NONE,
      int useLowDetail = 0, int displayBPolys = 0);
  void makeMPolyDisplay(std::vector<mpoly *> *mpolyList);

  int updateAndDraw(void);
  void adjustPoseForCenter(void);
};

//////////////////////////////////////////////////////////////////////
// synObject displays
//////////////////////////////////////////////////////////////////////
class objGLDisplay : public objDisplay {
 protected:
  objGLDisplay(void *O, synGLDisplay *SynDisp) : objDisplay(O, SynDisp) {
    listID = 0;
  }

 public:
  unsigned long listID;

  MAKE_ABSTRACT_COVER_FUNCTIONS(objGLDisplay);
  DECLARE_PARENT_CLASS(objDisplay);

  virtual int makeDisplay(void) { return 1; }
  synGLDisplay *disp(void) { return (synGLDisplay *)synDisp; }
};

class payloadGLDisplay : public objGLDisplay {
 public:
  payload *p;
  int useLowDetail;
  tmatrix centerOffset, xform;

  MAKE_COVER_FUNCTIONS_NO_CONS(payloadGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);

  payloadGLDisplay(payload *p, synGLDisplay *synDisp);
  ~payloadGLDisplay(void);

  virtual int makeDisplay(void);
  virtual int updateAndDraw(void);

  void makeMPolyDisplay(std::vector<mpoly *> *mpolyList);
};

class mpolyGLDisplay : public objGLDisplay {
 public:
  mpoly *p;

  MAKE_COVER_FUNCTIONS_NO_CONS(polyObstacleGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);

  mpolyGLDisplay(mpoly *P, synGLDisplay *synDisp);
  ~mpolyGLDisplay(void);

  virtual int makeDisplay(void);
  virtual int updateAndDraw(void);
};

class tetherGLDisplay : public objGLDisplay {
 public:
  tetherConstraint *t;

  MAKE_COVER_FUNCTIONS_NO_CONS(tetherGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);

  tetherGLDisplay(tetherConstraint *t, synGLDisplay *synDisp);

  virtual int updateAndDraw(void);
};

class pathGLDisplay : public objGLDisplay {
 public:
  path *p;

  MAKE_COVER_FUNCTIONS_NO_CONS(pathGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);

  pathGLDisplay(path *p, synGLDisplay *synDisp);
  ~pathGLDisplay(void);

  virtual int updateAndDraw(void);
};

class pointGLDisplay : public objGLDisplay {
 public:
  triple *pts;
  triple *colors;
  int n;
  typedef enum { NONE, SINGLE, INDEXED } colorMode;
  colorMode mode;

  MAKE_COVER_FUNCTIONS_NO_CONS(pointGLDisplay);
  DECLARE_PARENT_CLASS(objGLDisplay);

  pointGLDisplay(triple *Pts, triple *Color, int N, colorMode Mode,
                 synGLDisplay *synDisp);

  ~pointGLDisplay(void) {
    pts = NULL;
    colors = NULL;
    n = 0;
    mode = pointGLDisplay::NONE;
  }

  void setPoints(triple *Pts, triple *Color, int N, colorMode Mode) {
    pts = Pts;
    colors = Color;
    n = N;
    mode = Mode;
  }

  virtual int updateAndDraw(void);
};

#endif /* INCsynGLDisp_h */
