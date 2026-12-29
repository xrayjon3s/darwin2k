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
//   $Id: synIvDisp.h,v 1.8 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: synIvDisp.h,v $
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsynIvDisp_h
#define INCsynIvDisp_h

#ifdef D2K_INTERNAL
#include <synDisp.h>
#else
#include <darwin2k/synDisp.h>
#endif

#define link __IVLINK
#include <Inventor/Xt/SoXtComponent.h>
#include <Inventor/Xt/SoXt.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/SbColor.h>
#undef link

class tmatrix;
class linkDisplay;
class SoXtExaminerViewer;
class SoOffscreenRenderer;
class SoGroup;
class SoSeparator;
class SoSelection;
class SoMaterial;
class SoMaterialBinding;
class SoLightModel;
class SoPerspectiveCamera;
class SoShapeHints;
class SoDrawStyle;
class SoTransform;
class SoTranslation;
class SoCoordinate3;
class SoNormal;
class SoNormalBinding;
class SoFaceSet;
class SoIndexedFaceSet;
class SoLineSet;
class SoPointSet;
class SoEventCallback;

class payload;
class planarObstacle;
class path;
class polyhedronObstacle;
class link;

class synIvViewpoint {
 public:
  int saved;
  int viewportMapping;
  SbVec3f position;
  SbRotation orientation;
  float aspectRatio;
  float nearDistance;
  float farDistance;
  float focalDistance;
  SbVec2s widgetSize;
  float heightAngle;
};

class synIvDisplay : public synDisplay {
 public:
  ptrList *linkDisplays;

  // Display stuff
  SoSeparator *scene;
  SoPerspectiveCamera *camera;
  SoGroup *setup;
  SoDrawStyle *drawStyle;
  SoLightModel *lightModel;
  SoShapeHints *shapeHints;
  SoMaterial *defaultMaterial;
  SoMaterialBinding *defaultMaterialBinding;
  SoXtExaminerViewer *viewer;
  Display *x_display; /* Xt display */
  Screen *x_screen;   /* Xt screen */
  Widget x_window;    /* Xt window */
  XtAppContext x_app; /* Xt application context */
  const char *name;
  SoXtComponentCB *closeCBFunc;
  void *closeCBData;
  SoOffscreenRenderer *renderer;
  synIvViewpoint viewpoint;
  SbColor background;
  int showWorldAxes;
  int lowDetailDisplay;
  SbVec2s widgetSize;

  int _updateDisplay;

  MAKE_COVER_FUNCTIONS_NO_CONS(synIvDisplay);
  DECLARE_PARENT_CLASS(synDisplay);

  synIvDisplay(d2kSimulator *ev = NULL, int xsize = -1, int ysize = -1,
               const char *name = "Evaluator Display");
  ~synIvDisplay(void);

  linkDisplay *getLinkDisplay(int i) {
    return (linkDisplay *)(linkDisplays->list[i]);
  }

  virtual void addCfg(configuration *cfg,
                      enum axesDisplayType showAxes = synDisplay::NONE);
  virtual void removeCfg(configuration *cfg);

  void destroyDisplays(void);
  void destroyDisplay(linkDisplay *bd);

  void print(const char *fname);
  void updatePositions(void);
  void drawScene(void);
  void addWorldAxes(void);
  void setCloseCallback(SoXtComponentCB *func, void *data = NULL);
  void handleXEvents(void);
  void updateDisplay(void);
  int paused(void) { return _paused; }
  void showConnectors(enum axesDisplayType showAxes) {}
  int setSize(int xsize, int ysize);
  static void keypressCB(void *userData, SoEventCallback *eventCB);
  void resetViewpoint(void);

  void renderFramesToFiles(const char *BaseName, int startingFrame = 0);
  void stopFileRendering(void);
  int saveFrame(const char *filename, int saveRange = 0);
  void saveViewpoint(void);
  int restoreViewpoint(void);
  void printViewpoint(FILE *fp);
  void parseDisplayVariables(paramParser *p);
  virtual void viewAll(void);
};

class linkDisplay {
 public:
  synIvDisplay *synDisp;
  link *b;
  SoIndexedFaceSet *faceSet;
  SoCoordinate3 *coords;
  SoSeparator *separator;
  SoSeparator *axesSep;
  SoMaterial *material;
  SoMaterialBinding *materialBinding;
  SoTransform *transform;
  SoTranslation *centerOffset;
  configuration *cfg;

  linkDisplay(configuration *cfg, link *b, synIvDisplay *synDisp);
  ~linkDisplay(void);

  int makeDisplay(
      enum synIvDisplay::axesDisplayType showAxes = synIvDisplay::NONE,
      int useLowDetail = 0);
  void makeMPolyDisplay(ptrList *mpolyList);

  void updatePosition(void);
  void adjustPoseForCenter(void);
};

//////////////////////////////////////////////////////////////////////
//
// objIvDisplay
//
//////////////////////////////////////////////////////////////////////
class objIvDisplay : public objDisplay {
 protected:
  objIvDisplay(synObject *O, synIvDisplay *SynDisp) : objDisplay(O, SynDisp) {
    sep = NULL;
  }

 public:
  MAKE_ABSTRACT_COVER_FUNCTIONS(objIvDisplay);
  DECLARE_PARENT_CLASS(objDisplay);

  SoSeparator *sep;
  SoCoordinate3 *coords;
  SoMaterial *material;
  SoMaterialBinding *materialBinding;

  ~objIvDisplay(void);
  virtual int updateAndDraw(void) { return 1; }
  synIvDisplay *disp(void) { return (synIvDisplay *)synDisp; }
};

class payloadDisplay : public objIvDisplay {
 public:
  payload *p;
  SoIndexedFaceSet *faceSet;
  SoSeparator *separator;
  SoSeparator *axesSep;
  SoTransform *transform;
  SoTranslation *centerOffset;

  MAKE_COVER_FUNCTIONS_NO_CONS(payloadDisplay);
  DECLARE_PARENT_CLASS(objIvDisplay);

  payloadDisplay(payload *p, synIvDisplay *synDisp);
  int makeDisplay(void);
  void makeMPolyDisplay(ptrList *mpolyList);
  int updateAndDraw(void);
};

class obstacleDisplay : public objIvDisplay {
 public:
  SoIndexedFaceSet *faceSet;

  MAKE_COVER_FUNCTIONS_NO_CONS(obstacleDisplay);
  DECLARE_PARENT_CLASS(objIvDisplay);

  obstacleDisplay(planarObstacle *o, synIvDisplay *synDisp);
};

class polyObstacleDisplay : public objIvDisplay {
 public:
  SoIndexedFaceSet *faceSet;
  SoShapeHints *shapeHints;
  polyhedronObstacle *p;

  MAKE_COVER_FUNCTIONS_NO_CONS(polyObstacleDisplay);
  DECLARE_PARENT_CLASS(objIvDisplay);

  polyObstacleDisplay(polyhedronObstacle *o, synIvDisplay *synDisp);

  virtual int makeDisplay(void);
};

class pointDisplay : public objIvDisplay {
 public:
  toolModule *tool;
  endPointRec *endPt;

  SoCoordinate3 *coords;
  SoPointSet *pointSet;
  SoMaterial *material;
  double distThresh;
  triple lastPoint;

  MAKE_COVER_FUNCTIONS_NO_CONS(pointDisplay);
  DECLARE_PARENT_CLASS(objIvDisplay);

  pointDisplay(toolModule *tool, endPointRec *EndPt, synIvDisplay *SynDisp);

  int updateAndDraw(void);
};

class pathDisplay : public objIvDisplay {
 public:
  SoCoordinate3 *coords;
  SoLineSet *lineSet;
  SoPointSet *pointSet;
  SoDrawStyle *style;
  SoMaterial *material;
  path *p;

  MAKE_COVER_FUNCTIONS_NO_CONS(pathDisplay);
  DECLARE_PARENT_CLASS(objIvDisplay);

  pathDisplay(path *P, synIvDisplay *SynDisp);

  void setPath(path *P);
  int updateAndDraw(void);
};

SoSeparator *addAxes2(SoSeparator *parent, const double col[3],
                      const tmatrix &m, double len);

#endif /* INCsynIvDisp_h */
