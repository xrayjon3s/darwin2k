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
//   $Id: synIvDisp.cxx,v 1.14 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: synIvDisp.cxx,v $
//   Revision 1.14  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <ctype.h>
#include <dyno.h>
#include <obstacles.h>
#include <payload.h>
#include <path.h>
#include <paramParser.h>
#include <d2kSimulator.h>
#include <collision.h>

#ifdef SO_INFO
// clash btw synObject SO_INFO and some inventor symbol, apparently
#undef SO_INFO
#endif

#include <synIvDisp.h>

DEFINE_CLASS_ID(synIvDisplay);
DEFINE_CLASS_ID(objIvDisplay);
DEFINE_CLASS_ID(payloadDisplay);
DEFINE_CLASS_ID(pathDisplay);
DEFINE_CLASS_ID(pointDisplay);
DEFINE_CLASS_ID(obstacleDisplay);
DEFINE_CLASS_ID(polyObstacleDisplay);

#include <Inventor/SoDB.h>
#include <Inventor/Xt/viewers/SoXtExaminerViewer.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/nodes/SoSelection.h>
#include <Inventor/nodes/SoNormal.h>
#include <Inventor/nodes/SoNormalBinding.h>
#include <Inventor/nodes/SoCamera.h>
#include <Inventor/nodes/SoGroup.h>
#include <Inventor/nodes/SoMaterial.h>
#include <Inventor/nodes/SoMaterialBinding.h>
#include <Inventor/nodes/SoLightModel.h>
#include <Inventor/nodes/SoFont.h>
#include <Inventor/nodes/SoText2.h>
#include <Inventor/nodes/SoTranslation.h>
#include <Inventor/nodes/SoLineSet.h>
#include <Inventor/nodes/SoPointSet.h>
#include <Inventor/nodes/SoPerspectiveCamera.h>
#include <Inventor/nodes/SoShapeHints.h>
#include <Inventor/nodes/SoDrawStyle.h>
#include <Inventor/nodes/SoTransform.h>
#include <Inventor/nodes/SoIndexedFaceSet.h>
#include <Inventor/nodes/SoIndexedFaceSet.h>
#include <Inventor/nodes/SoCoordinate3.h>
#include <Inventor/SoOutput.h>
#include <Inventor/SoOffscreenRenderer.h>
#include <Inventor/actions/SoWriteAction.h>
#include <Inventor/events/SoKeyboardEvent.h>
#include <Inventor/nodes/SoEventCallback.h>

synIvDisplay::synIvDisplay(d2kSimulator *Ev, int Xsize, int Ysize,
                           const char *Name)
    : synDisplay(Ev, Xsize, Ysize) {
  name = Name;
  widgetSize = SbVec2s(xsize, ysize);

  _updateDisplay = false;
  SoDB::init();
  scene = new SoSeparator();
  scene->ref();

  camera = new SoPerspectiveCamera;
  scene->addChild(camera);

  setup = new SoGroup();
  scene->addChild(setup);

  linkDisplays = new ptrList;

  drawStyle = new SoDrawStyle();
  lightModel = new SoLightModel();
  shapeHints = new SoShapeHints();
  defaultMaterial = new SoMaterial();
  defaultMaterial->diffuseColor.setNum(1);
  defaultMaterial->ambientColor.setNum(1);
  defaultMaterial->specularColor.setNum(1);
  defaultMaterialBinding = new SoMaterialBinding();

  setup->addChild(drawStyle);
  setup->addChild(lightModel);
  setup->addChild(shapeHints);
  setup->addChild(defaultMaterial);
  setup->addChild(defaultMaterialBinding);

  drawStyle->style = SoDrawStyle::FILLED;
  drawStyle->lineWidth = 0.0;
  drawStyle->pointSize = 0.0;

  lightModel->model = SoLightModel::PHONG;

  shapeHints->faceType = SoShapeHints::CONVEX;
  shapeHints->vertexOrdering = SoShapeHints::COUNTERCLOCKWISE;
  shapeHints->shapeType = SoShapeHints::SOLID;

  background[0] = background[1] = background[2] = 0;
  defaultMaterial->diffuseColor.setValue(0.7, 0.7, 1.0);
  // defaultMaterial->ambientColor.setValue(0.5, 0.5, 0.5);
  // defaultMaterial->specularColor.setValue(1.0, 1.0, 1.0);

  defaultMaterialBinding->value = SoMaterialBinding::OVERALL;

  x_display = NULL;
  x_screen = NULL;
  x_window = 0;
  viewer = NULL;
  closeCBFunc = NULL;
  closeCBData = NULL;

  //
  // add keyboard handler for pause events
  //
  SoEventCallback *myEventCB = new SoEventCallback;
  myEventCB->addEventCallback(SoKeyboardEvent::getClassTypeId(), keypressCB,
                              this);
  scene->addChild(myEventCB);
  _paused = 0;

  recording = 0;
  renderer = NULL;
  baseFileName = NULL;
  frameCount = 0;
  viewpoint.saved = 0;
  showWorldAxes = 0;
  lowDetailDisplay = 0;
}

synIvDisplay::~synIvDisplay(void) {
  for (int i = 0; i < linkDisplays->n; i++) {
    delete getLinkDisplay(i);
  }
  delete linkDisplays;

  if (scene) scene->unref();
  if (renderer) delete renderer;
}

void synIvDisplay::saveViewpoint(void) {
  viewpoint.viewportMapping = camera->viewportMapping.getValue();
  viewpoint.position = camera->position.getValue();
  viewpoint.orientation = camera->orientation.getValue();
  viewpoint.aspectRatio = camera->aspectRatio.getValue();
  viewpoint.nearDistance = camera->nearDistance.getValue();
  viewpoint.farDistance = camera->farDistance.getValue();
  viewpoint.focalDistance = camera->focalDistance.getValue();
  viewpoint.heightAngle = camera->heightAngle.getValue();

  widgetSize = viewer->getSize();
  viewpoint.widgetSize = widgetSize;
  viewpoint.saved = 1;
}

int synIvDisplay::restoreViewpoint(void) {
  if (!viewpoint.saved) {
    drawScene();
    viewer->viewAll();
    return 0;
  }

  widgetSize = viewpoint.widgetSize;
  if (x_window) viewer->setSize(widgetSize);

  camera->viewportMapping = viewpoint.viewportMapping;
  camera->position = viewpoint.position;
  camera->orientation = viewpoint.orientation;
  camera->aspectRatio = viewpoint.aspectRatio;
  camera->nearDistance = viewpoint.nearDistance;
  camera->farDistance = viewpoint.farDistance;
  camera->focalDistance = viewpoint.focalDistance;
  camera->heightAngle = viewpoint.heightAngle;

  drawScene();

  return 1;
}

void synIvDisplay::printViewpoint(FILE *fp) {
  if (!viewpoint.saved) saveViewpoint();
  fprintf(fp, "int VPreadParams = 1;\n");
  fprintf(fp, "int VPviewportMapping = %d;\n", viewpoint.viewportMapping);
  fprintf(fp, "int VPwidgetSizeX = %d;\n", viewpoint.widgetSize[0]);
  fprintf(fp, "int VPwidgetSizeY = %d;\n", viewpoint.widgetSize[1]);
  fprintf(fp, "float VPpositionX = %g;\n", viewpoint.position[0]);
  fprintf(fp, "float VPpositionY = %g;\n", viewpoint.position[1]);
  fprintf(fp, "float VPpositionZ = %g;\n", viewpoint.position[2]);

  float r = 0, i = 0, j = 0, k = 0;
  viewpoint.orientation.getValue(r, i, j, k);
  fprintf(fp, "float VPorientationR = %g;\n", r);
  fprintf(fp, "float VPorientationI = %g;\n", i);
  fprintf(fp, "float VPorientationJ = %g;\n", j);
  fprintf(fp, "float VPorientationK = %g;\n", k);
  fprintf(fp, "float VPaspectRatio = %g;\n", viewpoint.aspectRatio);
  fprintf(fp, "float VPnearDistance = %g;\n", viewpoint.nearDistance);
  fprintf(fp, "float VPfarDistance = %g;\n", viewpoint.farDistance);
  fprintf(fp, "float VPfocalDistance = %g;\n", viewpoint.focalDistance);
  fprintf(fp, "float VPheightAngle = %g;\n", viewpoint.heightAngle);
}

void synIvDisplay::viewAll(void) {
  if (!viewer) drawScene();
  viewer->viewAll();
}

void synIvDisplay::parseDisplayVariables(paramParser *p) {
  if (!p->pushContext("synIvDisplay")) return;
  int VPreadParams = 0;

  synDisplay::parseDisplayVariables(p);

  p->QGET_INT(VPreadParams);
  p->QGET_INT(showWorldAxes);
  p->QGET_INT(lowDetailDisplay);

  float backgroundR = background[0], backgroundG = background[1],
        backgroundB = background[2];

  p->QGET_FLOAT(backgroundR);
  p->QGET_FLOAT(backgroundG);
  p->QGET_FLOAT(backgroundB);
  background = SbColor(backgroundR, backgroundG, backgroundB);
  if (viewer) {
    viewer->setBackgroundColor(background);
  }

  if (VPreadParams) {
    float x, y, z;
    int successful = 1;
    successful &= p->getInt("VPviewportMapping", viewpoint.viewportMapping);
    successful &= p->getFloat("VPpositionX", x);
    viewpoint.position[0] = x;
    successful &= p->getFloat("VPpositionY", y);
    viewpoint.position[1] = y;
    successful &= p->getFloat("VPpositionZ", z);
    viewpoint.position[2] = z;

    successful &= p->getFloat("VPaspectRatio", viewpoint.aspectRatio);
    successful &= p->getFloat("VPnearDistance", viewpoint.nearDistance);
    successful &= p->getFloat("VPfarDistance", viewpoint.farDistance);
    successful &= p->getFloat("VPfocalDistance", viewpoint.focalDistance);
    successful &= p->getFloat("VPheightAngle", viewpoint.heightAngle);

    float r, i, j, k;
    if (p->getFloat("VPorientationR", r)) {
      successful &= p->getFloat("VPorientationI", i);
      successful &= p->getFloat("VPorientationJ", j);
      successful &= p->getFloat("VPorientationK", k);
      viewpoint.orientation.setValue(r, i, j, k);
    } else {
      successful &= p->getFloat("VPaxisX", x);
      successful &= p->getFloat("VPaxisY", y);
      successful &= p->getFloat("VPaxisZ", z);
      successful &= p->getFloat("VPangle", r);
      viewpoint.orientation.setValue(SbVec3f(x, y, z), r);
    }

    int xi, yi;
    successful &= p->getInt("VPwidgetSizeX", xi);
    successful &= p->getInt("VPwidgetSizeY", yi);
    if (successful) {
      viewpoint.widgetSize.setValue(xi, yi);
      viewpoint.saved = 1;
      printViewpoint(stdout);
    } else
      viewpoint.saved = 0;
  } else
    viewpoint.saved = 0;
  p->popContext();
}

void synIvDisplay::renderFramesToFiles(const char *BaseName,
                                       int startingFrame) {
  baseFileName = BaseName;
  recording = 1;
  frameCount = startingFrame;
}

void synIvDisplay::stopFileRendering(void) {
  recording = 0;
  delete renderer;
  renderer = NULL;
}

int synIvDisplay::saveFrame(const char *filename, int saveRange) {
  char fname[200];
  char fnum[10];

  if (!renderer) {
    renderer = new SoOffscreenRenderer(viewer->getViewportRegion());
    renderer->setComponents(SoOffscreenRenderer::RGB);
    if (viewer) {
      renderer->setBackgroundColor(viewer->getBackgroundColor());
    } else {
      renderer->setBackgroundColor(background);
    }
  }
  renderer->render(scene);

  if (filename == NULL) {
    sprintf(fnum, "%5d", frameCount);
    for (int i = 0; i < 5; i++) {
      if (fnum[i] == ' ') {
        fnum[i] = '0';
      }
    }
    if (baseFileName == NULL) {
      sprintf(fname, "syn%s.rgb", fnum);
    } else {
      sprintf(fname, "%s%s.rgb", baseFileName, fnum);
    }
    filename = fname;
    frameCount++;
  } else if (!strstr(filename, ".rgb")) {
    sprintf(fname, "%s.rgb", filename);
    filename = fname;
  }

  FILE *fp = fopen(filename, "w");
  if (!fp) {
    if (synIvDispVerboseLevel >= SO_ERRORS) {
      logError("synIvDisplay::saveFrame");
      logPrintf("  couldn't open file %s for output.\n", filename);
    }
    return 0;
  }
  if (synIvDispVerboseLevel >= SO_WARNINGS) {
    logPrintf("wrote image %s\n", filename);
  }
  renderer->writeToRGB(fp);
  fclose(fp);

  if (saveRange) {
    logWarning("synIvDisplay::saveFrame");
    logPrintf("  Saving range images is not supported\n");
  }
  return 1;
}

void synIvDisplay::setCloseCallback(SoXtComponentCB *func, void *data) {
  closeCBFunc = func;
  closeCBData = data;
  if (viewer) viewer->setWindowCloseCallback(func, data);
}

void synIvDisplay::updatePositions(void) {
  int i;

  for (i = 0; i < linkDisplays->n; i++) {
    getLinkDisplay(i)->updatePosition();
  }

  checkObjDisplays();

  for (i = 0; i < objDisplays->n; i++) {
    getObjDisplay(i)->updateAndDraw();
  }
}

void synIvDisplay::drawScene(void) {
  if (!x_window) {
    if (synIvDispVerboseLevel >= SO_INFO) {
      logPrintf("Initializing X window.\n");
    }
    x_window = SoXt::init(name);
    x_display = XtDisplay(x_window);
    x_screen = XtScreen(x_window);
    x_app = SoXt::getAppContext();

    if (synIvDispVerboseLevel >= SO_INFO) {
      logPrintf("Initializing viewer.\n");
    }
    viewer = new SoXtExaminerViewer(x_window);
    viewer->setAnimationEnabled(0);
    viewer->setSceneGraph(scene);
    viewer->setTitle(name);
    viewer->setSeekTime(1.0);
    viewer->setBackgroundColor(background);

    if (widgetSize[0] > 0 && widgetSize[1] > 0) {
      viewer->setSize(widgetSize);
    }

    SoXt::show(x_window);
    viewer->show();

    widgetSize = viewer->getSize();

    if (closeCBFunc) {
      viewer->setWindowCloseCallback(closeCBFunc, closeCBData);
    }
    if (viewpoint.saved) restoreViewpoint();
  }
  updatePositions();
  viewer->render();
  viewer->show();
  if (recording) saveFrame(NULL);
}

int synIvDisplay::setSize(int x, int y) {
  widgetSize[0] = x;
  widgetSize[1] = y;
  if (viewer) {
    viewer->setSize(widgetSize);
    widgetSize = viewer->getSize();
    updateDisplay();
  }
  return 1;
}

void synIvDisplay::resetViewpoint(void) {
  if (viewpoint.saved)
    restoreViewpoint();
  else
    viewer->viewAll();
}

void synIvDisplay::print(const char *fname) {
  SoWriteAction outAction;

  outAction.getOutput()->openFile(fname);
  outAction.getOutput()->setBinary(false);
  outAction.apply(scene);
  outAction.getOutput()->closeFile();
}

void synIvDisplay::addWorldAxes(void) {
  tmatrix ident;
  double purple[] = {1.0, 0.1, 0.8};

  addAxes2(scene, purple, ident, 0.5);
}

void synIvDisplay::addCfg(configuration *cfg, enum axesDisplayType ShowAxes) {
  for (int i = 0; i < cfg->mech->links->n; i++) {
    link *l = cfg->mech->getLink(i);
    linkDisplay *ld = new linkDisplay(cfg, l, this);
    linkDisplays->addPtr(ld);
    ld->makeDisplay(ShowAxes, lowDetailDisplay);
  }
}

void synIvDisplay::removeCfg(configuration *cfg) {
  for (int i = 0; i < linkDisplays->n; i++) {
    linkDisplay *ld = getLinkDisplay(i);
    if (ld->cfg == cfg) destroyDisplay(ld);
    i--;
  }
}

void synIvDisplay::destroyDisplay(linkDisplay *bd) {
  scene->removeChild(bd->separator);
  linkDisplays->removePtr(bd);
  bd->synDisp = NULL;

  delete bd;
}

void synIvDisplay::handleXEvents(void) {
  // okay, this doesn't technically belong here, but i don't feel like
  // writing another generic event-handler function

  while (XPending(SoXt::getDisplay())) {
    XEvent event;
    SoXt::nextEvent(SoXt::getAppContext(), &event);
    SoXt::dispatchEvent(&event);
  }
}

void synIvDisplay::updateDisplay(void) {
  drawScene();
  do {
    handleXEvents();
  } while (_paused);
}

void synIvDisplay::keypressCB(void *userData, SoEventCallback *eventCB) {
  synIvDisplay *synDisp = (synIvDisplay *)userData;
  const SoEvent *event = eventCB->getEvent();

  if (SO_KEY_PRESS_EVENT(event, P)) {
    synDisp->_paused = 1 - synDisp->_paused;
    logPrintf("paused: %d\n", synDisp->_paused);
  }
  if (SO_KEY_PRESS_EVENT(event, S)) {
    synDisp->print("syn.iv");
    logPrintf("wrote syn.iv");
  }
  if (SO_KEY_PRESS_EVENT(event, W)) {
    synDisp->saveFrame(NULL);
  }
}

//////////////////////////////////////////////////////////////////////
//
// linkDisplay
//
//////////////////////////////////////////////////////////////////////
linkDisplay::linkDisplay(configuration *cfg, link *rb, synIvDisplay *SynDisp) {
  separator = NULL;
  transform = NULL;
  material = NULL;
  materialBinding = NULL;
  axesSep = NULL;
  centerOffset = NULL;

  synDisp = SynDisp;

  b = rb;
}

linkDisplay::~linkDisplay(void) {
  if (synDisp) {
    synDisp->destroyDisplay(this);
  }
  // if (separator) separator->unref();
}

// traverses the body's shape graph and adds Inventor representations to
// the body's scene graph.
int linkDisplay::makeDisplay(enum synIvDisplay::axesDisplayType showAxes,
                             int useLowDetail) {
  double red[3] = {1, 0.1, 0.1};
  double green[3] = {0.1, 1, 0.1};
  double blue[3] = {0.1, 0.1, 1};
  double purple[3] = {0.7, 0.2, 0.9};
  double yellow[3] = {1.0, 1.0, 0.2};

  if (separator) {
    if (synIvDispVerboseLevel >= SO_ERRORS) {
      logWarning("linkDisplay::makeDisplay");
      logPrintf("  linkDisplay for body %p has already been initialized.\n", b);
    }
    return 0;
  }

  separator = new SoSeparator;
  separator->ref();

  materialBinding = new SoMaterialBinding;
  materialBinding->value = SoMaterialBinding::PER_FACE_INDEXED;
  separator->addChild(materialBinding);

  material = new SoMaterial;
  material->diffuseColor.setNum(0);
  material->ambientColor.setNum(1);
  material->specularColor.setNum(1);
  material->ambientColor.setValue(0.4, 0.4, 0.4);
  material->specularColor.setValue(0.4, 0.4, 0.4);
  material->shininess.setValue(1.0);
  /*
  material->specularColor.setValue(1.0, 1.0, 1.0);
  material->shininess.setValue(0.0);
  */
  separator->addChild(material);

  /*
  if (++bodyCount % 2) {
    a = ambientColors[USEFUL_LIGHT_BLUE];
    d = diffuseColors[USEFUL_LIGHT_BLUE];
  } else {
    a = ambientColors[USEFUL_WHITE];
    d = diffuseColors[USEFUL_WHITE];
  }

  material->diffuseColor.setValue(d[0], d[1], d[2]);
  material->ambientColor.setValue(a[0], a[1], a[2]);
  */
  transform = new SoTransform;
  separator->addChild(transform);

  centerOffset = new SoTranslation;
  separator->addChild(centerOffset);

  coords = new SoCoordinate3;
  coords->point.setNum(0);
  separator->addChild(coords);

  faceSet = new SoIndexedFaceSet;
  separator->addChild(faceSet);
  faceSet->materialIndex.setNum(0);
  faceSet->coordIndex.setNum(0);

  if (useLowDetail && b->lpolyList) {
    makeMPolyDisplay(b->lpolyList);
  } else {
    makeMPolyDisplay(b->mpolyList);
  }
  centerOffset->translation.setValue(-b->com(0), -b->com(1), -b->com(2));

  synDisp->scene->addChild(separator);

  if (showAxes != synIvDisplay::NONE) {
    SoSeparator *axes;

    // create part connectors' axes
    // create used connectors' axes
    link *l = (link *)b;
    for (int i = 0; i < l->parts->n; i++) {
      part *p = l->getPart(i);
      for (int j = 0; j < p->connectors->n; j++) {
        connector *c = p->getConnector(j);
        if (showAxes & synIvDisplay::PARTS) {
          axes = addAxes2(separator, blue, p->toLink * c->frame, 0.2);
          synDisp->partAxes.addPtr(axes);
        }

        if (c->getConnection() && (showAxes & synIvDisplay::USED)) {
          switch (c->getConnection()->type) {
            case connection::RIGID:
              axes = addAxes2(separator, yellow, p->toLink * c->frame, 0.3);
              break;
            case connection::TRANSLATING:
              axes = addAxes2(separator, purple, p->toLink * c->frame, 0.3);
              break;
            case connection::ROTATING:
              axes = addAxes2(separator, red, p->toLink * c->frame, 0.3);
              break;
          }
          synDisp->usedAxes.addPtr(axes);
        }
        if (!c->getConnection() && (showAxes & synIvDisplay::FREE)) {
          SoSeparator *axes =
              addAxes2(separator, green, p->toLink * c->frame, 0.3);
          synDisp->freeAxes.addPtr(axes);
        }
      }
    }
  }

  return 1;
}

void makeMPolyDisplay(SoIndexedFaceSet *faceSet, SoCoordinate3 *coords,
                      SoMaterial *material, mpoly *mp) {
  int j, k;

  // polyStartIdx is the index of the starting point for this mpoly
  int polyStartIdx = coords->point.getNum();
  // matlStartIdx is the index of the material for this mpoly
  int matlStartIdx = material ? material->diffuseColor.getNum() : 0;

  if (material) {
    material->diffuseColor.set1Value(matlStartIdx, mp->color);
    // material->ambientColor.set1Value(matlStartIdx, mp->color);
  }

  // add the points for the poly
  for (j = 0; j < isize(mp->pts); j++) {
    triple &pt = mp->pts[j];
    coords->point.set1Value(coords->point.getNum(), pt(0), pt(1), pt(2));
  }

  // add face indices
  for (j = 0; j < isize(mp->faces); j++) {
    polyhedronFace *f = &mp->faces[j];

    for (k = 0; k < isize(f->indices); k++) {
      faceSet->coordIndex.set1Value(faceSet->coordIndex.getNum(),
                                    f->indices[k] + polyStartIdx);
    }
    faceSet->coordIndex.set1Value(faceSet->coordIndex.getNum(), -1);

    if (material) {
      // each face uses the same material
      faceSet->materialIndex.set1Value(faceSet->materialIndex.getNum(),
                                       matlStartIdx);
    }
  }
}

void linkDisplay::makeMPolyDisplay(ptrList *mpolyList) {
  mpoly *mp;
  int i;

  faceSet->coordIndex.setNum(0);
  faceSet->materialIndex.setNum(0);
  for (i = 0; i < mpolyList->n; i++) {
    mp = (mpoly *)(mpolyList->list[i]);
    ::makeMPolyDisplay(faceSet, coords, material, mp);
  }
}

void linkDisplay::updatePosition(void) {
  if (!separator) makeDisplay(synDisp->showAxes);
  transform->translation.setValue(b->x(0), b->x(1), b->x(2));
  transform->rotation.setValue(b->Q.i, b->Q.j, b->Q.k, b->Q.r);
}

SoSeparator *addAxes2(SoSeparator *parent, const double col[3],
                      const tmatrix &m, double len) {
  SoSeparator *newAxes;
  SoCoordinate3 *axesCoords; /* Axes coordinates */
  SoLineSet *axes;           /* Axes */
  float d[16];
  SoTransform *xform = new SoTransform;

  /*
   * Create a group for the axes
   */
  newAxes = new SoSeparator;

  SoMaterialBinding *axesBinding = new SoMaterialBinding;
  axesBinding->value = SoMaterialBinding::OVERALL;
  SoMaterial *axesMaterial = new SoMaterial;
  axesMaterial->diffuseColor.setNum(1);
  axesMaterial->diffuseColor.setValue(col[0], col[1], col[2]);
  // axesMaterial->ambientColor.setValue(col[0], col[1], col[2]);
  SoDrawStyle *axesStyle = new SoDrawStyle;
  axesStyle->lineWidth.setValue(4.0);

  m.dump(d);
  xform->setMatrix(SbMatrix(d[0], d[4], d[8], d[12], d[1], d[5], d[9], d[13],
                            d[2], d[6], d[10], d[14], d[3], d[7], d[11],
                            d[15]));

  /*
   * Create coordinates for axes
   */
  axesCoords = new SoCoordinate3;
  axesCoords->point.setNum(0);
  axes = new SoLineSet;
  axes->startIndex.setValue(0);

  axesCoords->point.set1Value(0, 0, 0, 0);
  axesCoords->point.set1Value(1, 0, 0, len);
  axesCoords->point.set1Value(2, 0, 0, 0);

  axesCoords->point.set1Value(3, 0, len, 0);
  axesCoords->point.set1Value(4, 0, 0, 0);

  axesCoords->point.set1Value(5, len, 0, 0);
  axesCoords->point.set1Value(6, 0, 0, 0);

  axes->numVertices.set1Value(0, 7);

  newAxes->addChild(xform);
  newAxes->addChild(axesBinding);
  newAxes->addChild(axesMaterial);
  newAxes->addChild(axesStyle);
  newAxes->addChild(axesCoords);
  newAxes->addChild(axes);
  parent->addChild(newAxes);

  char xlabel[40];
  char ylabel[40];
  char zlabel[40];

  // Font info
  SoFont *axesFont = new SoFont;
  axesFont->name.setValue("Times-Roman");
  axesFont->size.setValue(10.0);
  newAxes->addChild(axesFont);

  // X axis
  SoSeparator *xSep = new SoSeparator;
  newAxes->addChild(xSep);
  SoTranslation *xTran = new SoTranslation;
  SoText2 *xText = new SoText2;
  xTran->translation.setValue(1.1 * len, 0, 0);
  sprintf(xlabel, "X");
  xText->string = xlabel;
  xSep->addChild(xTran);
  xSep->addChild(xText);

  // Y axis
  SoSeparator *ySep = new SoSeparator;
  newAxes->addChild(ySep);
  SoTranslation *yTran = new SoTranslation;
  SoText2 *yText = new SoText2;
  yTran->translation.setValue(0, 1.1 * len, 0);
  sprintf(ylabel, "Y");
  yText->string = ylabel;
  ySep->addChild(yTran);
  ySep->addChild(yText);

  // Z axis
  SoSeparator *zSep = new SoSeparator;
  newAxes->addChild(zSep);
  SoTranslation *zTran = new SoTranslation;
  SoText2 *zText = new SoText2;
  zTran->translation.setValue(0, 0, 1.1 * len);
  sprintf(zlabel, "Z");
  zText->string = zlabel;
  zSep->addChild(zTran);
  zSep->addChild(zText);

  return newAxes;
}

objIvDisplay::~objIvDisplay(void) {
  if (sep) disp()->scene->removeChild(sep);
}

//////////////////////////////////////////////////////////////////////
// obstacleDisplay
//////////////////////////////////////////////////////////////////////
obstacleDisplay::obstacleDisplay(planarObstacle *o, synIvDisplay *SynDisp)
    : objIvDisplay(o, SynDisp) {
  int i;

  sep = new SoSeparator;
  faceSet = new SoIndexedFaceSet;
  coords = new SoCoordinate3;

  coords->point.setNum(2 * o->np);
  faceSet->coordIndex.setNum(7 * o->np + 2);
  faceSet->materialIndex.setNum(0);

  SoMaterial *material = new SoMaterial;
  material->diffuseColor.setNum(1);
  material->ambientColor.setNum(1);
  material->specularColor.setNum(1);
  material->diffuseColor.setValue(0.6, 0.6, 0.6);
  material->ambientColor.setValue(0.6, 0.6, 0.6);
  material->specularColor.setValue(0.4, 0.4, 0.4);
  material->shininess.setValue(0.0);
  sep->addChild(material);

  for (i = 0; i < o->np; i++) {
    coords->point.set1Value(2 * i, o->pts[i](0), o->pts[i](1), 0);
    coords->point.set1Value(2 * i + 1, o->pts[i](0), o->pts[i](1), o->h);
    faceSet->coordIndex.set1Value(5 * i, 2 * i);
    if (i != o->np - 1) {
      faceSet->coordIndex.set1Value(5 * i + 1, 2 * i + 2);
      faceSet->coordIndex.set1Value(5 * i + 2, 2 * i + 3);
    } else {
      faceSet->coordIndex.set1Value(5 * i + 1, 0);
      faceSet->coordIndex.set1Value(5 * i + 2, 1);
    }
    faceSet->coordIndex.set1Value(5 * i + 3, 2 * i + 1);
    faceSet->coordIndex.set1Value(5 * i + 4, SO_END_FACE_INDEX);
  }

  if (synIvDispVerboseLevel >= SO_DEBUG) {
    for (i = 0; i < coords->point.getNum(); i++) {
      logPrintf("%d (%f %f %f)\n", i, coords->point[i][0], coords->point[i][1],
                coords->point[i][2]);
    }
  }

  for (i = 0; i < o->np; i++) {
    faceSet->coordIndex.set1Value(5 * o->np + i, 2 * i + 1);
  }
  faceSet->coordIndex.set1Value(6 * o->np, SO_END_FACE_INDEX);
  for (i = o->np - 1; i >= 0; i--) {
    faceSet->coordIndex.set1Value(6 * o->np + i + 1, 2 * i);
  }
  faceSet->coordIndex.set1Value(7 * o->np + 1, SO_END_FACE_INDEX);

  if (synIvDispVerboseLevel >= SO_DEBUG) {
    for (i = 0; i < faceSet->coordIndex.getNum(); i++) {
      if (faceSet->coordIndex[i] == SO_END_FACE_INDEX) {
        logPrintf("\n");
      } else
        logPrintf("%d ", faceSet->coordIndex[i]);
    }
  }
  sep->addChild(coords);
  sep->addChild(faceSet);
  disp()->scene->addChild(sep);
}

//////////////////////////////////////////////////////////////////////
// polyObstacleDisplay
//////////////////////////////////////////////////////////////////////
polyObstacleDisplay::polyObstacleDisplay(polyhedronObstacle *P,
                                         synIvDisplay *SynDisp)
    : objIvDisplay(P, SynDisp) {
  p = P;

  sep = NULL;
  faceSet = NULL;
  coords = NULL;
}

int polyObstacleDisplay::makeDisplay(void) {
  dirty = 0;
  if (sep) return 1;

  sep = new SoSeparator;

  shapeHints = new SoShapeHints;

  shapeHints->faceType = SoShapeHints::CONVEX;
  shapeHints->vertexOrdering = SoShapeHints::UNKNOWN_ORDERING;
  shapeHints->shapeType = SoShapeHints::UNKNOWN_SHAPE_TYPE;

  sep->addChild(shapeHints);

  SoMaterial *material = new SoMaterial;
  material->diffuseColor.setNum(1);
  material->ambientColor.setNum(1);
  material->specularColor.setNum(1);
  material->diffuseColor.setValue(p->p->color);
  material->ambientColor.setValue(0.2, 0.2, 0.2);
  material->specularColor.setValue(0.0, 0.0, 0.0);
  material->shininess.setValue(0.0);
  sep->addChild(material);

  coords = new SoCoordinate3;
  coords->point.setNum(0);
  sep->addChild(coords);

  faceSet = new SoIndexedFaceSet;
  faceSet->coordIndex.setNum(0);
  faceSet->materialIndex.setNum(0);
  sep->addChild(faceSet);

  makeMPolyDisplay(faceSet, coords, NULL, p->p);

  disp()->scene->addChild(sep);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// payloadDisplay
//////////////////////////////////////////////////////////////////////
payloadDisplay::payloadDisplay(payload *P, synIvDisplay *SynDisp)
    : objIvDisplay(P, SynDisp) {
  p = P;
}

void payloadDisplay::makeMPolyDisplay(ptrList *mpolyList) {
  mpoly *mp;
  int i;

  faceSet->coordIndex.setNum(0);
  faceSet->materialIndex.setNum(0);
  for (i = 0; i < mpolyList->n; i++) {
    mp = (mpoly *)(mpolyList->list[i]);
    ::makeMPolyDisplay(faceSet, coords, material, mp);
  }
}

int payloadDisplay::makeDisplay(void) {
  int useLowDetail = 0;
  dirty = 0;

  if (sep) return 1;
  sep = new SoSeparator;

  SoShapeHints *shapeHints = new SoShapeHints;

  shapeHints->faceType = SoShapeHints::CONVEX;
  shapeHints->vertexOrdering = SoShapeHints::COUNTERCLOCKWISE;
  shapeHints->shapeType = SoShapeHints::UNKNOWN_SHAPE_TYPE;
  sep->addChild(shapeHints);

  materialBinding = new SoMaterialBinding;
  materialBinding->value = SoMaterialBinding::PER_FACE_INDEXED;
  sep->addChild(materialBinding);

  material = new SoMaterial;
  material->diffuseColor.setNum(0);
  material->ambientColor.setNum(1);
  material->specularColor.setNum(1);
  material->ambientColor.setValue(0.4, 0.4, 0.4);
  material->specularColor.setValue(0.4, 0.4, 0.4);
  material->shininess.setValue(1.0);

  sep->addChild(material);

  transform = new SoTransform;
  sep->addChild(transform);

  centerOffset = new SoTranslation;
  sep->addChild(centerOffset);

  coords = new SoCoordinate3;
  coords->point.setNum(0);
  sep->addChild(coords);

  faceSet = new SoIndexedFaceSet;
  sep->addChild(faceSet);
  faceSet->materialIndex.setNum(0);
  faceSet->coordIndex.setNum(0);

  if (useLowDetail && p->l->lpolyList) {
    makeMPolyDisplay(p->l->lpolyList);
  } else {
    makeMPolyDisplay(p->l->mpolyList);
  }
  centerOffset->translation.setValue(-p->l->com(0), -p->l->com(1),
                                     -p->l->com(2));

  disp()->scene->addChild(sep);

  return 1;
}

int payloadDisplay::updateAndDraw(void) {
  link *b = p->l;
  transform->translation.setValue(b->x(0), b->x(1), b->x(2));
  transform->rotation.setValue(b->Q.i, b->Q.j, b->Q.k, b->Q.r);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// pointDisplay
//////////////////////////////////////////////////////////////////////
pointDisplay::pointDisplay(toolModule *m, endPointRec *EndPt,
                           synIvDisplay *SynDisp)
    : objIvDisplay(m, SynDisp) {
  tool = m;
  endPt = EndPt;

  sep = new SoSeparator;
  coords = new SoCoordinate3;
  pointSet = new SoPointSet;
  material = new SoMaterial;

  sep->addChild(material);
  sep->addChild(coords);
  sep->addChild(pointSet);

  material->diffuseColor.setValue(1.0, 0.0, 0.0);
  pointSet->startIndex = 0;
  pointSet->numPoints = 0;

  coords->point.setNum(100);
  distThresh = 0.0005;
  lastPoint = 0;

  disp()->scene->addChild(sep);
  dirty = 0;
}

int pointDisplay::updateAndDraw(void) {
  triple &newPt = endPt->xworld;
  if (abs(newPt - lastPoint) > distThresh) {
    int n = pointSet->numPoints.getValue();
    if (pointSet->numPoints.getValue() >= n) {
      coords->point.setNum(2 * pointSet->numPoints.getValue());
    }
    coords->point.set1Value(n, endPt->xworld(0), endPt->xworld(1),
                            endPt->xworld(2));
    pointSet->numPoints = n + 1;
    lastPoint = newPt;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
// pathDisplay
//////////////////////////////////////////////////////////////////////
pathDisplay::pathDisplay(path *P, synIvDisplay *SynDisp)
    : objIvDisplay(P, SynDisp) {
  sep = new SoSeparator;
  coords = new SoCoordinate3;
  lineSet = new SoLineSet;
  material = new SoMaterial;
  style = new SoDrawStyle;
  pointSet = new SoPointSet;
  p = P;

  sep->addChild(material);
  sep->addChild(coords);
  sep->addChild(lineSet);
  sep->addChild(style);
  sep->addChild(pointSet);

  material->diffuseColor.setValue(1.0, 0.8, 0.0);
  material->ambientColor.setValue(1.0, 0.8, 0.0);
  lineSet->startIndex = 0;
  lineSet->numVertices = 0;

  pointSet->startIndex = 0;
  pointSet->vertexProperty = coords;

  style->pointSize = 4;
  style->lineWidth = 2;

  if (p) setPath(p);
  disp()->scene->addChild(sep);
  dirty = 0;
}

void pathDisplay::setPath(path *P) {
  p = P;
  coords->point.setNum(p->np);
  lineSet->numVertices = p->np;
  pointSet->numPoints = p->np;

  updateAndDraw();
}

int pathDisplay::updateAndDraw(void) {
  triple t;
  quaternion q;

  if (p->active) {
    if (p->np != coords->point.getNum()) {
      coords->point.setNum(p->np);
      lineSet->numVertices = p->np;
      pointSet->numPoints = p->np;
    }

    for (int i = 0; i < p->np; i++) {
      p->getPoint(i, t, q);
      coords->point.set1Value(i, t(0), t(1), t(2));
    }
  } else {
    coords->point.setNum(0);
  }

  return 1;
}

#if 0
workspaceBoundaryDisplay::workspaceBoundaryDisplay(synIvDisplay *SynDisp,
						   double x1, double y1, 
						   double x2, double y2) :
  objIvDisplay(SynDisp) 
{

  sep = new SoSeparator;
  coords = new SoCoordinate3;
  coords->point.setNum(0);
  lineset = new SoLineSet;

  coords->point.setNum(5);
  coords->point.set1Value(0, x1, y1, 0);
  coords->point.set1Value(1, x1, y2, 0);
  coords->point.set1Value(2, x2, y2, 0);
  coords->point.set1Value(3, x2, y1, 0);
  coords->point.set1Value(4, x1, y1, 0);

  lineset->startIndex = 0;
  lineset->numVertices.setNum(1);
  lineset->numVertices.set1Value(0, 5);

  sep->addChild(coords);
  sep->addChild(lineset);
  
  disp()->scene->addChild(sep);
}
#endif

//////////////////////////////////////////////////////////////////////
//
// initDisplay
//
//////////////////////////////////////////////////////////////////////
synDisplay *initDisplay(d2kSimulator *ev, configuration *cfg,
                        paramParser *parser) {
  int i;

  synIvDisplay *synDisp = new synIvDisplay(ev);

  if (parser) synDisp->parseDisplayVariables(parser);

  synDisp->addCfg(cfg, synDisplay::NONE);

  if (synDisp->displayPoints) {
    for (i = 0; i < cfg->numEndPoints(); i++) {
      new pointDisplay(cfg->getEndPoint(i)->tool, cfg->getEndPoint(i), synDisp);
    }
  }

  for (i = 0; i < sim->d2kComponents.n; i++) {
    d2kComponent *c = sim->getEvComponent(i);
    createObjDisplay(c, synDisp);
  }

  if (synDisp->showWorldAxes) synDisp->addWorldAxes();
  if (synDisp->viewpoint.saved) synDisp->restoreViewpoint();
  synDisp->updateDisplay();

  return synDisp;
}

int createObjDisplay(synObject *c, synDisplay *d) {
  int handled = 0;
  synIvDisplay *synDisp = (synIvDisplay *)d;

  if (IS_OF_TYPE(c, payload, 1)) {
    new payloadDisplay((payload *)c, synDisp);
    handled = 1;
  } else if (d->displayPaths && IS_OF_TYPE(c, path, 1)) {
    new pathDisplay((path *)c, synDisp);
    handled = 1;
  } else if (IS_OF_TYPE(c, collisionDetector, 1)) {
    collisionDetector *cd = (collisionDetector *)c;
    for (int j = 0; j < cd->obstacles->n; j++) {
      cdPolyhedronObstacle *o = cd->getObstacle(j);
      new polyObstacleDisplay(o->o, synDisp);
      handled = 1;
    }
  } else if (IS_OF_TYPE(c, polyhedronObstacle, 1)) {
    // these can also occur independently of a collisionDetector
    polyhedronObstacle *o = (polyhedronObstacle *)c;
    new polyObstacleDisplay(o, synDisp);
    handled = 1;
  }
  return handled;
}
