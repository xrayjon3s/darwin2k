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

//////////////////////////////////////////////////////////////////////
//
// dynoGLDisp.cxx - openGL display code 
//
//   much of the GL guts for setting up the window, display, and
//   arcBall code was provided by Jeff Smith.  
//
//////////////////////////////////////////////////////////////////////
#define D2K_INTERNAL
#include <dynoLocal.h>
#include <dynoCollision.h>

#include <ctype.h>
#include <images.h>
#include <dyno.h>
#include <paramParser.h>
#include <GL/gl.h>
#include <GL/glx.h>
#include <GL/glu.h>
#include "constants.h"
#include "Ball.h"
#include "BallAux.h"
#include "BallMath.h"

#include <dynoGLDisp.h>

//////////////////////////////////////////////////////////////////////
//
// constants and global variables
//
//////////////////////////////////////////////////////////////////////

// Internal constants
#if 0
static int dbuf[]= {GLX_RGBA,
		    GLX_DEPTH_SIZE, 1,
                    GLX_RED_SIZE, 1,
		    GLX_GREEN_SIZE, 1,
		    GLX_BLUE_SIZE, 1,
		    GLX_DOUBLEBUFFER, 
                    None};
#endif
static int readBuf[256];

// arcball data
#define ARCBALL_RADIUS 1.0
BallData       ball;
HVect          center = {0, 0, 0, 1};
HVect          vNow;
double         maxModelDimension = 2.0;

// arcball controls
#define NODRAG 0
#define SPIN   1
#define DOLLY  2
#define ZOOM   3

// Mouse button stuff
double start_x, start_y;

void screenToGl(int x, int y, int w, int h, 
		double *glx, double *gly, double *glz,
		int *viewport,
		int flags = 0);

DEFINE_CLASS_ID(dynoGLDisplay);
DEFINE_CLASS_ID(linkGLDisplay);
DEFINE_CLASS_ID(objGLDisplay);
DEFINE_CLASS_ID(mpolyGLDisplay);
DEFINE_CLASS_ID(dynoCollisionGLDisplay);

int formsInitialized = 0;


//////////////////////////////////////////////////////////////////////
//
// dynoGLDisplay class methods
//
//////////////////////////////////////////////////////////////////////
dynoGLDisplay::dynoGLDisplay(int Xsize, int Ysize, 
			     const char *Name) : dynoDisplay(Xsize, Ysize) {
  name = Name;
  if (!name) name = "Darwin2K visualization";
  recording = 0;
  baseFileName = NULL;
  frameCount = 0;
  _paused = 0;

  int n = 1;
  char *dummy = "dummy";

  /* create display */
  if (!formsInitialized) {
    fl_initialize(&n, &dummy, "Evaluator", NULL, 0);
    formsInitialized = 1;
  }
  glform = create_form_dynoGLForm();

  // install event handlers for our OpenGL canvas
  fl_add_canvas_handler(glform->glScene, KeyPress, canvasKeyCB, this);
  fl_add_canvas_handler(glform->glScene, Expose, canvasExposeCB, this);
  fl_add_canvas_handler(glform->glScene, ConfigureNotify, 
			canvasResizeCB, this);
  fl_add_canvas_handler(glform->glScene, MotionNotify, canvasMotionCB, this);
  fl_add_canvas_handler(glform->glScene, ButtonPress, canvasButtonCB, this);
  fl_add_canvas_handler(glform->glScene, ButtonRelease, canvasButtonCB, 
			this);

  fl_show_form(glform->dynoGLForm, FL_FREE_SIZE,FL_FULLBORDER,
	       "name");
  fl_get_glcanvas_attributes(glform->glScene, readBuf);

  if (verboseLevel >= SO_DEBUG) {
    for (int i = 0; readBuf[i] != None; i++) {
      printf("readBuf[%d] = %d\n", i, readBuf[i]);
    }
  }

  // get the canvas id, and do one complete run-through of all
  //  visual and state-update routines
  glwin = fl_get_canvas_id(glform->glScene);
  
  manipulateScene = 1;
  draggingActive = NODRAG;

  linkDisplays = new ptrList(20);
  objDisplays = new ptrList(20);
}

dynoGLDisplay::~dynoGLDisplay(void) {
  if (verboseLevel >= SO_INFO) logPrintf("deleting dynoGLDisplay\n");

  for (int i = 0; i < linkDisplays->n; i++) {
    delete getLinkDisplay(i);
  }
  if (glform->dynoGLForm) {
    fl_hide_form(glform->dynoGLForm);
    fl_free_form(glform->dynoGLForm);
  }
  delete linkDisplays;
}

//
// dynoGLDisplay::setUpScene() - Set up graphics
//
void dynoGLDisplay::setUpScene(void) {
  FL_Coord w ,h ;
 

  fl_set_form_size(glform->dynoGLForm, params.xsize, params.ysize);

  // Set some OpenGL parameters
  fl_get_winsize(glwin, &w, &h); 
  xsize = w;
  ysize = h;
  // we do this to make sure there are no display lists w/ id 0
  glGenLists(1);

  glViewport(0,0, w, h); 
  glEnable(GL_CULL_FACE); 
  //glEnable( GL_LINE_SMOOTH ); 
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glPolygonMode(GL_FRONT, GL_FILL);    // polygons are drawn filled
  //glLineWidth(3.0);

  loadProjectionMatrix();

  // Set up the model positions (modelview matrix stack)
  glMatrixMode( GL_MODELVIEW ); 
  if (verboseLevel >= SO_INFO) {
    PRINT_TRIPLE(params.eyePos);
    PRINT_TRIPLE(params.lookAt);
  }
  // Set up base material
  glEnable( GL_COLOR_MATERIAL );
  glColorMaterial( GL_FRONT_AND_BACK , GL_AMBIENT_AND_DIFFUSE );
  
  glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT,    material_ambient);
  glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE,    material_diffuse);
  glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR,   material_specular);
  glMaterialfv(GL_FRONT_AND_BACK, GL_SHININESS, &material_shiny);

  // Set up lighting model
  //glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, 1);
  glLightfv(GL_LIGHT0, GL_POSITION,  light0_position);
  glLightfv(GL_LIGHT0, GL_AMBIENT,   light0_ambient);
  glLightfv(GL_LIGHT0, GL_DIFFUSE,   light0_diffuse);
  glLightfv(GL_LIGHT0, GL_SPECULAR,  light0_specular);
  glEnable(GL_LIGHT0); 

  glEnable(GL_LIGHTING); 

  if (params.smoothShading) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("using smooth shading\n");
    }
    glShadeModel(GL_SMOOTH);
  } else {
    if (verboseLevel >= SO_INFO) {
      logPrintf("using flat shading\n");
    }
    glShadeModel(GL_FLAT);
  }
  
  // Initialize arcball
  Ball_Init(&ball, w/(double)h);
  Ball_Place(&ball, center, ARCBALL_RADIUS);
  Ball_Mouse(&ball, vNow);
  Ball_Update(&ball, -1);

  // now, set the initial viewpoint and get the modelview matrix
  double tempMat[16];
  glMatrixMode( GL_MODELVIEW ); 
  glLoadIdentity();
  gluLookAt(params.eyePos(0), params.eyePos(1), params.eyePos(2),  
	    params.lookAt(0), params.lookAt(1), params.lookAt(2), 
	    params.vup(0), params.vup(1), params.vup(2)); 

  glGetDoublev(GL_MODELVIEW_MATRIX, tempMat);
  matrix mview(4, 4, tempMat);

  mview.transpose();

  quaternion q(mview);

  ball.qNow.x = q.i;
  ball.qNow.y = q.j;
  ball.qNow.z = q.k;
  ball.qNow.w = q.r;
  ball.qDown = ball.qNow;
  Ball_Update(&ball, -1);
}
  
void dynoGLDisplay::saveViewpoint(void) {
}

int dynoGLDisplay::restoreViewpoint(void) {
  return 1;
}

void dynoGLDisplay::printViewpoint(FILE *fp) {
  logPrintf("float backgroundR = %g\n", params.background[0]);
  logPrintf("float backgroundG = %g\n", params.background[1]);
  logPrintf("float backgroundB = %g\n", params.background[2]);
  logPrintf("int xsize = %d\n", xsize);
  logPrintf("int ysize = %d\n", ysize);
}

void dynoGLDisplay::viewAll(void) {
}

void dynoGLDisplay::parseDisplayVariables(paramParser *p) {
  if (!p->pushContext("dynoGLDisplay")) return;
  dynoDisplay::parseDisplayVariables(p);
  dynoGLDisplay::parseGLDisplayVariables(p, &params);
  if (params.verboseLevel > verboseLevel) {
    logPrintf("dynoGLDisplay: verbose level set to %d\n", verboseLevel);
    verboseLevel = params.verboseLevel;
  }
  return;
}

void dynoGLDisplay::parseGLDisplayVariables(paramParser *p,
					    dynoGLParams *params) {

  int readParams = 0;
  p->QGET_INT(readParams);
  p->getFloat("backgroundR", params->background[0], 1);
  p->getFloat("backgroundG", params->background[1], 1);
  p->getFloat("backgroundB", params->background[2], 1);
  p->getTriple("eyePos", params->eyePos, 1);
  p->getTriple("lookAt", params->lookAt, 1);
  p->getTriple("vup", params->vup, 1);
  p->getDouble("nearClip", params->nearClip, 1);
  p->getDouble("farClip", params->farClip, 1);
  p->getDouble("fov", params->fov, 1);
  p->getInt("verboseLevel", params->verboseLevel, 1);
  p->getInt("smoothShading", params->smoothShading, 1);
  p->getInt("useLowDetail", params->useLowDetail, 1);
  p->getInt("drawWorldAxes", params->drawWorldAxes, 1);
  p->getInt("xsize", params->xsize, 1);
  p->getInt("ysize", params->ysize, 1);
  p->popContext();
}

void dynoGLDisplay::renderFramesToFiles(const char *BaseName) {
  baseFileName = BaseName;
  recording = 1;
  frameCount = 0;
}

void dynoGLDisplay::stopFileRendering(void) {
  recording = 0;
}

int dynoGLDisplay::saveFrame(const char *filename, int saveRange) {
  static char *pixbuf = NULL;
  static char *linebuf = NULL;
  static int bufX = 0;
  static int bufY = 0;
  char fname[200];
  char fnum[10];

  if (filename == NULL) {
    sprintf(fnum, "%5d", frameCount);
    for (int i = 0; i < 5; i++) {
      if (fnum[i] == ' ') {
	fnum[i] = '0';
      }
    }
    if (baseFileName == NULL) {
      sprintf(fname, "dyno%s.ppm", fnum);
    } else {
      sprintf(fname, "%s%s.ppm", baseFileName, fnum);
    }
    filename = fname;
    frameCount++;
  } else if (!strstr(filename, ".ppm")) {
    sprintf(fname, "%s.ppm", filename);
    filename = fname;
  }

  drawScene();
  glReadBuffer(GL_BACK);
  
  if (xsize > bufX) {
    if (linebuf) delete [] linebuf;
  }

  if (xsize*ysize > bufX*bufY) {
    // need to resize buffer
    if (pixbuf) delete [] pixbuf;
    bufX = xsize;
    bufY = ysize;
    pixbuf = new char[xsize*ysize*3];
  }

  if (!linebuf) linebuf = new char[xsize*3];

  glReadPixels(0, 0, xsize, ysize, GL_RGB, GL_UNSIGNED_BYTE, pixbuf);

  int r1, r2;
  for (r1 = 0, r2 = ysize-1; r1 < r2; r1++, r2--) {
    bcopy(pixbuf + r1*xsize*3, linebuf, xsize*3*sizeof(char));
    bcopy(pixbuf + r2*xsize*3, pixbuf+r1*xsize*3, xsize*3*sizeof(char));
    bcopy(linebuf, pixbuf + r2*xsize*3, xsize*3*sizeof(char));
  }
  
  if (!writePPM(xsize, ysize, pixbuf, filename)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("dynoGLDisplay::saveFrame");
      logPrintf("  couldn't open file %s for output.\n", filename);
    }
    return 0;
  }

  if (verboseLevel >= SO_WARNINGS) {
    logPrintf("wrote color image %s\n", filename);
  }
  if (saveRange) {
    glReadPixels(0, 0, xsize, ysize, GL_DEPTH_COMPONENT, GL_UNSIGNED_BYTE, 
		 pixbuf);

    for (r1 = 0, r2 = ysize-1; r1 < r2; r1++, r2--) {
      bcopy(pixbuf + r1*xsize, linebuf, xsize*sizeof(char));
      bcopy(pixbuf + r2*xsize, pixbuf+r1*xsize, xsize*sizeof(char));
      bcopy(linebuf, pixbuf + r2*xsize, xsize*sizeof(char));
    }

    if (filename != fname) {
      strcpy(fname, filename);
    }
    fname[strlen(fname)-2] = 'g';
  
    if (!writePGM(xsize, ysize, pixbuf, fname)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("dynoGLDisplay::saveFrame");
	logPrintf("  couldn't open file %s for output.\n", fname);
      }
      return 0;
    }
    if (verboseLevel >= SO_WARNINGS) {
      logPrintf("wrote range image %s\n", filename);
    }
  }

  return 1;
}

void dynoGLDisplay::drawScene(void) {
  int  i, j;

  checkObjDisplays();

  // Clear the window (only if double-buffering)
  glClearColor(params.background[0], 
	       params.background[1],
	       params.background[2],
	       0);
  glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

  // Draw the arcball
  if (manipulateScene) {
    //Ball_Draw( &ball, 1, 1, 1 );
  }
  
  // Adjust the modelmatrix according to the arcball orientation
  HMatrix mNow;
  Ball_Value( &ball, mNow );
  
  float tempMat[16];
  for (i=0; i<4; i++) {
    for (j=0; j<4; j++) {
      tempMat[i*4 + j] = mNow[i][j];
    }
  }
    
  glMatrixMode( GL_MODELVIEW ); 
  glLoadIdentity();
  glLightfv(GL_LIGHT0, GL_POSITION,  light0_position);
  glLightfv(GL_LIGHT1, GL_POSITION,  light1_position);

  // if we want the whole world to rotate:
  glLoadIdentity();
  double dist = abs(params.eyePos - params.lookAt);

  glTranslated(0, 0, -dist);
  glMultMatrixf( tempMat );
  glTranslated(-params.lookAt(0), -params.lookAt(1), -params.lookAt(2));

  if (params.drawWorldAxes) drawAxes();

  for (i = 0; i < linkDisplays->n; i++) {
    getLinkDisplay(i)->updateAndDraw();
  }
  for (i = 0; i < objDisplays->n; i++) {
    getObjDisplay(i)->updateAndDraw();
  }
  //glXWaitGL();
  glFinish();
  glXSwapBuffers(fl_display, glwin);
}

int dynoGLDisplay::loadProjectionMatrix(void) {
  GLint last_mode; 

  glViewport(0,0, xsize, ysize); 

  glGetIntegerv(GL_MATRIX_MODE, &last_mode);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(params.fov, xsize/(float)ysize, 
		 params.nearClip, params.farClip);
  //glTranslated(viewTranslation(0), viewTranslation(1), viewTranslation(2));
  glTranslated(0, 0, viewTranslation(2));
  glGetIntegerv(GL_VIEWPORT, viewport);
  glMatrixMode((GLenum)last_mode);

  return 1;
}

int dynoGLDisplay::setSize(int x, int y) {
  xsize = x;
  ysize = y;
  if (verboseLevel >= SO_INFO) {
    logPrintf("dynoGLDisplay: resizing to %dx%d\n", x, y);
  }
  loadProjectionMatrix();
  updateDisplay();
  return 1;
}

void dynoGLDisplay::drawAxes(void) {
  glPushAttrib(GL_LINE_BIT);
  
  glLineWidth(2.0);
  glColor3d(1.0, 1.0, 1.0);

  glBegin(GL_LINES);
  glVertex3d(0, 0, 0);
  glVertex3d(0, 0, 1);
  glVertex3d(0, 0, 0);
  glVertex3d(0, 1, 0);
  glVertex3d(0, 0, 0);
  glVertex3d(1, 0, 0);
  glEnd();

  glPopAttrib();
}

void dynoGLDisplay::print(const char *fname) {
}

void dynoGLDisplay::addMechanism(mechanism *mech,
				 enum axesDisplayType ShowAxes) {
  int i;

  if (verboseLevel >= SO_INFO) {
    logPrintf("dynoGLDisplay::adding mechanism %p, %d links\n", mech,
	      mech->numLinks());
  }

  for (i = 0; i < mech->numLinks(); i++) {
    link *l = mech->getLink(i);
    linkGLDisplay *ld = new linkGLDisplay(mech, l, this);
    linkDisplays->addPtr(ld);
    ld->verboseLevel = verboseLevel;
    ld->makeDisplay(ShowAxes, params.useLowDetail);
  }
}

void dynoGLDisplay::removeMech(mechanism *mech) {
  for (int i = 0; i < linkDisplays->n; i++) {
    linkGLDisplay *ld = getLinkDisplay(i);
    if (ld->mech == mech) destroyDisplay(ld);
    i--;
  }
}

void dynoGLDisplay::destroyDisplay(linkGLDisplay *bd) {
  delete bd;  // this will call removeLinkDisplay
}

void dynoGLDisplay::updateDisplay(void) {
  drawScene();
  do {
    fl_check_forms();
  } while (_paused);
}

void dynoGLDisplay::showConnectors(enum axesDisplayType showAxes) {
}

int dynoGLDisplay::paused(void) { 
  return 0; 
}

int dynoGLDisplay::canvasExposeCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  disp->drawScene();
  return 1;
}

int dynoGLDisplay::canvasResizeCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  disp->setSize(w, h);
  disp->drawScene();
  return 1;
}

//
// Handle an X ButtonPress or ButtonRelease event.
//
int dynoGLDisplay::canvasButtonCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  double x, y;
  XButtonEvent  *ev = (XButtonEvent *) xev;

  x = (2.0*ev->x)/w - 1.0;                 
  y = (2.0*(h - ev->y - 1.0))/h - 1.0;     

  // If we are using the Arcball control
  //
  if (disp->manipulateScene) {
    // Left mouse-button
    if (ev->button==Button1) {
      // Press
      if(ev->type == ButtonPress) {
        disp->draggingActive = SPIN;
        Ball_BeginDrag(&ball);
      } else {
        Ball_EndDrag(&ball);
        disp->draggingActive = NODRAG;
        
        // Adjust the modelmatrix
        HMatrix mNow;
        Ball_Value( &ball, mNow );
        /*
        for (i=0; i<4; i++) 
	  for (j=0; j<4; j++) 
	    modelviewMatrix[i][j] = mNow[i][j];
	*/
      }
    } else if (ev->button==Button2) {
      // Middle mouse-button controls dollying
      if(ev->type == ButtonPress) {
	disp->draggingActive = DOLLY;
	start_x = x;
	start_y = y;
      }
      // release
      else
        disp->draggingActive = NODRAG;
    }
    // Right mouse-button controls zooming
    else if (ev->button==Button3) {
      // press
      if(ev->type == ButtonPress) {
	disp->draggingActive = ZOOM;
	start_y = y;
      }
      // release
      else
	disp->draggingActive = NODRAG;
    }

      
    Ball_Mouse(&ball, vNow);
    Ball_Update(&ball, -1);

    if (ev->type != ButtonPress) {
      disp->drawScene();
    }		
  }
  return 1;
}


void updateParams(triple &lookAt, triple &eyePos,
		  const triple &viewTranslation) {
  int i, j;
  HMatrix mNow;
  Ball_Value( &ball, mNow );
  
  tmatrix m;
  for (i=0; i<3; i++) {
    for (j=0; j<3; j++) {
      m(i, j) = mNow[i][j];
    }
  }
  triple vpTrans = m*triple(viewTranslation(0), viewTranslation(1), 0);
  lookAt -= vpTrans;
  eyePos -= vpTrans;
}


//
// Handle X  MotionNotify events (mouse motion)
//
int dynoGLDisplay::canvasMotionCB(FL_OBJECT * obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  double x, y;
  XMotionEvent *ev = (XMotionEvent *) xev;

  //screenToGl(ev->x, ev->y, w, h, &x, &y, &z, disp->viewport);

  vNow.x = (2.0*ev->x)/w - 1.0;                 
  vNow.y = (2.0*(h - ev->y - 1.0))/h - 1.0;     

  x = vNow.x;
  y = vNow.y;

  Ball_Mouse(&ball, vNow);
  Ball_Update(&ball, -1);

  if (disp->draggingActive == DOLLY) {
    double scaling = 2.0;
    disp->viewTranslation += triple(scaling*(x - start_x), 
				    scaling*(y - start_y), 
				    0.0);
    updateParams(disp->params.lookAt, disp->params.eyePos,
		 disp->viewTranslation);
    disp->viewTranslation(0) = 0;
    disp->viewTranslation(1) = 0;
    disp->loadProjectionMatrix();
    start_x = x;
    start_y = y;
  } else if (disp->draggingActive == ZOOM) {
    double scaling = 2.0;
    disp->viewTranslation += triple(0, 0, scaling*(start_y - y));
    disp->loadProjectionMatrix();
    start_y = y;
  }

  if (disp->draggingActive) {
    disp->drawScene();
  }
  return 0;
}

void glSceneCB(FL_OBJECT *obj, long dummy) {}

int dynoGLDisplay::canvasKeyCB(FL_OBJECT *ob, Window win, int w, int h, 
			    XEvent *xev, void *ud) {
  XKeyEvent *ev = (XKeyEvent *) xev;
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;

  printf("event.\n");
  fflush(stdout);

  if (ev->type == KeyPress) {
    printf("key: %d\n", ev->keycode);
    switch (ev->keycode) {
    case KEY_W:
      // write scene
      break;

    case KEY_S:
      // save frame
      disp->saveFrame(NULL);
      break;

    case KEY_A:
      // nuthin
      break;

    case KEY_P:
      disp->_paused = 1-disp->_paused;
      break;

    default:
      break;
    }
  }
  return 0;
}




//////////////////////////////////////////////////////////////////////
// helper functions for link/component displays
//////////////////////////////////////////////////////////////////////
static void makeMPolyDisplay(mpoly *mp, int verboseLevel = SO_WARNINGS) {
  int j, k;
  triple n;

  if (!mp->processed) mp->process();

  if (verboseLevel >= SO_INFO) {
    logPrintf("makeMPolyDisplay: mp = %p  npts = %d nfaces = %d\n",
	      mp, mp->npts, mp->nfaces);
  }
  for (j = 0; j < mp->nfaces; j++) {
    polyhedronFace *f = &mp->faces[j];
    glColor3f(f->color[0], f->color[1], f->color[2]);
    // FINISH - set material from f->appearance

    if (f->noDisplay) continue;
    
    glBegin(GL_POLYGON);
    if (!f->narr) {
      // use face normal for all points
      glNormal3dv(f->n.v);
    }
    for (k = 0; k < f->npts; k++) {
      triple &pt = mp->pts[f->indices[k]];
      if (f->narr) {
	// supply normals for each vertex
	glNormal3dv(f->narr[k].v);
      }
      glVertex3dv(pt.v);
      if (verboseLevel >= SO_DEBUG) PRINT_TRIPLE(pt);
    }
    glEnd();
  }
}


//////////////////////////////////////////////////////////////////////
//
// linkGLDisplay class methods
//
//////////////////////////////////////////////////////////////////////
linkGLDisplay::linkGLDisplay(mechanism *mech, link *rb, 
			     dynoGLDisplay *SynDisp) {
  listID = 0;
  dynoDisp = SynDisp;
  b = rb;
}

linkGLDisplay::~linkGLDisplay(void) {
  glDeleteLists(listID, 1);
  if (dynoDisp) dynoDisp->removeLinkDisplay(this);
}

int linkGLDisplay::makeDisplay(enum dynoGLDisplay::axesDisplayType showAxes,
			       int useLowDetail) {
  if (listID) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);
  if (b->dpolyList) {
    makeMPolyDisplay(b->dpolyList);
  } else {
    makeMPolyDisplay(b->mpolyList);
  }
  glEndList();

  centerOffset = tmatrix::identity;
  centerOffset.m[12] = -b->com(0);
  centerOffset.m[13] = -b->com(1);
  centerOffset.m[14] = -b->com(2);

  return 1;
}

void linkGLDisplay::makeMPolyDisplay(ptrList *mpolyList) {
  mpoly *mp;
  int i;

  if (verboseLevel >= SO_INFO) {
    logPrintf("linkGLDisplay: mpolyList->n = %d\n", mpolyList->n);
  }

  for (i = 0; i < mpolyList->n; i++) {
    mp = (mpoly *)(mpolyList->list[i]);
    ::makeMPolyDisplay(mp, verboseLevel);
  }
}

int linkGLDisplay::updateAndDraw(void) {
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  xform = tmatrix::identity;
  xform = b->Q;  
  xform.m[3] = b->x(0);
  xform.m[7] = b->x(1);
  xform.m[11] = b->x(2);
  xform = transpose(xform);
  glMultMatrixd(&xform.m[0]);
  glMultMatrixd(&centerOffset.m[0]);
  glCallList(listID);
  glPopMatrix();

  return 1;
}

static double modelviewMatrix[4][4], projectionMatrix[4][4];
//
// Transform screen x,y into our gl coords.
// w,h is window width and height.
//
void screenToGl(int x, int y, int w, int h, 
		double *glx, double *gly, double *glz,
		int *viewport, 
		int flags) {
  y = h-y;
  glGetDoublev(GL_PROJECTION_MATRIX, (double *)projectionMatrix);
  glGetDoublev(GL_MODELVIEW_MATRIX, (double *) modelviewMatrix);

  if (gluUnProject(x, y, 1,
		   (double *) modelviewMatrix, 
		   (double *) projectionMatrix, viewport,
		   glx, gly, glz) == GL_FALSE) {
    fprintf(stderr, "screenToGl: could not convert coordinates\n");
  }
}

int objGLDisplay::updateAndDraw(void) { 
  glCallList(listID); 
  return 1; 
}

int mpolyGLDisplay::makeDisplay(void) {
  if (listID) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);
  makeMPolyDisplay(mp);
  glEndList();
  return 1;
}

int dynoCollisionGLDisplay::makeDisplay(void) {
  int i;

  if (listID) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);

  for (i = 0; i < dc->obstacles->n; i++) {
    cdObject *obj = dc->getObstacle(i);
    if (IS_OF_TYPE(obj, cdPolyhedronObstacle, 1)) {
      mpoly *p = ((cdPolyhedronObstacle *)obj)->p;
      if (p) makeMPolyDisplay(p);
    }
  }
  glEndList();

  return 1;
}
 
 
//////////////////////////////////////////////////////////////////////
//
// initDisplay
//
//////////////////////////////////////////////////////////////////////
dynoDisplay *initDisplay(dynamicSystem *ds, paramParser *parser) {
  int i;

  dynoGLDisplay *dynoDisp = new dynoGLDisplay;

  if (parser) dynoDisp->parseDisplayVariables(parser);
  dynoDisp->setUpScene();
  
  for (i = 0; i < ds->numMechs(); i++) {
    dynoDisp->addMechanism(ds->getMech(i), dynoDisplay::NONE);
  }

  for (i = 0; i < ds->numComponents(); i++) {
    dynoComponent *comp = ds->getComponent(i);

    if (IS_OF_TYPE(comp, dynoContactor, 1)) {
      new dynoCollisionGLDisplay(((dynoContactor *)comp)->cd, dynoDisp);
    }
  }

  dynoDisp->updateDisplay();

  return dynoDisp;
}

