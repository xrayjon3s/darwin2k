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
//   $Id: synGLDisp.cxx,v 1.59 2002/01/27 06:38:34 xrayjones Exp $
//
// Change history:
//   $Log: synGLDisp.cxx,v $
//   Revision 1.59  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.58  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// synGLDisp.cxx - openGL display code 
//
//   much of the GL guts for setting up the window, display, and
//   arcBall code was provided by Jeff Smith.  
//
//////////////////////////////////////////////////////////////////////
#define D2K_INTERNAL
#include <globals.h>

#include <ctype.h>
#include <images.h>
#include <dyno.h>
#include <configuration.h>
#include <collision.h>
#include <dynoCollision.h>
#include <terrain.h>
#include <payload.h>
#include <path.h>
#include <paramParser.h>
#include <d2kSimulator.h>
#include <d2kComponent.h>
#include <dynoConstraint.h>
#include <GL/gl.h>
#include <GL/glx.h>
#include <GL/glu.h>
#include "constants.h"
#include "Ball.h"
#include "BallAux.h"
#include "BallMath.h"

#include <synGLDisp.h>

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

DEFINE_CLASS_ID(synGLDisplay);
DEFINE_CLASS_ID(linkGLDisplay);
DEFINE_CLASS_ID(objGLDisplay);
DEFINE_CLASS_ID(payloadGLDisplay);
DEFINE_CLASS_ID(tetherGLDisplay);
DEFINE_CLASS_ID(mpolyGLDisplay);

void loadLinkTransformation(link *b) {
  tmatrix xform, centerOffset;

  centerOffset = tmatrix::identity;
  centerOffset.m[3] = -b->com(0);
  centerOffset.m[7] = -b->com(1);
  centerOffset.m[11] = -b->com(2);

  xform = tmatrix::identity;
  xform = b->Q;  
  xform.m[3] = b->x(0);
  xform.m[7] = b->x(1);
  xform.m[11] = b->x(2);
  xform = xform*centerOffset;
  xform.invert();
  xform = transpose(xform);
  glMultMatrixd(&xform.m[0]);
}


//////////////////////////////////////////////////////////////////////
//
// synGLDisplay class methods
//
//////////////////////////////////////////////////////////////////////
synGLDisplay::synGLDisplay(d2kSimulator *Ev, int Xsize, int Ysize, 
			   const char *Name) : synDisplay(Ev, Xsize, Ysize) {
  int i;
  name = Name;
  if (!name) name = "Darwin2K visualization";
  recording = 0;
  baseFileName = NULL;
  frameCount = 0;
  _paused = 0;

  int n = 1;
  char *dummy = "dummy";

  params.xsize = Xsize;
  params.ysize = Ysize;

  /* create display */
  if (!formsInitialized) {
    logPrintf("synGLDisplay: Initializing forms\n");
    fflush(logFP);
    fl_initialize(&n, &dummy, "D2kSimulator", NULL, 0);
    formsInitialized = 1;
  }
  glform = create_form_synGLForm();

  if (glform) {
    logPrintf("synGLDisplay: Created glform\n");
    fflush(logFP);
    // install event handlers for our OpenGL canvas
    fl_add_canvas_handler(glform->glScene, KeyPress, canvasKeyCB, this);
    fl_add_canvas_handler(glform->glScene, Expose, canvasExposeCB, this);
    fl_add_canvas_handler(glform->glScene, ConfigureNotify, 
			  canvasResizeCB, this);
    fl_add_canvas_handler(glform->glScene, ConfigureRequest, 
			  canvasResizeCB, this);
    fl_add_canvas_handler(glform->glScene, MotionNotify, canvasMotionCB, this);
    fl_add_canvas_handler(glform->glScene, ButtonPress, canvasButtonCB, this);
    fl_add_canvas_handler(glform->glScene, ButtonRelease, canvasButtonCB, 
			  this);
    
    fl_show_form(glform->synGLForm, FL_FREE_SIZE,FL_FULLBORDER,
		 name);
    fl_get_glcanvas_attributes(glform->glScene, readBuf);
    
    if (gldispVerboseLevel >= SO_DEBUG) {
      for (i = 0; readBuf[i] != None; i++) {
	printf("readBuf[%d] = %d\n", i, readBuf[i]);
      }
    }

    // get the canvas id, and do one complete run-through of all
    //	  visual and state-update routines
    glwin = fl_get_canvas_id(glform->glScene);
    logPrintf("synGLDisplay: finished initializing form\n");
    fflush(logFP);
  } else {
    logError("synDisplay::synDisplay");
    logPrintf("  couldn't create glform!\n");
    logPrintf("  please report this error to cleger2@earthlink.net\n");
    fflush(logFP);
  }
  manipulateScene = 1;
  draggingActive = NODRAG;

  linkDisplays = new ptrList(20);
}

synGLDisplay::~synGLDisplay(void) {
  int i;
  if (verboseLevel >= SO_INFO) logPrintf("deleting synGLDisplay\n");

  for (i = 0; i < linkDisplays->n; ) {
    // this will remove the link display from linkDisplays and thus
    // decrement linkDisplays->n
    delete getLinkDisplay(i);
  }
  delete linkDisplays;

  // we'll let synDisplay delete objDisplays
  for (i = 0; i < objDisplays->n; i) {
    objDisplay *od = getObjDisplay(0);

    // this removes od from objDisplays, thus decrementing objDisplays->n
    delete od;  
  }

  if (glform->synGLForm) {
    fl_hide_form(glform->synGLForm);
    fl_free_form(glform->synGLForm);
  }
}

//
// synGLDisplay::setUpScene() - Set up graphics
//
void synGLDisplay::setUpScene(void) {
  FL_Coord w ,h ;
 
  if (verboseLevel >= SO_INFO) {
    logPrintf("synGLDisplay: in setUpScene (%d, %d)\n", params.xsize,
	      params.ysize);
    fflush(logFP);
  }
  xsize = params.xsize;
  ysize = params.ysize;
  fl_set_form_size(glform->synGLForm, params.xsize, params.ysize);

  // Set some OpenGL parameters
  //fl_get_winsize(glwin, &w, &h); 
  w = xsize;
  h = ysize;
  glViewport(0,0, w, h); 
  glEnable(GL_FRONT_FACE); 
  //glEnable( GL_LINE_SMOOTH ); 
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glPolygonMode(GL_FRONT, GL_FILL);    // polygons are drawn filled
  //glLineWidth(3.0);

  loadProjectionMatrix();

  // Set up the model positions (modelview matrix stack)
  glMatrixMode( GL_MODELVIEW ); 
  if (gldispVerboseLevel >= SO_INFO) {
    PRINT_TRIPLE(params.eyePos);
    PRINT_TRIPLE(params.lookAt);
  }
  // Set up base material

  // we do this to make sure there are no display lists w/ id 0
  glGenLists(1);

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
    if (gldispVerboseLevel >= SO_INFO) {
      logPrintf("using smooth shading\n");
    }
    glShadeModel(GL_SMOOTH);
  } else {
    if (gldispVerboseLevel >= SO_INFO) {
      logPrintf("using flat shading\n");
    }
    glShadeModel(GL_FLAT);
  }

  resetViewpoint();
}

void synGLDisplay::resetViewpoint(void) {
  // Initialize arcball
  Ball_Init(&ball, xsize/(double)ysize);
  Ball_Place(&ball, center, ARCBALL_RADIUS);
  Ball_Mouse(&ball, vNow);
  Ball_Update(&ball, -1);

  // now, set the initial viewpoint and get the modelview matrix
  double tempMat[16];
  glMatrixMode( GL_MODELVIEW ); 
  glLoadIdentity();
  if (params.relativeToBase && sim->cfgs.n > 0) {
    triple baseOrigin = sim->getCfg(0)->mech->as->root->convertToWorldCoords(0);
    triple eyeTemp = params.eyePos;
    triple lookAtTemp = params.lookAt;
    gluLookAt(eyeTemp(0), eyeTemp(1), eyeTemp(2),
	      lookAtTemp(0), lookAtTemp(1), lookAtTemp(2),
	      params.vup(0), params.vup(1), params.vup(2)); 
    loadLinkTransformation(sim->getCfg(0)->mech->root);
  } else {
    gluLookAt(params.eyePos(0), params.eyePos(1), params.eyePos(2),  
	      params.lookAt(0), params.lookAt(1), params.lookAt(2), 
	      params.vup(0), params.vup(1), params.vup(2)); 
  }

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
  
void synGLDisplay::saveViewpoint(void) {
}

int synGLDisplay::restoreViewpoint(void) {
  return 1;
}

void synGLDisplay::printViewpoint(FILE *fp) {
  logPrintf("float backgroundR = %g\n", params.background[0]);
  logPrintf("float backgroundG = %g\n", params.background[1]);
  logPrintf("float backgroundB = %g\n", params.background[2]);
  logPrintf("int xsize = %d\n", xsize);
  logPrintf("int ysize = %d\n", ysize);
}

void synGLDisplay::viewAll(void) {
}

void synGLDisplay::parseDisplayVariables(paramParser *p) {
  synDisplay::parseDisplayVariables(p);
  synGLDisplay::parseGLDisplayVariables(p, &params);
  verboseLevel = gldispVerboseLevel;
  return;
}

void synGLDisplay::parseGLDisplayVariables(paramParser *p,
					   synGLParams *params) {

  int readParams = 1;
  p->QGET_INT(readParams);
  if (readParams) {
    p->getFloat("backgroundR", params->background[0], 1);
    p->getFloat("backgroundG", params->background[1], 1);
    p->getFloat("backgroundB", params->background[2], 1);
    p->getTriple("eyePos", params->eyePos, 1);
    p->getTriple("lookAt", params->lookAt, 1);
    p->getTriple("vup", params->vup, 1);
    p->getDouble("nearClip", params->nearClip, 1);
    p->getDouble("farClip", params->farClip, 1);
    p->getDouble("fov", params->fov, 1);
    p->getInt("verboseLevel", gldispVerboseLevel, 1);
    p->getInt("smoothShading", params->smoothShading, 1);
    p->getInt("useLowDetail", params->useLowDetail, 1);
    p->getInt("displayBPolys", params->displayBPolys, 1);
    p->getInt("drawWorldAxes", params->drawWorldAxes, 1);
    p->getInt("xsize", params->xsize, 1);
    p->getInt("ysize", params->ysize, 1);
    p->getInt("relativeToBase", params->relativeToBase, 1);
    p->getInt("displayConnectionForces", params->displayConnectionForces, 1);
    p->getDouble("forceScale", params->forceScale, 1);
    p->getDouble("momentScale", params->momentScale, 1);
  }
}

void synGLDisplay::renderFramesToFiles(const char *BaseName, 
				       int startingFrame) {
  baseFileName = BaseName;
  recording = 1;
  frameCount = startingFrame;
}

void synGLDisplay::stopFileRendering(void) {
  recording = 0;
}

int synGLDisplay::saveFrame(const char *filename, int saveRange) {
  static char *pixbuf = NULL;
  static char *linebuf = NULL;
  static int bufX = 0;
  static int bufY = 0;
  char fname[200];
  char fnum[10];
  int i;

  if (filename == NULL) {
    sprintf(fnum, "%5d", frameCount);
    for (i = 0; i < 5; i++) {
      if (fnum[i] == ' ') {
	fnum[i] = '0';
      }
    }
    if (baseFileName == NULL) {
      sprintf(fname, "syn%s.ppm", fnum);
    } else {
      sprintf(fname, "%s%s.ppm", baseFileName, fnum);
    }
    filename = fname;
    frameCount++;
  } else if (!strstr(filename, ".ppm")) {
    sprintf(fname, "%s.ppm", filename);
    filename = fname;
  }

  glReadBuffer(GL_BACK);
  
  if (xsize > bufX) {
    if (linebuf) delete [] linebuf;
    linebuf = NULL;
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
    if (gldispVerboseLevel >= SO_ERRORS) {
      logError("synGLDisplay::saveFrame");
      logPrintf("  couldn't open file %s for output.\n", filename);
    }
    return 0;
  }

  if (gldispVerboseLevel >= SO_WARNINGS) {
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
      if (gldispVerboseLevel >= SO_ERRORS) {
	logError("synGLDisplay::saveFrame");
	logPrintf("  couldn't open file %s for output.\n", fname);
      }
      return 0;
    }
    if (gldispVerboseLevel >= SO_WARNINGS) {
      logPrintf("wrote range image %s\n", filename);
    }
  }

  return 1;
}

void synGLDisplay::drawScene(void) {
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
  
  float tempMat[16];

  if (params.relativeToBase && sim->cfgs.n > 0) {
    glMatrixMode( GL_MODELVIEW ); 
    glLoadIdentity();
    glLightfv(GL_LIGHT0, GL_POSITION,  light0_position);
    triple eyeTemp = params.eyePos;
    triple lookAtTemp = params.lookAt;
    gluLookAt(eyeTemp(0), eyeTemp(1), eyeTemp(2),
	      lookAtTemp(0), lookAtTemp(1), lookAtTemp(2),
	      params.vup(0), params.vup(1), params.vup(2)); 
    loadLinkTransformation(sim->getCfg(0)->mech->root);
  } else {
    // Adjust the modelmatrix according to the arcball orientation
    HMatrix mNow;
    Ball_Value( &ball, mNow );
  
    for (i=0; i<4; i++) {
      for (j=0; j<4; j++) {
	tempMat[i*4 + j] = mNow[i][j];
      }
    }

    glMatrixMode( GL_MODELVIEW ); 
    glLoadIdentity();
    glLightfv(GL_LIGHT0, GL_POSITION,  light0_position);

    // if we want the whole world to rotate:
    glLoadIdentity();
    double dist = abs(params.eyePos - params.lookAt);

    glTranslated(0, 0, -dist);
    glMultMatrixf( tempMat );
    glTranslated(-params.lookAt(0), -params.lookAt(1), -params.lookAt(2));
  }
    

  if (params.drawWorldAxes) drawAxes();
  if (params.displayConnectionForces) drawConnectionForces();

  for (i = 0; i < linkDisplays->n; i++) {
    linkGLDisplay *ld = getLinkDisplay(i);
    if (ld->visible) ld->updateAndDraw();
  }
  for (i = 0; i < objDisplays->n; i++) {
    objDisplay *od = getObjDisplay(i);
    if (od->visible) od->updateAndDraw();
  }
  glXWaitGL();
  //glFinish();
  glXSwapBuffers(fl_display, glwin);

  if (recording && !_paused) saveFrame(NULL, 0);
}

int synGLDisplay::loadProjectionMatrix(void) {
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

int synGLDisplay::setSize(int x, int y) {
  //xsize = x;
  //ysize = y;
  if (gldispVerboseLevel >= SO_INFO) {
    logPrintf("synGLDisplay: resizing to %dx%d\n", x, y);
  }
  loadProjectionMatrix();
  updateDisplay();
  return 1;
}

void synGLDisplay::mainLoop(void) {
  fl_do_forms();
}

void synGLDisplay::drawAxes(void) {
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

//////////////////////////////////////////////////////////////////////
// 
// void synGLDisplay::drawConnectionForces(void)
// 
//////////////////////////////////////////////////////////////////////
void synGLDisplay::drawConnectionForces(void) {
  int i, j, k, l;

  glPushAttrib(GL_LINE_BIT);
  glPushAttrib(GL_LIGHTING_BIT);
  glPushAttrib(GL_DEPTH_BUFFER_BIT);
  glLineWidth(2.0);
  glShadeModel(GL_FLAT);
  glDepthFunc(GL_ALWAYS);

  glBegin(GL_LINES);
  for (l = 0; l < cfgs.n; l++) {
    configuration *cfg = getCfg(l);
    for (i = 0; i < cfg->mech->numLinks(); i++) {
      link *l = cfg->mech->getLink(i);
      for (j = 0; j < l->numParts(); j++) {
	part *p = l->getPart(j);
	for (k = 0; k < p->numConnectors(); k++) {
	  connector *c = p->getConnector(k);
	  
	  if (c == p->parentConnector) continue;
	  connection *cn = c->getConnection();
	  if (!cn) continue;
	  triple pos = c->computePosition();

	  // draw force in red
	  glColor3d(1.0, 0.2, 0.2);
	  triple pt2 = pos + cn->fc*params.forceScale;
	  glVertex3dv(pos.v);
	  glVertex3dv(pt2.v);
	  
	  // draw moment in green
	  glColor3d(0.2, 1.0, 0.2);
	  pt2 = pos + cn->nc*params.momentScale;
	  glVertex3dv(pos.v);
	  glVertex3dv(pt2.v);
	}
      }
    }
  }

  glEnd();

  glPopAttrib();
  glPopAttrib();
  glPopAttrib();
}

void synGLDisplay::print(const char *fname) {
}

void synGLDisplay::addCfg(configuration *cfg,
			  enum axesDisplayType ShowAxes) {
  int i;

  cfgs.addPtr(cfg);

  for (i = 0; i < cfg->mech->numLinks(); i++) {
    link *l = cfg->mech->getLink(i);
    linkGLDisplay *ld = new linkGLDisplay(cfg, l, this);
    linkDisplays->addPtr(ld);
    ld->makeDisplay(ShowAxes, params.useLowDetail, params.displayBPolys);
  }
}

void synGLDisplay::removeCfg(configuration *cfg) {
  int i;

  cfgs.removePtr(cfg);

  for (i = 0; i < linkDisplays->n; i++) {
    linkGLDisplay *ld = getLinkDisplay(i);
    if (ld->cfg == cfg) destroyDisplay(ld);
    i--;
  }
}

void synGLDisplay::destroyDisplay(linkGLDisplay *bd) {
  delete bd;  // this will call removeLinkDisplay
}

void synGLDisplay::updateDisplay(void) {
  drawScene();
  do {
    fl_check_forms();
#ifdef HAVE_UNISTD_H
    if (_paused) usleep(33333);
#endif
  } while (_paused);
}

void synGLDisplay::showConnectors(enum axesDisplayType showAxes) {
}

int synGLDisplay::paused(void) { 
  return 0; 
}

int synGLDisplay::canvasExposeCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  synGLDisplay *disp = (synGLDisplay *)ud;
  disp->drawScene();
  return 1;
}

int synGLDisplay::canvasResizeCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  synGLDisplay *disp = (synGLDisplay *)ud;
  disp->setSize(w, h);
  disp->xsize = w;
  disp->ysize = h;
  disp->drawScene();
  return 1;
}

//
// Handle an X ButtonPress or ButtonRelease event.
//
int synGLDisplay::canvasButtonCB(FL_OBJECT *obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  synGLDisplay *disp = (synGLDisplay *)ud;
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
int synGLDisplay::canvasMotionCB(FL_OBJECT * obj, Window win, int w, int h, 
				 XEvent *xev, void *ud) {
  synGLDisplay *disp = (synGLDisplay *)ud;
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

int synGLDisplay::canvasKeyCB(FL_OBJECT *ob, Window win, int w, int h, 
			    XEvent *xev, void *ud) {
  extern int patchDebugCount, constraintDebugCount;
  XKeyEvent *ev = (XKeyEvent *) xev;
  synGLDisplay *disp = (synGLDisplay *)ud;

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
      logPrintf("patchDebugCount: %d\n", patchDebugCount);
      logPrintf("constraintDebugCount: %d\n", constraintDebugCount);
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
static void makeMPolyDisplay(mpoly *mp) {
  int j, k;
  triple n;

  if (!mp->processed) mp->process();

  for (j = 0; j < mp->nfaces; j++) {
    polyhedronFace *f = &mp->faces[j];
    glColor3fv(f->color);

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
    }
    glEnd();
  }
}


//////////////////////////////////////////////////////////////////////
//
// linkGLDisplay class methods
//
//////////////////////////////////////////////////////////////////////
linkGLDisplay::linkGLDisplay(configuration *cfg, link *rb, 
			     synGLDisplay *SynDisp) {
  listID = 0;
  synDisp = SynDisp;
  b = rb;
  visible = 1;
}

linkGLDisplay::~linkGLDisplay(void) {
  if (listID) glDeleteLists(listID, 1);
  listID = 0;
  if (synDisp) synDisp->removeLinkDisplay(this);
}

int linkGLDisplay::makeDisplay(enum synGLDisplay::axesDisplayType showAxes,
			       int useLowDetail, int displayBPolys) {
  if (listID) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);
  if (displayBPolys) {
    if (b->bpolyList) makeMPolyDisplay(b->bpolyList);
    else makeMPolyDisplay(b->mpolyList);
  } else if (useLowDetail && b->dpolyList) {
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

  for (i = 0; i < mpolyList->n; i++) {
    mp = (mpoly *)(mpolyList->list[i]);
    ::makeMPolyDisplay(mp);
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


//////////////////////////////////////////////////////////////////////
// mpolyGLDisplay
//////////////////////////////////////////////////////////////////////
mpolyGLDisplay::mpolyGLDisplay(mpoly *P,
			       synGLDisplay *SynDisp) : 
  objGLDisplay(P, SynDisp) {
  p = P;
}

mpolyGLDisplay::~mpolyGLDisplay(void) {
  glDeleteLists(listID, 1);
}

int mpolyGLDisplay::makeDisplay(void) {
  if (!dirty) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);
  glPushAttrib(GL_LIGHTING_BIT | GL_POLYGON_BIT);
  glDisable(GL_CULL_FACE); 
  glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, material_high_ambient);
  glMaterialfv(GL_FRONT_AND_BACK, GL_SHININESS, &material_dull);
  glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, material_diffuse);
  glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, material_no_specular);
  makeMPolyDisplay(p);
  glPopAttrib();
  glEndList();

  dirty = 0;

  return 1;
}

int mpolyGLDisplay::updateAndDraw(void) {
  glCallList(listID);
  return 1;
}

//////////////////////////////////////////////////////////////////////
// payloadGLDisplay
//////////////////////////////////////////////////////////////////////
payloadGLDisplay::payloadGLDisplay(payload *P, synGLDisplay *SynDisp) :
  objGLDisplay(P, SynDisp) { 
    
  p = P;
  useLowDetail = 1;
}

payloadGLDisplay::~payloadGLDisplay(void) {
  glDeleteLists(listID, 1);
}

int payloadGLDisplay::makeDisplay(void) {
  if (!dirty) return 0;
  listID = glGenLists(1);
  glNewList(listID, GL_COMPILE);
  
  if (useLowDetail && p->l->dpolyList) {
    makeMPolyDisplay(p->l->dpolyList);
  } else {
    makeMPolyDisplay(p->l->mpolyList);
  }
  glEndList();

  centerOffset = tmatrix::identity;
  centerOffset.m[12] = -p->l->com(0);
  centerOffset.m[13] = -p->l->com(1);
  centerOffset.m[14] = -p->l->com(2);

  return 1;
}

void payloadGLDisplay::makeMPolyDisplay(ptrList *mpolyList) {
  mpoly *mp;
  int i;

  for (i = 0; i < mpolyList->n; i++) {
    mp = (mpoly *)(mpolyList->list[i]);
    ::makeMPolyDisplay(mp);
  }
}

int payloadGLDisplay::updateAndDraw(void) {
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  xform = tmatrix::identity;
  xform = p->l->Q;  
  xform.m[3] = p->l->x(0);
  xform.m[7] = p->l->x(1);
  xform.m[11] = p->l->x(2);
  xform = transpose(xform);
  glMultMatrixd(&xform.m[0]);
  glMultMatrixd(&centerOffset.m[0]);
  glCallList(listID);
  glPopMatrix();

  return 1;
}

//////////////////////////////////////////////////////////////////////
// tetherGLDisplay
//////////////////////////////////////////////////////////////////////
tetherGLDisplay::tetherGLDisplay(tetherConstraint *T, synGLDisplay *SynDisp) :
  objGLDisplay(T, SynDisp) { 
    
  t = T;
}

int tetherGLDisplay::updateAndDraw(void) {
  glPushAttrib(GL_LINE_BIT);
  
  glLineWidth(2.0);
  glColor3d(1.0, 1.0, 1.0);

  glBegin(GL_LINES);
  glVertex3d(t->anchorPt(0), t->anchorPt(1), t->anchorPt(2));
  glVertex3d(t->worldPt(0), t->worldPt(1), t->worldPt(2));
  glEnd();

  glPopAttrib();

  return 1;
}

#if 0
obstacleGLDisplay::obstacleGLDisplay(obstacle *o, synGLDisplay *SynDisp) : 
  objGLDisplay(SynDisp) 
{ 
  int i;
  
  sep = new SoSeparator;
  faceSet = new SoIndexedFaceSet;
  coords = new SoCoordinate3;

  coords->point.setNum(2*o->np);
  faceSet->coordIndex.setNum(7*o->np+2);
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
    coords->point.set1Value(2*i, o->pts[i](0), o->pts[i](1), 0); 
    coords->point.set1Value(2*i+1, o->pts[i](0), o->pts[i](1), o->h);
    faceSet->coordIndex.set1Value(5*i, 2*i);
    if (i != o->np-1) {
      faceSet->coordIndex.set1Value(5*i+1, 2*i+2);
      faceSet->coordIndex.set1Value(5*i+2, 2*i+3);
    } else {
      faceSet->coordIndex.set1Value(5*i+1, 0);
      faceSet->coordIndex.set1Value(5*i+2, 1);
    }
    faceSet->coordIndex.set1Value(5*i+3, 2*i+1);
    faceSet->coordIndex.set1Value(5*i+4, SO_END_FACE_INDEX);
  }
  
  if (gldispVerboseLevel >= SO_DEBUG) {
    for (i = 0; i < coords->point.getNum(); i++) {
      logPrintf("%d (%f %f %f)\n", i,
		coords->point[i][0],
		coords->point[i][1],
		coords->point[i][2]);
    }
  }

  for (i = 0; i < o->np; i++) {
    faceSet->coordIndex.set1Value(5*o->np+i, 2*i+1);
  }
  faceSet->coordIndex.set1Value(6*o->np, SO_END_FACE_INDEX);
  for (i = o->np-1; i >= 0; i--) {
    faceSet->coordIndex.set1Value(6*o->np+i+1, 2*i);
  }
  faceSet->coordIndex.set1Value(7*o->np+1, SO_END_FACE_INDEX);

  if (gldispVerboseLevel >= SO_DEBUG) {
    for (i = 0; i < faceSet->coordIndex.getNum(); i++) {
      if (faceSet->coordIndex[i] == SO_END_FACE_INDEX) {
	logPrintf("\n");
      } else logPrintf("%d ", faceSet->coordIndex[i]);
    }
  }
  sep->addChild(coords);
  sep->addChild(faceSet);
  synDisp->scene->addChild(sep);
}

workspaceBoundaryGLDisplay::workspaceBoundaryGLDisplay(synGLDisplay *SynDisp,
						   double x1, double y1, 
						   double x2, double y2) :
  objomponentGLDisplay(SynDisp) 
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
  
  synDisp->scene->addChild(sep);
}
#endif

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
 
 
//////////////////////////////////////////////////////////////////////
//
// initDisplay
//
//////////////////////////////////////////////////////////////////////
synDisplay *initDisplay(d2kSimulator *sim, ptrList *cfgs,
			paramParser *parser,
			const char *name) {
  int i, j;
  int pushedContext = 0;

  synGLDisplay *synDisp = new synGLDisplay(sim, 640, 480, name);
  
  if (parser && parser->pushContext("synGLDisplay")) {
    synDisp->parseDisplayVariables(parser);
    pushedContext = 1;
  }
  synDisp->setUpScene();
  
  for (j = 0; j < cfgs->n; j++) {
    configuration *cfg = (configuration *)(cfgs->list[j]);

    synDisp->addCfg(cfg, synDisplay::NONE);

    for (i = 0; i < cfg->mech->numUConstraints(); i++) {
      uconstraint *c = cfg->mech->getUConstraint(i);
      if (IS_OF_TYPE(c, tetherConstraint, 1)) {
	new tetherGLDisplay((tetherConstraint *)c, synDisp);
      }
    }
  }

#if 0
  if (synDisp->displayPoints) {
    for (i = 0; i < cfg->numEndPoints(); i++) {
      new pointDisplay(cfg->getEndPoint(i), synDisp);
    }
  }
#endif

  if (sim) {
    for (i = 0; i < sim->d2kComponents.n; i++) {
      d2kComponent *c = sim->getComponent(i);
      createObjDisplay(c, synDisp);
    }

    if (sim->ds) {
      for (i = 0; i < sim->ds->numObjects(); i++) {
	dynoObject *obj = sim->ds->getObject(i);
	if (IS_OF_TYPE(obj, dynoContactor, 1)) {
	  dynoContactor *dc = (dynoContactor *)obj;
	  if (dc) {
	    if (synDisp->verboseLevel >= SO_INFO) {
	      logPrintf("found terrain model; dc = %p\n", dc);
	    }
	    if (synDisp->verboseLevel >= SO_INFO) {
	      logPrintf("createObjDisplay: Found dynoCollisionDetector\n",
			dc->cd ? dc->cd->objects->n : 0);
	    }
	    for (int j = 0; j < dc->cd->obstacles->n; j++) {
	      cdPolyhedronObstacle *o = dc->cd->getObstacle(j);
	      if (synDisp->verboseLevel >= SO_INFO) {
		logPrintf("  creating mpoly display\n");
	      }
	      new mpolyGLDisplay(o->p, synDisp);
	    }
	    break;
	  }
	} 
      }
    }
  }

  if (pushedContext) {
    parser->popContext();
  }

  synDisp->updateDisplay();
  fl_raise_form(synDisp->glform->synGLForm);
#if 0
  while (fl_XEventsQueued(0) > 0) {
    fl_check_forms();
  }
#endif
  synDisp->updateDisplay();
  return synDisp;
}

int createObjDisplay(synObject *c, synDisplay *d) {
  int handled = 0;

  synGLDisplay *synDisp = (synGLDisplay *)d;

  if (IS_OF_TYPE(c, payload, 1)) {
    new payloadGLDisplay((payload *)c, synDisp);
  } else if (d->displayPaths && IS_OF_TYPE(c, path, 1)) {
#if 0
    new pathDisplay((path *)c, synDisp);
    handled = 1;
#endif	
  } 
  return handled;
}
