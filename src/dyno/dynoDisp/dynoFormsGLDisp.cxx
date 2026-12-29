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
//   $Id: dynoFormsGLDisp.cxx,v 1.6 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: dynoFormsGLDisp.cxx,v $
//   Revision 1.6  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// dynoFormsGLDisp.cxx - XForms code for use with OpenGL
//
//   much of the GL guts for setting up the window, display, and
//   arcBall code was provided by Jeff Smith.
//
//////////////////////////////////////////////////////////////////////
#define D2K_INTERNAL
#include <systemIncs.h>
#include <dynoGlobals.h>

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

#include "dynoFormsGLDisp.h"

//////////////////////////////////////////////////////////////////////
//
// constants and global variables
//
//////////////////////////////////////////////////////////////////////

// In dynoGLDisp.cxx
extern void updateParams(triple &lookAt, triple &eyePos,
                         const triple &viewTranslation);

// Internal constants
static int readBuf[256];

// arcball data
extern BallData ball;
extern HVect vNow;

// arcball controls
#define NODRAG 0
#define SPIN 1
#define DOLLY 2
#define ZOOM 3

// Mouse button stuff
double start_x, start_y;

void screenToGl(int x, int y, int w, int h, double *glx, double *gly,
                double *glz, int *viewport, int flags = 0);

DEFINE_CLASS_ID(dynoFormsGLDisplay);

int formsInitialized = 0;

//////////////////////////////////////////////////////////////////////
//
// dynoFormsGLDisplay class methods
//
//////////////////////////////////////////////////////////////////////
dynoFormsGLDisplay::dynoFormsGLDisplay(int Xsize, int Ysize, const char *Name)
    : dynoGLDisplay(Xsize, Ysize, Name) {
  int n = 1;
  char *dummy = "dummy";
  quit = 0;

  /* create display */
  if (!formsInitialized) {
    fl_initialize(&n, &dummy, "Evaluator", NULL, 0);
    formsInitialized = 1;
  }
  glform = create_form_dynoGLForm();

  // install event handlers for our OpenGL canvas
  fl_add_canvas_handler(glform->glScene, KeyPress, canvasKeyCB, this);
  fl_add_canvas_handler(glform->glScene, Expose, canvasExposeCB, this);
  fl_add_canvas_handler(glform->glScene, ConfigureNotify, canvasResizeCB, this);
  fl_add_canvas_handler(glform->glScene, MotionNotify, canvasMotionCB, this);
  fl_add_canvas_handler(glform->glScene, ButtonPress, canvasButtonCB, this);
  fl_add_canvas_handler(glform->glScene, ButtonRelease, canvasButtonCB, this);

  fl_show_form(glform->dynoGLForm, FL_FREE_SIZE, FL_FULLBORDER, "name");
  fl_get_glcanvas_attributes(glform->glScene, readBuf);

  if (verboseLevel >= SO_DEBUG) {
    for (int i = 0; readBuf[i] != None; i++) {
      printf("readBuf[%d] = %d\n", i, readBuf[i]);
    }
  }

  // get the canvas id, and do one complete run-through of all
  //  visual and state-update routines
  glwin = fl_get_canvas_id(glform->glScene);
}

dynoFormsGLDisplay::~dynoFormsGLDisplay(void) {
  if (verboseLevel >= SO_INFO) logPrintf("deleting dynoFormsGLDisplay\n");
  if (glform->dynoGLForm) {
    fl_hide_form(glform->dynoGLForm);
    fl_free_form(glform->dynoGLForm);
  }
}

//
// dynoFormsGLDisplay::setUpScene() - Set up graphics
//
void dynoFormsGLDisplay::setWinSize(void) {
  FL_Coord w, h;
  fl_set_form_size(glform->dynoGLForm, params.xsize, params.ysize);
  fl_get_winsize(glwin, &w, &h);
  xsize = w;
  ysize = h;
}

void dynoFormsGLDisplay::swapBuffers(void) {
  glXSwapBuffers(fl_display, glwin);
}

int dynoFormsGLDisplay::updateDisplay(void) {
  drawScene();
  do {
    fl_check_forms();
  } while (_paused);

  return quit;
}

int dynoFormsGLDisplay::canvasExposeCB(FL_OBJECT *obj, Window win, int w, int h,
                                       XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  disp->drawScene();
  return 1;
}

int dynoFormsGLDisplay::canvasResizeCB(FL_OBJECT *obj, Window win, int w, int h,
                                       XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  disp->setSize(w, h);
  disp->drawScene();
  return 1;
}

//
// Handle an X ButtonPress or ButtonRelease event.
//
int dynoFormsGLDisplay::canvasButtonCB(FL_OBJECT *obj, Window win, int w, int h,
                                       XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  double x, y;
  XButtonEvent *ev = (XButtonEvent *)xev;

  x = (2.0 * ev->x) / w - 1.0;
  y = (2.0 * (h - ev->y - 1.0)) / h - 1.0;

  // If we are using the Arcball control
  //
  if (disp->manipulateScene) {
    // Left mouse-button
    if (ev->button == Button1) {
      // Press
      if (ev->type == ButtonPress) {
        disp->draggingActive = SPIN;
        Ball_BeginDrag(&ball);
      } else {
        Ball_EndDrag(&ball);
        disp->draggingActive = NODRAG;

        // Adjust the modelmatrix
        HMatrix mNow;
        Ball_Value(&ball, mNow);
        /*
        for (i=0; i<4; i++)
          for (j=0; j<4; j++)
            modelviewMatrix[i][j] = mNow[i][j];
        */
      }
    } else if (ev->button == Button2) {
      // Middle mouse-button controls dollying
      if (ev->type == ButtonPress) {
        disp->draggingActive = DOLLY;
        start_x = x;
        start_y = y;
      }
      // release
      else
        disp->draggingActive = NODRAG;
    }
    // Right mouse-button controls zooming
    else if (ev->button == Button3) {
      // press
      if (ev->type == ButtonPress) {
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

//
// Handle X  MotionNotify events (mouse motion)
//
int dynoFormsGLDisplay::canvasMotionCB(FL_OBJECT *obj, Window win, int w, int h,
                                       XEvent *xev, void *ud) {
  dynoGLDisplay *disp = (dynoGLDisplay *)ud;
  double x, y;
  XMotionEvent *ev = (XMotionEvent *)xev;

  // screenToGl(ev->x, ev->y, w, h, &x, &y, &z, disp->viewport);

  vNow.x = (2.0 * ev->x) / w - 1.0;
  vNow.y = (2.0 * (h - ev->y - 1.0)) / h - 1.0;

  x = vNow.x;
  y = vNow.y;

  Ball_Mouse(&ball, vNow);
  Ball_Update(&ball, -1);

  if (disp->draggingActive == DOLLY) {
    double scaling = 2.0;
    disp->viewTranslation +=
        triple(scaling * (x - start_x), scaling * (y - start_y), 0.0);
    updateParams(disp->params.lookAt, disp->params.eyePos,
                 disp->viewTranslation);
    disp->viewTranslation(0) = 0;
    disp->viewTranslation(1) = 0;
    disp->loadProjectionMatrix();
    start_x = x;
    start_y = y;
  } else if (disp->draggingActive == ZOOM) {
    double scaling = 2.0;
    disp->viewTranslation += triple(0, 0, scaling * (start_y - y));
    disp->loadProjectionMatrix();
    start_y = y;
  }

  if (disp->draggingActive) {
    disp->drawScene();
  }
  return 0;
}

void glSceneCB(FL_OBJECT *obj, long dummy) {}

int dynoFormsGLDisplay::canvasKeyCB(FL_OBJECT *ob, Window win, int w, int h,
                                    XEvent *xev, void *ud) {
  XKeyEvent *ev = (XKeyEvent *)xev;
  dynoFormsGLDisplay *disp = (dynoFormsGLDisplay *)ud;

  printf("event.\n");
  fflush(stdout);

  if (ev->type == KeyPress) {
    printf("key: %d\n", ev->keycode);
    switch (ev->keycode) {
      case KEY_Q:
        disp->quit = 1;
        break;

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
        disp->_paused = 1 - disp->_paused;
        break;

      default:
        break;
    }
  }
  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// initDisplay
//
//////////////////////////////////////////////////////////////////////
dynoDisplay *initDisplay(dynamicSystem *ds, paramParser *parser) {
  int i;

  logPrintf("in initDisplay\n");

  dynoGLDisplay *dynoDisp = new dynoFormsGLDisplay;

  if (parser) dynoDisp->parseDisplayVariables(parser);
  dynoDisp->setUpScene();

  for (i = 0; i < ds->numMechs(); i++) {
    dynoDisp->addMechanism(ds->getMech(i), dynoDisplay::NONE);
  }

  for (i = 0; i < ds->numObjects(); i++) {
    dynoObject *comp = ds->getObject(i);
    if (IS_OF_TYPE(comp, dynoContactor, 1)) {
      dynoContactor *dc = (dynoContactor *)comp;
      new dynoCollisionGLDisplay(dc->cd, dynoDisp);
    }
  }
  dynoDisp->updateDisplay();

  return dynoDisp;
}
