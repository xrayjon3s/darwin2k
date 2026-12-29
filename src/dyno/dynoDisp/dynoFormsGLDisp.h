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
//   $Id: dynoFormsGLDisp.h,v 1.4 2005/08/16 17:51:05 xrayjones Exp $
//
// Change history:
//   $Log: dynoFormsGLDisp.h,v $
//   Revision 1.4  2005/08/16 17:51:05  xrayjones
//   Fixing payload stuff
//
//   Revision 1.3  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCdynoFormsGLDisp_h
#define INCdynoFormsGLDisp_h

#include <forms.h>
#ifdef D2K_INTERNAL
#include <containers.h>
#include <dynoDisp.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/dynoDisp.h>
#endif
#include "gl_canvas.h"
#include "dynoGLDisp.h"
#include "dynoGLForm.h"

//////////////////////////////////////////////////////////////////////
// dynoGLDisplay - display code for openGL display
//////////////////////////////////////////////////////////////////////
class dynoFormsGLDisplay : public dynoGLDisplay {
 public:
  FD_dynoGLForm *glform;
  Window glwin;
  int quit;

  MAKE_COVER_FUNCTIONS_NO_CONS(dynoFormsGLDisplay);
  DECLARE_PARENT_CLASS(dynoGLDisplay);

  dynoFormsGLDisplay(int Xsize = -1, int Ysize = -1, const char *Name = NULL);
  ~dynoFormsGLDisplay(void);

  // virtual function from dynoGLDisplay
  void setWinSize(void);
  void swapBuffers(void);
  int updateDisplay(void);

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

#endif /* INCdynoFormsGLDisp_h */
