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
//   $Id: dynoGLForm.cxx,v 1.3 2005/08/16 17:51:05 xrayjones Exp $
//
// Change history:
//   $Log: dynoGLForm.cxx,v $
//   Revision 1.3  2005/08/16 17:51:05  xrayjones
//   Fixing payload stuff
//
//   Revision 1.2  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/* Form definition file generated with fdesign. */

#define D2K_INTERNAL
#include "forms.h"
#include <stdlib.h>
#include "dynoGLForm.h"
#include "gl_canvas.h"

FD_dynoGLForm *create_form_dynoGLForm(void) {
  FL_OBJECT *obj;
  FD_dynoGLForm *fdui = (FD_dynoGLForm *)fl_calloc(1, sizeof(*fdui));

  fdui->dynoGLForm = fl_bgn_form(FL_NO_BOX, 640, 480);
  obj = fl_add_box(FL_UP_BOX, 0, 0, 640, 480, "");
  fdui->glScene = obj = fl_add_glcanvas(FL_NORMAL_CANVAS, 0, 0, 640, 480, "");
  fl_set_object_boxtype(obj, FL_NO_BOX);
  fl_set_object_callback(obj, glSceneCB, 0);
  fl_end_form();

  fdui->dynoGLForm->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/
