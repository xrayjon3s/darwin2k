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
//   $Id: synGLForm.cxx,v 1.7 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: synGLForm.cxx,v $
//   Revision 1.7  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/* Form definition file generated with fdesign. */

#define D2K_INTERNAL
#include "forms.h"
#include <stdlib.h>
#include "synGLForm.h"

#define XSIZE 320
#define YSIZE 240

FD_synGLForm *create_form_synGLForm(void) {
  FL_OBJECT *obj;
  FD_synGLForm *fdui = (FD_synGLForm *)fl_calloc(1, sizeof(*fdui));

  fdui->synGLForm = fl_bgn_form(FL_NO_BOX, XSIZE, YSIZE);
  obj = fl_add_box(FL_UP_BOX, 0, 0, XSIZE, YSIZE, "");
  fdui->glScene = obj =
      fl_add_glcanvas(FL_NORMAL_CANVAS, 0, 0, XSIZE, YSIZE, "");
  if (!obj) {
    fprintf(stderr, "ERROR in create_form_synGLForm!\n");
    fprintf(stderr, "  couldn't add glcanvas!\n");
    return NULL;
  }
  fl_set_object_boxtype(obj, FL_NO_BOX);
  fl_set_object_callback(obj, glSceneCB, 0);
  fl_end_form();

  fdui->synGLForm->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/
