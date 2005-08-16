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
//   $Id: synGLForm.h,v 1.4 2005/08/16 17:50:55 xrayjones Exp $
//
// Change history:
//   $Log: synGLForm.h,v $
//   Revision 1.4  2005/08/16 17:50:55  xrayjones
//   Fixing payload stuff
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/** Header file generated with fdesign on Fri May 19 11:27:38 2000.**/

#ifndef FD_synGLForm_h_
#define FD_synGLForm_h_

#include "GL/gl.h"
#include "GL/glx.h"
#include "gl_canvas.h"

/** Callbacks, globals and object handlers **/
extern void glSceneCB(FL_OBJECT *, long);


/**** Forms and Objects ****/
typedef struct {
	FL_FORM *synGLForm;
	void *vdata;
	char *cdata;
	long  ldata;
	FL_OBJECT *glScene;
} FD_synGLForm;

extern FD_synGLForm * create_form_synGLForm(void);

#endif /* FD_synGLForm_h_ */
