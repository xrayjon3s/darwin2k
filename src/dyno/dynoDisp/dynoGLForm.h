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
//   $Id: dynoGLForm.h,v 1.2 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: dynoGLForm.h,v $
//   Revision 1.2  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/** Header file generated with fdesign on Fri May 19 11:27:38 2000.**/

#ifndef FD_dynoGLForm_h_
#define FD_dynoGLForm_h_

/** Callbacks, globals and object handlers **/
extern void glSceneCB(FL_OBJECT *, long);


/**** Forms and Objects ****/
typedef struct {
	FL_FORM *dynoGLForm;
	void *vdata;
	char *cdata;
	long  ldata;
	FL_OBJECT *glScene;
} FD_dynoGLForm;

extern FD_dynoGLForm * create_form_dynoGLForm(void);

#endif /* FD_dynoGLForm_h_ */
