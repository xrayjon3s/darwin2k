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

#ifndef INCsvdSupport_h
#define INCsvdSupport_h

extern int ludVerboseLevel;
extern int nullspaceVerboseLevel;

void setMinSV(double s);
int doSVD(const matrix &A, vector &x, 
	  const vector &b, int *rank = NULL, double *omega = NULL,
	  matrix *nullSpace = NULL, const int *unusedRows = NULL, 
	  const int *unusedCols = NULL);
int doSVD2(const matrix &A11, const matrix &A12, const matrix &A2,
	   vector &x, const vector &b1, const vector &b2,
	   const int *unused);
int pseudoInverse(const matrix &A, matrix &inv);
int findNullspace(const matrix &A, matrix &NS,
		  int *unusedRows = NULL, int *unusedCols = NULL);

int doLUD(const matrix &A, vector &x, const vector &b, 
	  const int *unused = NULL);

void freeSVDList(void);
void freeLUDList(void);


#endif /* INCsvdSupport_h */
