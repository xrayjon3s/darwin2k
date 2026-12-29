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
//   $Id: svd.h,v 1.5 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: svd.h,v $
//   Revision 1.5  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.4  2002/03/20 16:49:33  xrayjones
//   Bug fixes
//
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsvdSupport_h
#define INCsvdSupport_h

#ifdef D2K_INTERNAL
#include <matrix.h>
#else
#include <darwin2k/matrix.h>
#endif

/** @name svd.h
 * @memo Header file for SVD, LUD, and support functions
 */
//@{

extern int ludVerboseLevel;
extern int nullspaceVerboseLevel;

/// Sets the minimum singular value that should considered OK
void setMinSV(double s);

/// Solves the system Ax = b using SVD.
int doSVD(const matrix &A, vector &x, const vector &b, int *rank = NULL,
          double *omega = NULL, matrix *nullSpace = NULL,
          const int *unusedRows = NULL, const int *unusedCols = NULL);

// no longer used
int doSVD2(const matrix &A11, const matrix &A12, const matrix &A2, vector &x,
           const vector &b1, const vector &b2, const int *unused);

/** Stores the pseudoinverse of 'A' in 'inv'.  Returns 1 on success, 0 on
 * failure
 */
int pseudoInverse(const matrix &A, matrix &inv);

/** Stores the basis vectors of the Nullspace of A into NS, resizing NS
 * as necessary.
 */
int findNullspace(const matrix &A, matrix &NS, int *unusedRows = NULL,
                  int *unusedCols = NULL);

/** Solves the system Ax = b using an LU decomposition
 */
int doLUD(const matrix &A, vector &x, const vector &b, const int *unused = NULL,
          int trySVD = 1);

/** Frees matrices used during multiple calls to doSVD, which tries to
 * recycle matrices to reduce memory fragmentation
 */
void freeSVDList(void);

/** Frees matrices used during multiple calls to doLUD, which tries to
 * recycle matrices to reduce memory fragmentation
 */
void freeLUDList(void);

//@}

#endif /* INCsvdSupport_h */
