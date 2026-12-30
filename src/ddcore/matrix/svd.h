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
 * @memo Solution of linear systems with several decompositions
 *
 * Rows and columns are skipped if their entry in the arrays 'unused',
 * 'unusedRows' and 'unusedCols' is not zero.  The elements of the solution for
 * unused columns are zero.
 */
//@{

/// Sets the minimum singular value that should considered OK
void setMinSV(double s);

/** Solves the system Ax = b using SVD.  If there are several solutions, x is
 * the one with the smallest norm, and if there is none, the one with the least
 * squared error.
 * @param rank number of singular values that are not zero
 * @param omega product of these singular values
 * @param nullSpace see findNullspace; not changed if A has none
 * @param relativeTol singular values below this fraction of the largest one
 * count as zero, too
 * @return 0 if the columns of A are linearly independent, 1 if not, or -1 if
 * the decomposition failed
 */
int doSVD(const matrix &A, vector &x, const vector &b, int *rank = NULL,
          double *omega = NULL, matrix *nullSpace = NULL,
          const int *unusedRows = NULL, const int *unusedCols = NULL,
          double relativeTol = 0);

/** Stores the pseudoinverse of 'A' in 'inv'.  Returns 1 on success, 0 on
 * failure
 */
int pseudoInverse(const matrix &A, matrix &inv);

/** Stores the basis vectors of the nullspace of A into the columns of NS,
 * resizing NS as necessary.  The vectors are orthonormal, so the projection
 * onto the nullspace is NS*transpose(NS).
 * @return 1, or 0 if there is no nullspace (NS is not changed then)
 */
int findNullspace(const matrix &A, matrix &NS, const int *unusedRows = NULL,
                  const int *unusedCols = NULL);

/** Solves the system Ax = b using an LU decomposition. If A is singular up to
 * rounding, uses doSVD() instead, or returns 0 if 'trySVD' is 0.  It also
 * counts as singular if a pivot is smaller than the fraction 'relativeTol' of
 * the largest one.
 */
int doLUD(const matrix &A, vector &x, const vector &b, const int *unused = NULL,
          int trySVD = 1, double relativeTol = 0);

/** Solves A*x = b, where A is a symmetric positive definite (SPD) matrix.
 * @return Returns 1 if A was SPD, 0 if not
 */
int choleskySolve(const matrix &A, vector &x, const vector &b,
                  const int *unused = NULL);

//@}

#endif /* INCsvdSupport_h */
