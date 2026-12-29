//######################################################################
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
//   $Id: matrixAux.h,v 1.10 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: matrixAux.h,v $
//   Revision 1.10  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.9  2002/02/23 21:57:45  xrayjones
//   Fixed bug in operator==(matrix &, matrix&)
//
//   Revision 1.8  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCmatrixAux_h
#define INCmatrixAux_h

#ifdef D2K_INTERNAL
#include <matrix.h>
#else
#include <darwin2k/matrix.h>
#endif

/** @name matrixAux.h
 * @memo Miscellaneous non-member functions for math classes.
 */
//@{

class matrix;
class triple;
class vector;
class quaternion;
class tmatrix;

/** Solves A*x = b for x, where A is a symmetric positive definite (SPD)
 * matrix and x and b are vectors.  'workspace' is a workspace matrix
 * of the same dimensions as A, and the rows and columns indicated by
 * 'ignore' are skipped.
 * @return Returns 1 if A was SPD, 0 if not
 */
int choleskySolve(const matrix &A, vector &x, const vector &b,
                  matrix &workspace, const int *ignore);

/** computes the inverse of A and stores it in Ainv, if A is symmetric
 * positive definite (SPD). Skips rows and columns indicated by 'ignore'.
 * @return Returns 1 if A was SPD, 0 if not
 */
int choleskyInverse(const matrix &A, matrix &Ainv, const int *ignore);

/// returns the first 3 elements of the i'th column of m
triple getVectorFromTmatrix(tmatrix m, int i);

/// composes a tmatrix m from three basis vectors and a translation
void composeTmatrix(tmatrix &m, const triple &X, const triple &Y,
                    const triple &Z, const triple &offset);

/// composes a tmatrix m with the given rotation and translation
void composeTmatrix(tmatrix &m, const quaternion &q, const triple &t);

/// composes a tmatrix m with the given rotation and translation
void composeTmatrix(tmatrix &m, const matrix &ma, const triple &t);

/// decomposes a tmatrix into a quaternion and translation vector
void decomposeTmatrix(quaternion &q, triple &t, const tmatrix &m);

/** gets the linear and angular differential vectors from the indicated
 * column of the jacobian matrix J
 */
void getColumnFromJacobian(matrix &J, int col, triple &v, triple &omega);

/** puts the linear and angular differential vectors into the indicated
 * column of the jacobian matrix J
 */
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v,
                           const triple &omega);

/** puts the linear differential velocities into the indicated
 * column of the jacobian matrix J
 */
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v);

/// clears an nr x nc block in J starting at (row, col)
void clearBlockInJacobian(matrix &J, int row, int col, int nr, int nc);

/// copies a submatrix into J starting at (row, col) in J
void putBlockIntoJacobian(matrix &J, matrix &subJ, int row, int col);

/** computes the angular velocity that causes a rotation from q0 to q1
 * over a time dt
 */
triple computeOmega(quaternion q0, quaternion q1, double dt);

/// creates a 3x3 projection matrix that removes components along v
void makeProjectionMatrixFromTriple(const triple &v, matrix &m);

/// computes the outer product (i.e. v1*transpose(v2)) of v1 and v2
matrix outerProduct(const vector &v1, const vector &v2);

/// returns 1 if x is not a number, 0 otherwise
int isNan(volatile double x);

/// returns 1 if none of x's components are NaNs, 0 otherwise
int isNan(const triple &x);

/// checks to see if matrix needs to be resized; if so, does it
inline void resizeMatrix(matrix &m, int nrows, int ncols) {
  if (m.nrows() != nrows || m.ncols() != ncols) {
    m.resize(nrows, ncols);
  }
}

/// checks to see if vector needs to be resized; if so, does it
inline void resizeVector(vector &v, int size) {
  if (v.size() != size) v.resize(size);
}

/// prints a vector with the indicated number of digits after the decimal
void printVector(const vector &v, int numdigits = 3);

/// prints a matrix with the indicated number of digits after the decimal
void printMatrix(const matrix &v, int numdigits = 3);

/// prints a triple with the indicated number of digits after the decimal
void printTriple(const triple &t, int numdigits = 3);

/// prints a quaternion with the indicated number of digits after the decimal
void printQuaternion(const quaternion &q, int numdigits = 3);

/// prints a vector and its name
#define PRINT_VECTOR(v)    \
  {                        \
    logPrintf("%s: ", #v); \
    printVector(v);        \
    logPrintf("\n");       \
  }

/// prints a matrix and its name
#define PRINT_MATRIX(m)      \
  {                          \
    logPrintf("%s: \n", #m); \
    printMatrix(m);          \
    logPrintf("\n");         \
  }

/// prints a triple and its name
#define PRINT_TRIPLE(t)    \
  {                        \
    logPrintf("%s: ", #t); \
    printTriple(t);        \
    logPrintf("\n");       \
  }

/// prints a quaternion and its name
#define PRINT_QUATERNION(q) \
  {                         \
    logPrintf("%s: ", #q);  \
    printQuaternion(q);     \
    logPrintf("\n");        \
  }

/// prints a vector and its name with the indicated number of digits
#define VPRINT_VECTOR(v, d) \
  {                         \
    logPrintf("%s: ", #v);  \
    printVector(v, d);      \
    logPrintf("\n");        \
  }

/// prints a matrix and its name with the indicated number of digits
#define VPRINT_MATRIX(m, d)  \
  {                          \
    logPrintf("%s: \n", #m); \
    printMatrix(m, d);       \
    logPrintf("\n");         \
  }

/// prints a triple and its name with the indicated number of digits
#define VPRINT_TRIPLE(t, d) \
  {                         \
    logPrintf("%s: ", #t);  \
    printTriple(t, d);      \
    logPrintf("\n");        \
  }

/// prints a quaternion and its name with the indicated number of digits
#define VPRINT_QUATERNION(t, d) \
  {                             \
    logPrintf("%s: ", #t);      \
    printQuaternion(t, d);      \
    logPrintf("\n");            \
  }

/// prints a vector and its name with excessive significant digits
#define LPRINT_VECTOR(v)   \
  {                        \
    logPrintf("%s: ", #v); \
    printVector(v, 9);     \
    logPrintf("\n");       \
  }

/// prints a matrix and its name with excessive significant digits
#define LPRINT_MATRIX(m)     \
  {                          \
    logPrintf("%s: \n", #m); \
    printMatrix(m, 9);       \
    logPrintf("\n");         \
  }

/// prints a triple and its name with excessive significant digits
#define LPRINT_TRIPLE(t)   \
  {                        \
    logPrintf("%s: ", #t); \
    printTriple(t, 9);     \
    logPrintf("\n");       \
  }

/// prints a quaternion and its name with excessive significant digits
#define LPRINT_QUATERNION(t) \
  {                          \
    logPrintf("%s: ", #t);   \
    printQuaternion(t, 9);   \
    logPrintf("\n");         \
  }

/// prints a tmatrix and its name
#define PRINT_TMATRIX(m)     \
  {                          \
    logPrintf("%s: \n", #m); \
    m.print(stdout);         \
    printf("\n");            \
  }

//@}

#endif /* INCmatrixAux_h */
