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

#ifndef INCmatrixAux_h
#define INCmatrixAux_h

class matrix;
class triple;
class vector;
class quaternion;
class tmatrix;

int choleskySolve(const matrix &A, vector &x, const vector &b, 
		  matrix &workspace,
		  const int *ignore);
int choleskyInverse(const matrix &A, matrix &Ainv, const int *ignore);

triple getVectorFromTmatrix(tmatrix m, int which);
void composeTmatrix(tmatrix &m, 
		    const triple &X, const triple &Y, const triple &Z, 
		    const triple &offset);
void composeTmatrix(tmatrix &m, const quaternion &q, const triple &t);
void composeTmatrix(tmatrix &m, const matrix &ma, const triple &t);
void decomposeTmatrix(quaternion &q, triple &t, const tmatrix &m);
//
// Jacobian convenience functions
//
void getColumnFromJacobian(matrix &J, int col, triple &v, triple &omega);
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v, 
			   const triple &omega);
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v); 
void clearBlockInJacobian(matrix &J, int row, int col, int nr, int nc);
void putBlockIntoJacobian(matrix &J, matrix &subJ, int row, int col);

triple computeOmega(quaternion q0, quaternion q1, double dt);
void makeProjectionMatrixFromTriple(const triple &v, matrix &m);
matrix outerProduct(const vector &v1, const vector &v2);
int isNan(volatile double x);
int isNan(const triple &x);

// checks to see if matrix needs to be resized; if so, does it
inline void resizeMatrix(matrix &m, int nrows, int ncols) {
  if (m.nrows() != nrows || m.ncols() != ncols) {
    m.resize(nrows, ncols);
  }
}

// checks to see if vector needs to be resized; if so, does it
inline void resizeVector(vector &v, int size) {
  if (v.size() != size) v.resize(size);
}



void printMvector(const vector &v, int numdigits = 3);
void printMatrix(const matrix &v, int numdigits = 3);
void printTriple(const triple &t, int numdigits = 3);
void printQuaternion(const quaternion &q, int numdigits = 3);

#define PRINT_VECTOR(v) {logPrintf("%s: ", #v); printMvector(v); logPrintf("\n");}
#define PRINT_MATRIX(m) {logPrintf("%s: \n", #m); printMatrix(m); logPrintf("\n");}
#define PRINT_TRIPLE(t) {logPrintf("%s: ", #t); printTriple(t); logPrintf("\n");}
#define PRINT_QUATERNION(q) {logPrintf("%s: ", #q); printQuaternion(q); logPrintf("\n");}

#define VPRINT_VECTOR(v, d) logPrintf("%s: ", #v); printMvector(v, d); logPrintf("\n");
#define VPRINT_MATRIX(m, d) logPrintf("%s: \n", #m); printMatrix(m, d); logPrintf("\n");
#define VPRINT_TRIPLE(t, d) logPrintf("%s: ", #t); printTriple(t, d); logPrintf("\n");
#define VPRINT_QUATERNION(t, d) logPrintf("%s: ", #t); printQuaternion(t, d); logPrintf("\n");

#define LPRINT_VECTOR(v) logPrintf("%s: ", #v); printMvector(v, 9); logPrintf("\n");
#define LPRINT_MATRIX(m) logPrintf("%s: \n", #m); printMatrix(m, 9); logPrintf("\n");
#define LPRINT_TRIPLE(t) logPrintf("%s: ", #t); printTriple(t, 9); logPrintf("\n");
#define LPRINT_QUATERNION(t) logPrintf("%s: ", #t); printQuaternion(t, 9); logPrintf("\n");

#define PRINT_TMATRIX(m) printf("%s: \n", #m); m.print(stdout); printf("\n");

#endif /* INCmatrixAux_h */
