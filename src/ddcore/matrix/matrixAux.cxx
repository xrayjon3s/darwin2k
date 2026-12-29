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
//   $Id: matrixAux.cxx,v 1.8 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: matrixAux.cxx,v $
//   Revision 1.8  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>
#include <mathClasses.h>

int isNan(const triple &x) { return isNan(x(0)) || isNan(x(1)) || isNan(x(2)); }

int isNan(volatile double x) {
  volatile double y = x;

  if (x != y) {
    return 1;
  }
  return 0;
}

#if 0
quaternion matrixToQuaternion(const matrix &m) {
  quaternion q;
  double temp;
  int which;

  if(m.nrows() != m.ncols()) {
    logError("matrixToQuaternion");
    logPrintf("Non-square matrix");
    return 0;
  } else if(m.nrows() != 3 && m.nrows() != 4) {
    logError("matrixToQuaternion");
    logPrintf("Matrix must be 3x3 or 4x4");
    return 0;
  }
  
  q.r = (1 + m.elt(0,0) + m.elt(1,1) + m.elt(2,2)) / 4; 
  q.i = (1 + m.elt(0,0) - m.elt(1,1) - m.elt(2,2)) / 4;
  q.j = (1 - m.elt(0,0) + m.elt(1,1) - m.elt(2,2)) / 4;
  q.k = (1 - m.elt(0,0) - m.elt(1,1) + m.elt(2,2)) / 4;
  
  temp = q.r;
  which = 1;
  if (q.i > temp) {
    temp = q.i;
    which = 2;
  } 
  if (q.j > temp) {
    temp = q.j;
    which = 3;
  } 
  if (q.k > temp) {
    which = 4;
  } 

  switch(which) {
  case 1:
    q.r = sqrt(q.r);
    temp = 1.0/(4.0*q.r);
    q.i = (m.elt(2,1) - m.elt(1,2)) * temp;
    q.j = (m.elt(0,2) - m.elt(2,0)) * temp;
    q.k = (m.elt(1,0) - m.elt(0,1)) * temp;
    break;
  case 2:
    q.i = sqrt(q.i);
    temp = 1.0/(4.0*q.i);
    q.r = (m.elt(2,1) - m.elt(1,2)) * temp;
    q.j = (m.elt(0,1) + m.elt(1,0)) * temp;
    q.k = (m.elt(0,2) + m.elt(2,0)) * temp;
    break;
  case 3:
    q.j = sqrt(q.j);
    temp = 1.0/(4.0*q.j);
    q.r = (m.elt(0,2) - m.elt(2,0)) * temp;
    q.i = (m.elt(0,1) + m.elt(1,0)) * temp;
    q.k = (m.elt(1,2) + m.elt(2,1)) * temp;
    break;
  case 4:
    q.k = sqrt(q.k);
    temp = 1.0/(4.0*q.k);
    q.r = (m.elt(1,0) - m.elt(0,1)) * temp;
    q.i = (m.elt(0,2) + m.elt(2,0)) * temp;
    q.j = (m.elt(1,2) + m.elt(2,1)) * temp;
    break;
  }

  return q;
}


quaternion tmatrixToQuaternion(const tmatrix &m) {
  quaternion q;
  double temp;
  int which;

  q.r = (1 + m[0][0] + m[1][1] + m[2][2]) / 4;
  q.i = (1 + m[0][0] - m[1][1] - m[2][2]) / 4;
  q.j = (1 - m[0][0] + m[1][1] - m[2][2]) / 4;
  q.k = (1 - m[0][0] - m[1][1] + m[2][2]) / 4;
  
  temp = q.r;
  which = 1;
  if (q.i > temp) {
    temp = q.i;
    which = 2;
  } 
  if (q.j > temp) {
    temp = q.j;
    which = 3;
  } 
  if (q.k > temp) {
    which = 4;
  } 

  switch(which) {
  case 1:
    q.r = sqrt(q.r);
    temp = 1.0/(4.0*q.r);
    q.i = (m[2][1] - m[1][2]) * temp;
    q.j = (m[0][2] - m[2][0]) * temp;
    q.k = (m[1][0] - m[0][1]) * temp;
    break;
  case 2:
    q.i = sqrt(q.i);
    temp = 1.0/(4.0*q.i);
    q.r = (m[2][1] - m[1][2]) * temp;
    q.j = (m[0][1] + m[1][0]) * temp;
    q.k = (m[0][2] + m[2][0]) * temp;
    break;
  case 3:
    q.j = sqrt(q.j);
    temp = 1.0/(4.0*q.j);
    q.r = (m[0][2] - m[2][0]) * temp;
    q.i = (m[0][1] + m[1][0]) * temp;
    q.k = (m[1][2] + m[2][1]) * temp;
    break;
  case 4:
    q.k = sqrt(q.k);
    temp = 1.0/(4.0*q.k);
    q.r = (m[1][0] - m[0][1]) * temp;
    q.i = (m[0][2] + m[2][0]) * temp;
    q.j = (m[1][2] + m[2][1]) * temp;
    break;
  }

  return q;
}
#endif

void composeTmatrix(tmatrix &m, const triple &X, const triple &Y,
                    const triple &Z, const triple &offset) {
  int i, j;

  for (i = 0, j = 0; i < 3; i++) {
    m.m[j++] = X(i);
    m.m[j++] = Y(i);
    m.m[j++] = Z(i);
    m.m[j++] = offset(i);
  }
  bzero(m.m + 12, 3 * sizeof(double));
  m.m[15] = 1.0;
}

void composeTmatrix(tmatrix &m, const quaternion &q, const triple &t) {
  m = q;
  m[0][3] = t(0);
  m[1][3] = t(1);
  m[2][3] = t(2);
  bzero(m[3], 3 * sizeof(double));
  m[3][3] = 1.0;
}

void decomposeTmatrix(quaternion &q, triple &t, const tmatrix &m) {
  q = quaternion(m);
  t(0) = m[0][3];
  t(1) = m[1][3];
  t(2) = m[2][3];
}

void composeTmatrix(tmatrix &m, const matrix &ma, const triple &t) {
  int i;

  m = ma;
  for (i = 0; i < 3; i++) {
    m(i, 3) = t(i);
  }
  bzero(m[3], 3 * sizeof(double));
  m(3, 3) = 1.0;
}

/////////////////////////////////////////////////////////////////////////////
//
//  gets a column vector from the Jacobian, returns it in v and omega
//
/////////////////////////////////////////////////////////////////////////////
void getColumnFromJacobian(matrix &J, int col, triple &v, triple &omega) {
  v(0) = J(0, col);
  v(1) = J(1, col);
  v(2) = J(2, col);

  omega(0) = J(3, col);
  omega(1) = J(4, col);
  omega(2) = J(5, col);
}

/////////////////////////////////////////////////////////////////////////////
//
// puts v and omega into the specified column of the Jacobian J
//
/////////////////////////////////////////////////////////////////////////////
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v,
                           const triple &omega) {
  J(startRow, col) = v(0);
  J(startRow + 1, col) = v(1);
  J(startRow + 2, col) = v(2);

  J(startRow + 3, col) = omega(0);
  J(startRow + 4, col) = omega(1);
  J(startRow + 5, col) = omega(2);
}

/////////////////////////////////////////////////////////////////////////////
//
// puts v into the specified column of the Jacobian J
//
/////////////////////////////////////////////////////////////////////////////
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v) {
  J(startRow, col) = v(0);
  J(startRow + 1, col) = v(1);
  J(startRow + 2, col) = v(2);
}

void putBlockIntoJacobian(matrix &J, matrix &subJ, int row, int col) {
  int i, j;

  for (i = 0; i < subJ.nrows(); i++) {
    for (j = 0; j < subJ.ncols(); j++) {
      J(row + i, col + j) = subJ(i, j);
    }
  }
}

void clearBlockInJacobian(matrix &J, int row, int col, int nr, int nc) {
  int i;
  int offset = J.ncols();
  double *d = J.elem() + row * offset + col;

  for (i = 0; i < nr; i++, d += offset) {
    bzero(d, nc * sizeof(double));
  }
}

#if 0
/////////////////////////////////////////////////////////////////////////////
//
// copies a rotation matrix from m to dest
//
/////////////////////////////////////////////////////////////////////////////
void copyRotationMatrix(matrix &dest, const tmatrix &m) {
  int i, j;

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      dest(i, j) = m[i][j];
    }
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// Converts a matrix to a tmatrix
//
/////////////////////////////////////////////////////////////////////////////
void matrixToTmatrix(tmatrix &dest, const matrix &m) {
  int i, j;

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      dest[i][j] = m(i, j);
    }
  }
}
#endif

void makeProjectionMatrixFromTriple(const triple &v, matrix &m) {
  m(0, 0) = 1 - v(0) * v(0);
  m(1, 1) = 1 - v(1) * v(1);
  m(2, 2) = 1 - v(2) * v(2);
  m(0, 1) = m(1, 0) = -v(0) * v(1);
  m(0, 2) = m(2, 0) = -v(0) * v(2);
  m(1, 2) = m(2, 1) = -v(1) * v(2);
}

matrix outerProduct(const vector &v1, const vector &v2) {
  matrix m(v1.size(), v2.size());
  outerProduct(m, v1, v2);
  return m;
}

/*
 * Given an initial orientation q0, a final orientation q1, and a time
 * interval dt, this routine computes an angular velocity omega such that
 * after dt time, a body that starts with orientation q0 will have orientation
 * q1, assuming the body has a constant angular velocity omega.  We'll assume
 * q1 and q0 are not exactly opposite.
 *
 * Strategy: suppose q0 was the identity transform. Then the rotation from q0
 * to q1 is just q1 itself, so we know that omega has to be about q1's axis.
 * Solution: perform the computation in q0's coordinate system, shifting the
 * derived omega when done.
 */

triple computeOmega(quaternion q0, quaternion q1, double dt) {
  q0 = q0 / abs(q0);  // just in case
  q1 = q1 / abs(q1);

  quaternion q0_inv = ~q0;
  quaternion nq1 = q0_inv * q1;  // what q1 would be if q0 was (1,0,0,0)
  triple spin_axis = triple(nq1.i, nq1.j, nq1.k);

  if (abs(spin_axis) < 1.e-10)  // q1 == q0
    return 0;

  double speed = (acos(nq1.r) * 2);
  if (isNan(speed)) return 0;

  if (speed > M_PI)
    speed -= 2 * M_PI;
  else if (speed < -M_PI)
    speed += 2 * M_PI;

  speed /= dt;

  triple omega = speed * normalize(spin_axis);

  return q0 * omega * q0_inv;
}

void printVector(const vector &v, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < v.size(); i++) {
    printf(fmt, v(i));
  }
}

void printMatrix(const matrix &m, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < m.nrows(); i++) {
    for (int j = 0; j < m.ncols(); j++) {
      printf(fmt, m(i, j));
    }
    printf("\n");
  }
}

void printTatrix(const tmatrix &m, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      printf(fmt, m(i, j));
    }
    printf("\n");
  }
}

void printTriple(const triple &t, int numDigits) {
  char str[30];

  if (numDigits == 3) {
    printf("%.3f %.3f %.3f", t(0), t(1), t(2));
  } else {
    sprintf(str, "%%.%df %%.%df %%.%df", numDigits, numDigits, numDigits);
    printf(str, t(0), t(1), t(2));
  }
}

void printQuaternion(const quaternion &q, int numDigits) {
  char str[30];

  if (numDigits == 3) {
    printf("%.3f %.3f %.3f %.3f", q.r, q.i, q.j, q.k);
  } else {
    sprintf(str, "%%.%df %%.%df %%.%df", numDigits, numDigits, numDigits);
    printf(str, q.r, q.i, q.j, q.k);
  }
}

#define TOOSMALL ((double)1.0e-9)

//////////////////////////////////////////////////////////////////////
//
//  Taken from cholesky.c
//
//   By Ajay_Shah@rand.org
//   While it's not supported code, you're welcome to contact me if
//   you get stuck.
//   This source if in the public domain.  You are welcome to do
//   anything you want with it.
//
//
//
//        Cholesky decomposition can be done in-place.  Why I did not
//        implement it that way:
//                - It makes the code a little uglier,
//                - Sometimes you want the original matrix to not be destroyed,
//                - I'm not interested in matrices seriously larger
//                than 100x100, which is 80k, so the wastage of storage
//                is a total nonissue, especially in C.
//
//
//  Inputs:
//        N, integer
//        A, N x N matrix _indexed_from_1_
//  Returns:
//        U, N x N matrix, _indexed_from_1_, you must allocate before
//                calling this routine
//
//////////////////////////////////////////////////////////////////////

int cholesky(const matrix &A, matrix &U) {
  int row, j, k;
  double sum;

  for (row = 0; row < A.nrows(); row++) {
    /* First compute U(row, row) */
    sum = A(row, row);

    for (j = 0; j < row; j++) {
      sum -= U(j, row) * U(j, row);
    }

    if (sum < 0) {
      logError("cholesky");
      logPrintf("  matrix is not SPD\n");
      return 0;
    }

    U(row, row) = sqrt(sum);
    /* Now find elements U(row, k), k > row. */

    for (k = (row + 1); k < A.nrows(); k++) {
      sum = A(row, k);
      for (j = 0; j < row; j++) {
        sum -= U(j, row) * U(j, k);
      }
      U(row, k) = sum / U(row, row);
    }
  }

  return 1;
}

static int choleskyInPlace(matrix &A, vector &diag) {
  int i, j, k;
  double sum;

  diag.resize(A.nrows());

  for (i = 0; i < A.nrows(); i++) {
    for (j = i; j < A.nrows(); j++) {
      for (sum = A(i, j), k = i - 1; k >= 0; k--) {
        sum -= A(i, k) * A(j, k);
      }
      if (i == j) {
        if (sum < 0.0) {
          logError("choleskyInPlace");
          logPrintf("  matrix is not symmetric positive definite\n");
          return 0;
        }
        diag(i) = sqrt(sum);
      } else
        A(j, i) = sum / diag(i);
    }
  }

  return 1;
}

static int choleskyInvert(matrix &A, vector &diag) {
  int i, j, k;
  float sum;

  for (i = 0; i < A.nrows(); i++) {
    A(i, i) = 1 / diag(i);

    for (j = i + 1; j < A.nrows(); j++) {
      sum = 0.0;
      for (k = i; k < j; k++) {
        sum -= A(j, k) * A(k, i);
      }
      A(j, i) = sum / diag(j);
    }
  }

  // FINISH
  return 0;
}

static int choleskyInPlace(matrix &A, vector &diag, const int *ignore) {
  int i, j, k;
  double sum;

  diag.resize(A.nrows());

  for (i = 0; i < A.nrows(); i++) {
    if (ignore[i]) continue;
    for (j = i; j < A.nrows(); j++) {
      if (ignore[j]) continue;
      for (sum = A(i, j), k = i - 1; k >= 0; k--) {
        if (ignore[k]) continue;
        sum -= A(i, k) * A(j, k);
      }
      if (i == j) {
        if (sum < 0.0) {
          logError("choleskyInPlace");
          logPrintf("  matrix is not symmetric positive definite\n");
          return 0;
        }
        diag(i) = sqrt(sum);
      } else
        A(j, i) = sum / diag(i);
    }
  }

  return 1;
}

static int choleskyInvert(matrix &A, vector &diag, const int *ignore) {
  int i, j, k;
  float sum;

  for (i = 0; i < A.nrows(); i++) {
    if (ignore[i]) continue;
    A(i, i) = 1 / diag(i);

    for (j = i + 1; j < A.nrows(); j++) {
      if (ignore[j]) continue;
      sum = 0.0;
      for (k = i; k < j; k++) {
        if (ignore[k]) continue;
        sum -= A(j, k) * A(k, i);
      }
      A(j, i) = sum / diag(j);
    }
  }

  return 1;
}

static int checkCholesky(matrix &A, vector &diag, const matrix &Aorig) {
  int i, j;
  matrix L(A);

  for (i = 0; i < L.nrows(); i++) {
    L(i, i) = diag(i);
    for (j = i + 1; j < L.nrows(); j++) {
      L(i, j) = 0;
    }
  }

  PRINT_MATRIX(L);
  L = L * transpose(L);
  PRINT_MATRIX(L);
  PRINT_MATRIX(Aorig);

  return 1;
}

// A is used as workspace when solving Aorig*x = b
int choleskySolve(const matrix &Aorig, vector &x, const vector &b, matrix &A,
                  const int *ignore) {
  int i, j;
  double sum;
  vector diag(A.nrows());

  A = Aorig;

  if (!ignore) {
    if (!choleskyInPlace(A, diag)) {
      return 0;
    }

    for (i = 0; i < A.nrows(); i++) {
      for (sum = b(i), j = i - 1; j >= 0; j--) {
        sum -= A(i, j) * x(j);
      }
      x(i) = sum / diag(i);
    }
    for (i = A.nrows() - 1; i >= 0; i--) {
      for (sum = x(i), j = i + 1; j < A.nrows(); j++) {
        sum -= A(j, i) * x(j);
      }
      x(i) = sum / diag(i);
    }

  } else {
    if (!choleskyInPlace(A, diag, ignore)) {
      return 0;
    }

    for (i = 0; i < A.nrows(); i++) {
      if (ignore[i]) continue;
      for (sum = b(i), j = i - 1; j >= 0; j--) {
        if (ignore[j]) continue;
        sum -= A(i, j) * x(j);
      }
      x(i) = sum / diag(i);
    }
    for (i = A.nrows() - 1; i >= 0; i--) {
      if (ignore[i]) continue;
      for (sum = x(i), j = i + 1; j < A.nrows(); j++) {
        if (ignore[j]) continue;
        sum -= A(j, i) * x(j);
      }
      x(i) = sum / diag(i);
    }
  }

  return 1;
}

int choleskyInverse(const matrix &A, matrix &Ainv) {
#if 0
  // FINISH - choleskyInverse
  vector diag(A.nrows());
  
  choleskyInPlace(A, diag);
  choleskyInvert(A, diag);
#endif
  return 0;
}
