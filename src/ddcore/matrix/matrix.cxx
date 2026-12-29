/////////////////////////////////////////////////////////////////////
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
//   $Id: matrix.cxx,v 1.13 2002/02/23 21:57:45 xrayjones Exp $
//
// Change history:
//   $Log: matrix.cxx,v $
//   Revision 1.13  2002/02/23 21:57:45  xrayjones
//   Fixed bug in operator==(matrix &, matrix&)
//
//   Revision 1.12  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>

#include <mathClasses.h>

tmatrix tmatrix::identity;

//////////////////////////////////////////////////////////////////////
//
//  vector code
//
//////////////////////////////////////////////////////////////////////
void vector::resize(int newsize) {
  if (n == newsize)
    return;
  else if (newsize <= VECTOR_SPACE) {
    if (!useArr) {
      delete[] ptr;
    }
    useArr = 1;
    ptr = arr;
  } else {
    if (!useArr) {
      delete[] ptr;
    }
    ptr = new double[newsize];
    useArr = 0;
  }
  n = newsize;
}

//////////////////////////////////////////////////////////////////////
//
//
//  quaternion code
//
//
//////////////////////////////////////////////////////////////////////
quaternion &quaternion::operator=(const matrix &m) {
  double temp;
  int which;

  if (!(m.nr == 3 && m.nc == 3) && !(m.nr == 4 && m.nc == 4)) {
    logError("quaternion::operator=(const matrix &m)");
    logPrintf("matrix must be 3x3 or 4x4\n");
    logPrintf("(size = %dx%d)\n", m.nr, m.nc);
  }

  r = (1 + m(0, 0) + m(1, 1) + m(2, 2)) / 4;
  i = (1 + m(0, 0) - m(1, 1) - m(2, 2)) / 4;
  j = (1 - m(0, 0) + m(1, 1) - m(2, 2)) / 4;
  k = (1 - m(0, 0) - m(1, 1) + m(2, 2)) / 4;

  temp = r;
  which = 1;
  if (i > temp) {
    temp = i;
    which = 2;
  }
  if (j > temp) {
    temp = j;
    which = 3;
  }
  if (k > temp) {
    which = 4;
  }

  switch (which) {
    case 1:
      r = sqrt(r);
      temp = 1.0 / (4.0 * r);
      i = (m(2, 1) - m(1, 2)) * temp;
      j = (m(0, 2) - m(2, 0)) * temp;
      k = (m(1, 0) - m(0, 1)) * temp;
      break;
    case 2:
      i = sqrt(i);
      temp = 1.0 / (4.0 * i);
      r = (m(2, 1) - m(1, 2)) * temp;
      j = (m(0, 1) + m(1, 0)) * temp;
      k = (m(0, 2) + m(2, 0)) * temp;
      break;
    case 3:
      j = sqrt(j);
      temp = 1.0 / (4.0 * j);
      r = (m(0, 2) - m(2, 0)) * temp;
      i = (m(0, 1) + m(1, 0)) * temp;
      k = (m(1, 2) + m(2, 1)) * temp;
      break;
    case 4:
      k = sqrt(k);
      temp = 1.0 / (4.0 * k);
      r = (m(1, 0) - m(0, 1)) * temp;
      i = (m(0, 2) + m(2, 0)) * temp;
      j = (m(1, 2) + m(2, 1)) * temp;
      break;
  }
  return *this;
}

quaternion &quaternion::operator=(const tmatrix &m) {
  double temp;
  int which;

  r = (1 + m(0, 0) + m(1, 1) + m(2, 2)) / 4;
  i = (1 + m(0, 0) - m(1, 1) - m(2, 2)) / 4;
  j = (1 - m(0, 0) + m(1, 1) - m(2, 2)) / 4;
  k = (1 - m(0, 0) - m(1, 1) + m(2, 2)) / 4;

  temp = r;
  which = 1;
  if (i > temp) {
    temp = i;
    which = 2;
  }
  if (j > temp) {
    temp = j;
    which = 3;
  }
  if (k > temp) {
    which = 4;
  }

  switch (which) {
    case 1:
      r = sqrt(r);
      temp = 1.0 / (4.0 * r);
      i = (m(2, 1) - m(1, 2)) * temp;
      j = (m(0, 2) - m(2, 0)) * temp;
      k = (m(1, 0) - m(0, 1)) * temp;
      break;
    case 2:
      i = sqrt(i);
      temp = 1.0 / (4.0 * i);
      r = (m(2, 1) - m(1, 2)) * temp;
      j = (m(0, 1) + m(1, 0)) * temp;
      k = (m(0, 2) + m(2, 0)) * temp;
      break;
    case 3:
      j = sqrt(j);
      temp = 1.0 / (4.0 * j);
      r = (m(0, 2) - m(2, 0)) * temp;
      i = (m(0, 1) + m(1, 0)) * temp;
      k = (m(1, 2) + m(2, 1)) * temp;
      break;
    case 4:
      k = sqrt(k);
      temp = 1.0 / (4.0 * k);
      r = (m(1, 0) - m(0, 1)) * temp;
      i = (m(0, 2) + m(2, 0)) * temp;
      j = (m(1, 2) + m(2, 1)) * temp;
      break;
  }
  return *this;
}

quaternion::quaternion(const matrix &m) { *this = m; }

quaternion::quaternion(const tmatrix &m) { *this = m; }

//////////////////////////////////////////////////////////////////////
//
//  matrix code
//
//////////////////////////////////////////////////////////////////////

matrix::matrix(void) {
  nr = nc = 0;
  useArr = 1;
  ptr = arr;
}

matrix::matrix(int n) {
  nr = nc = n;

  if (nr * nc <= MATRIX_SPACE) {
    useArr = 1;
    ptr = arr;
  } else {
    useArr = 0;
    ptr = new double[nr * nc];
  }
}

matrix::matrix(int Nr, int Nc, int clear) {
  nr = Nr;
  nc = Nc;

  if (nr * nc <= MATRIX_SPACE) {
    useArr = 1;
    ptr = arr;
  } else {
    useArr = 0;
    ptr = new double[nr * nc];
  }

  if (clear) bzero(ptr, nr * nc * sizeof(double));
}

matrix::matrix(int Nr, int Nc, const double *data) {
  nr = Nr;
  nc = Nc;

  if (nr * nc <= MATRIX_SPACE) {
    useArr = 1;
    ptr = arr;
  } else {
    useArr = 0;
    ptr = new double[nr * nc];
  }

  bcopy(data, ptr, nr * nc * sizeof(double));
}

matrix::matrix(const matrix &other) {
  nr = other.nr;
  nc = other.nc;

  if (other.useArr) {
    useArr = 1;
    ptr = arr;
  } else {
    useArr = 0;
    ptr = new double[nr * nc];
  }

  bcopy(other.ptr, ptr, nr * nc * sizeof(double));
}

matrix::matrix(const tmatrix &tm) {
  nr = nc = 4;
  useArr = 1;
  ptr = arr;

  bcopy(tm.m, arr, 16 * sizeof(double));
}

matrix::matrix(const quaternion &q) {
  nr = nc = 3;
  useArr = 1;
  ptr = arr;

  quaternion q2(q);
  q2 /= abs(q);

  double i2 = 2 * q2.i, j2 = 2 * q2.j, k2 = 2 * q2.k, ij = i2 * q2.j,
         ik = i2 * q2.k, jk = j2 * q2.k, ri = i2 * q2.r, rj = j2 * q2.r,
         rk = k2 * q2.r;

  i2 *= q2.i;
  j2 *= q2.j;
  k2 *= q2.k;

  arr[0] = 1 - j2 - k2;
  arr[1] = ij - rk;
  arr[2] = ik + rj;
  arr[3] = ij + rk;
  arr[4] = 1 - i2 - k2;
  arr[5] = jk - ri;
  arr[6] = ik - rj;
  arr[7] = jk + ri;
  arr[8] = 1 - i2 - j2;
}

matrix::~matrix(void) {
  if (!useArr && ptr) delete[] ptr;
}

matrix matrix::identity(int n) {
  matrix m(n, n, 1);
  for (int i = 0; i < n; i++) m(i, i) = 1.0;
  return m;
}

void matrix::setBlock(const matrix &subM, int r, int c) {
  int i;
  const double *d1;
  double *d2;

  d1 = subM.elem();
  d2 = addr(r, c);
  for (i = 0; i < subM.nrows(); i++) {
    bcopy(d1, d2, subM.ncols() * sizeof(double));
    d1 += subM.ncols();
    d2 += ncols();
  }
}

void matrix::copyBlock(const matrix &M, int destr, int destc, int mr0, int mc0,
                       int mr1, int mc1) {
  const double *d1 = M.addr(destr, destc);
  double *d2 = addr(mr0, mc0);
  int nrs = mr1 - mr0 + 1;
  int ncs = mc1 - mc0 + 1;

  for (int i = 0; i < nrs; i++) {
    memcpy((void *)d1, (void *)d2, ncs * sizeof(double));
    d1 += M.nc;
    d2 += nc;
  }
}

void matrix::clearBlock(int r, int c, int nrs, int ncs) {
  int i;
  double *d = addr(r, c);

  for (i = 0; i < nrs; i++, d += nc) {
    bzero(d, ncs * sizeof(double));
  }
}

matrix &matrix::operator=(int zeroOrOne) {
  if (zeroOrOne) {
    makeIdentity();
  } else {
    bzero(ptr, nr * nc * sizeof(double));
  }
  return *this;
}

matrix &matrix::operator=(const matrix &other) {
  if (nc == 0 || nr == 0) {
    nc = other.nc;
    nr = other.nr;

    if (other.useArr) {
      useArr = 1;
      ptr = arr;
    } else {
      useArr = 0;
      ptr = new double[nr * nc];
    }
  }
#if USE_MATRIX_CHECKS
  else if (nc != other.nc || nr != other.nr) {
    logError("matrix::operator=(matrix &)");
    logPrintf("  mismatched sizes: %dx%d vs %dx%d\n", nr, nc, other.nr,
              other.nc);
    return *this;
  }
#endif

  bcopy(other.ptr, ptr, nr * nc * sizeof(double));
  return *this;
}

matrix &matrix::operator=(const tmatrix &other) {
  if (nr == 3 && nc == 3) {
    bcopy(other.m, ptr, 3 * sizeof(double));
    bcopy(other.m + 4, ptr + 3, 3 * sizeof(double));
    bcopy(other.m + 8, ptr + 6, 3 * sizeof(double));
  } else if (nr == 4 && nc == 4) {
    bcopy(other.m, ptr, 16 * sizeof(double));
  } else {
    logError("matrix::operator=(const tmatrix &other)\n");
    logPrintf("matrix size must be 3x3 or 4x4 (is %dx%d)\n", nr, nc);
  }

  return *this;
}

matrix &matrix::operator=(const quaternion &q) {
  if (nr == 0)
    resize(3, 3);
  else if (nr != 3 || nc != 3) {
    logError("matrix::operator=(const quaternion &)");
    logPrintf("  matrix must be undeclared or 3x3\n");
  }

  quaternion q2 = q;
  q2 /= abs(q);

  double i2 = 2 * q2.i, j2 = 2 * q2.j, k2 = 2 * q2.k, ij = i2 * q2.j,
         ik = i2 * q2.k, jk = j2 * q2.k, ri = i2 * q2.r, rj = j2 * q2.r,
         rk = k2 * q2.r;

  i2 *= q2.i;
  j2 *= q2.j;
  k2 *= q2.k;

  arr[0] = 1 - j2 - k2;
  arr[1] = ij - rk;
  arr[2] = ik + rj;
  arr[3] = ij + rk;
  arr[4] = 1 - i2 - k2;
  arr[5] = jk - ri;
  arr[6] = ik - rj;
  arr[7] = jk + ri;
  arr[8] = 1 - i2 - j2;

  return *this;
}

matrix &matrix::makeIdentity(void) {
  int i;
  double *p;

  bzero(ptr, nr * nc * sizeof(double));

  p = ptr;

  for (i = 0; i < nr; i++, p += nc + 1) {
    *p = 1.0;
  }
  return *this;
}

void matrix::resize(int Nr, int Nc) {
  if (nr * nc != Nr * Nc) {
    if (!useArr && ptr) delete[] ptr;
    nr = Nr;
    nc = Nc;
    if (nr * nc <= MATRIX_SPACE) {
      ptr = arr;
      useArr = 1;
    } else {
      ptr = new double[nr * nc];
      useArr = 0;
    }
  } else {
    nr = Nr;
    nc = Nc;
  }
}

// someday i'll optimize this
void matrix::transpose(void) {
  int r, c;

  if (nr == nc) {
    double *p1 = ptr, *p2;

    for (r = 0; r < nr; r++) {
      p1 = ptr + r * nc + r + 1;
      p2 = ptr + (r + 1) * nc + r;
      for (c = r + 1; c < nc; c++, p1++, p2 += nc) {
        double temp = *p1;
        *p1 = *p2;
        *p2 = temp;
      }
    }
  } else {
    double *temp = new double[nr * nc];
    double *p1;
    double *p2;
    int itemp;

    itemp = nr;
    nr = nc;
    nc = itemp;

    bcopy(ptr, temp, nr * nc * sizeof(double));
    p2 = temp;

    for (c = 0; c < nc; c++) {
      p1 = ptr + c;
      for (r = 0; r < nr; r++, p2++, p1 += nc) {
        *p1 = *p2;
      }
    }

    delete[] temp;
  }
}

matrix &transpose(matrix &mt, const matrix &m) {
  if (mt.nr == 0) mt.resize(m.nc, m.nr);
#if USE_MATRIX_CHECKS
  else if (mt.nr != m.nc || mt.nc != m.nr) {
    logError("transpose(matrix &, const matrix &");
    logPrintf("bad matrix sizes: %dx%d vs %dx%d\n", mt.nr, mt.nc, m.nr, m.nc);
  }
#endif

  for (int r = 0; r < m.nr; r++) {
    for (int c = 0; c < m.nc; c++) {
      mt(c, r) = m(r, c);
    }
  }
  return mt;
}

matrix transpose(const matrix &src) {
  matrix m(src.nc, src.nr);

  for (int r = 0; r < src.nr; r++) {
    for (int c = 0; c < src.nc; c++) {
      m(c, r) = src(r, c);
    }
  }

  return m;
}

void matrix::print(FILE *fp) const {
  double *p = ptr;
  int row, col;

  for (row = 0; row < nr; row++) {
    for (col = 0; col < nc; col++, p++) {
      fprintf(fp, "%7.3f ", *p);
    }
    printf("\n");
  }
}

int operator==(const matrix &a, const matrix &b) {
  int i, max;
  double *p1;
  double *p2;

  if (a.nr != b.nr || a.nc != b.nc) return 0;

  max = a.nr * a.nc;

  p1 = a.ptr;
  p2 = b.ptr;

  for (i = 0; i < max; i++, p1++, p2++) {
    if (fabs(*p1 - *p2) > MATRIX_TOL) return 0;
  }
  return 1;
}

matrix operator*(const matrix &m, double d) {
  matrix r(m.nr, m.nc);
  int max = m.nr * m.nc;

  for (int i = 0; i < max; i++) {
    r.ptr[i] = m.ptr[i] * d;
  }

  return r;
}

matrix operator*(double d, const matrix &m) {
  matrix r(m.nr, m.nc);
  int max = m.nr * m.nc;

  for (int i = 0; i < max; i++) {
    r.ptr[i] = m.ptr[i] * d;
  }

  return r;
}

matrix operator*(const matrix &m1, const matrix &m2) {
  if (m1.nc != m2.nr) {
    logError("operator*(const matrix &, const matrix &)");
    logPrintf("  badly sized matrices: %dx%d vs %dx%d\n", m1.nr, m1.nc, m2.nr,
              m2.nc);
  }

  matrix result(m1.nr, m2.nc);
  mmult(result, m1, m2);

  return result;
}

int mmult(matrix &result, const matrix &m1, const matrix &m2) {
  int row, col, i, j;
  double *p1, *p2;
  double *pr;
#if USE_MATRIX_CHECKS
  if (m1.nc != m2.nr) {
    logError("mmult");
    logPrintf("badly sized matrices: %dx%d vs %dx%d\n", m1.nr, m1.nc, m2.nr,
              m2.nc);
    return 0;
  }
#endif
  if (result.nr == 0) {
    result.resize(m1.nr, m2.nc);
  }
#if USE_MATRIX_CHECKS
  else if (result.nr != m1.nr || result.nc != m2.nc) {
    logError("mmult");
    logPrintf("result matrix is wrong dimension %dx%d = (%dx%d) x (%dx%d)\n",
              result.nr, result.nc, m1.nr, m1.nc, m2.nr, m2.nc);
    return 0;
  }
#endif

  pr = result.ptr;
  p1 = m1.ptr;

  for (row = 0; row < result.nr; row++, p1 += m1.nc) {
    p2 = m2.ptr;
    for (col = 0; col < result.nc; col++, p2++, pr++) {
      *pr = 0.0;
      for (i = j = 0; i < m1.nc; i++, j += m2.nc) {
        *pr += p1[i] * p2[j];
      }
    }
  }

  return 1;
}

int mmultTranspose(matrix &result, const matrix &m1, const matrix &m2) {
  int row, col, i, j;
  double *p1, *p2;
  double *pr;

  if (m1.nc != m2.nc) {
    logError("mmult");
    logPrintf("badly sized matrices: %dx%d vs %dx%d\n", m1.nr, m1.nc, m2.nr,
              m2.nc);
    return 0;
  }

  if (result.nr == 0) {
    result.resize(m1.nr, m2.nr);
  } else if (result.nr != m1.nr || result.nc != m2.nr) {
    logError("mmult");
    logPrintf("result matrix is wrong dimension %dx%d = (%dx%d) x (%dx%d)T\n",
              result.nr, result.nc, m1.nr, m1.nc, m2.nr, m2.nc);
    return 0;
  }

  pr = result.ptr;
  p1 = m1.ptr;

  for (row = 0; row < result.nr; row++, p1 += m1.nc) {
    p2 = m2.ptr;
    for (col = 0; col < result.nc; col++, pr++) {
      *pr = 0.0;
      for (i = 0; i < m1.nc; i++, p2++) {
        *pr += p1[i] * *p2;
      }
    }
  }

  return 1;
}

int diagMatrixMult(matrix &M, const vector &D) {
  int r, c;
  double *p1;
  const double *p2;

  if (M.ncols() != D.size()) {
    logError("diagMatrixMult");
    logPrintf("M's # columns (%d) must equal D's size (%d)\n", M.nc, D.size());
    return 0;
  }

  p1 = M.ptr;
  for (r = 0; r < M.nr; r++) {
    p2 = D.elem();
    for (c = 0; c < M.nc; c++, p1++, p2++) {
      *p1 *= *p2;
    }
  }

  return 1;
}

int mmult(matrix &result, const matrix &m1, const matrix &m2, int *ignoredR,
          int *ignoredC) {
  int row, col, i, j;
  double *p1, *p2;
  double *pr;

  if (m1.nc != m2.nr) {
    logError("mmult");
    logPrintf("badly sized matrices: %dx%d vs %dx%d\n", m1.nr, m1.nc, m2.nr,
              m2.nc);
    return 0;
  }

  if (result.nr == 0) {
    result.resize(m1.nr, m2.nc);
  } else if (result.nr != m1.nr || result.nc != m2.nc) {
    logError("mmult");
    logPrintf("result matrix is wrong dimension %dx%d = (%dx%d) x (%dx%d)\n",
              result.nr, result.nc, m1.nr, m1.nc, m2.nr, m2.nc);
    return 0;
  }

  pr = result.ptr;
  p1 = m1.ptr;

  for (row = 0; row < result.nr; row++, p1 += m1.nc) {
    if (ignoredR[row]) {
      pr += result.nc;
      continue;
    }
    p2 = m2.ptr;
    for (col = 0; col < result.nc; col++, p2++, pr++) {
      if (ignoredC[col]) continue;
      *pr = 0.0;
      for (i = j = 0; i < m1.nc; i++, j += m2.nc) {
        *pr += p1[i] * p2[j];
      }
    }
  }

  return 1;
}

matrix &matrix::operator*=(const matrix &m) {
  int row, col, i, j;
  double *p2;
  double *pr, *rtemp;

  if (nc != m.nr) {
    logError("matrix::operator*=(matrix &)");
    logPrintf("badly sized matrices in : %dx%d vs %dx%d\n", nr, nc, m.nr, m.nc);
    return *this;
  }

  pr = ptr;
  rtemp = new double[nc];

  for (row = 0; row < nr; row++) {
    // copy row into temp storage
    bcopy(pr, rtemp, nc * sizeof(double));
    p2 = m.ptr;

    for (col = 0; col < nc; col++, pr++, p2++) {
      *pr = 0.0;
      for (i = j = 0; i < nc; i++, j += m.nc) {
        *pr += rtemp[i] * p2[j];
      }
    }
  }

  delete[] rtemp;

  return *this;
}

matrix operator+(matrix &m1, matrix &m2) {
#if USE_MATRIX_CHECKS
  if (m1.nc != m2.nr) {
    printf("badly sized matrices in matrix::operator +: %dx%d vs %dx%d\n",
           m1.nr, m1.nc, m2.nr, m2.nc);
    fflush(stdout);
    exit(-1);
  }
#endif
  matrix result(m1.nr, m1.nc);
  int max = m1.nr * m1.nc;

  for (int i = 0; i < max; i++) {
    result.ptr[i] = m1.ptr[i] + m2.ptr[i];
  }

  return result;
}

matrix operator-(matrix &m1, matrix &m2) {
#if USE_MATRIX_CHECKS
  if (m1.nc != m2.nr) {
    printf("badly sized matrices in matrix::operator -: %dx%d vs %dx%d\n",
           m1.nr, m1.nc, m2.nr, m2.nc);
    fflush(stdout);
    exit(-1);
  }
#endif
  matrix result(m1.nr, m1.nc);
  int max = m1.nr * m1.nc;

  for (int i = 0; i < max; i++) {
    result.ptr[i] = m1.ptr[i] - m2.ptr[i];
  }

  return result;
}

vector operator*(const matrix &m, const vector &v) {
  int i, j;

#if USE_MATRIX_CHECKS
  if (m.nc != v.n) {
    logError("operator *(matrix, vector)");
    logPrintf("mismatched sizes in : %dx%d vs %d\n", m.nr, m.nc, v.n);
  }
#endif

  vector v2(m.nr);
  double *p = m.ptr;

  v2 = 0;

  for (i = 0; i < m.nr; i++) {
    for (j = 0; j < m.nc; j++, p++) {
      v2.ptr[i] += *p * v.ptr[j];
    }
  }

  return v2;
}

vector operator*(const vector &v, const matrix &m) {
  int i, j;
  double *p;

#if USE_MATRIX_CHECKS
  if (m.nr != v.n) {
    logError("operator *(vector, matrix)");
    logPrintf("mismatched sizes: %d vs %dx%d\n", v.n, m.nr, m.nc);
  }
#endif

  vector v2(m.nc);
  v2 = 0;

  for (i = 0; i < m.nc; i++) {
    p = m.ptr + i;
    for (j = 0; j < m.nr; j++, p += m.nc) {
      v2.ptr[i] += *p * v.ptr[j];
    }
  }

  return v2;
}

triple operator*(const matrix &m, const triple &t) {
  int i, j;

#if USE_MATRIX_CHECKS
  if (m.nc != 3 || m.nr != 3) {
    logError("operator*(matrix, triple)");
    logPrintf("bad matrix size in operator *(matrix, triple): %dx%d\n", m.nr,
              m.nc);
  }
#endif

  triple t2(0);
  double *p = m.ptr;

  for (i = 0; i < m.nr; i++) {
    for (j = 0; j < m.nc; j++, p++) {
      t2.v[i] += *p * t.v[j];
    }
  }

  return t2;
}

triple operator*(const triple &t, const matrix &m) {
  int i, j;
  double *p;

#if USE_MATRIX_CHECKS
  if (m.nc != 3 || m.nr != 3) {
    logError("operator*(triple, matrix)");
    logPrintf("bad matrix size in operator *(triple, matrix): %dx%d\n", m.nr,
              m.nc);
  }
#endif

  triple t2(0);

  for (i = 0; i < m.nc; i++) {
    p = m.ptr + i;
    for (j = 0; j < m.nr; j++, p += m.nc) {
      t2.v[i] += *p * t.v[j];
    }
  }

  return t2;
}

int outerProduct(matrix &result, const triple &v1, const triple &v2) {
  int i, j;

#if USE_MATRIX_CHECKS
  if (result.nr != 0 && result.nr != 3 || !result.isSquare()) {
    logError("outerProduct");
    logPrintf("bad matrix size %d (should be 0 or 3 x 3)\n", result.nr,
              result.nc);
    return 0;
  }
#endif

  if (result.nr == 0) result.resize(3, 3);

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      result(i, j) = v1(i) * v2(j);
    }
  }

  return 1;
}

int outerProduct(matrix &result, const vector &v1, const vector &v2) {
  int i, j;

#if USE_MATRIX_CHECKS
  if (v1.n != v2.n) {
    logError("outerProduct");
    logPrintf("mismatched vectors %d vs %d\n", v1.n, v2.n);
    return 0;
  }
  if (result.nr != 0 && (result.nr != v1.n || !result.isSquare())) {
    logError("outerProduct");
    logPrintf("bad matrix size %d (should be 0 or %d x %d)\n", result.nr,
              result.nc, v1.n);
    return 0;
  }
#endif
  if (result.nr == 0) result.resize(v1.n, v1.n);

  for (i = 0; i < v1.n; i++) {
    for (j = 0; j < v1.n; j++) {
      result(i, j) = v1(i) * v2(j);
    }
  }

  return 1;
}

int eliminateUnusedDims(matrix &dest, const matrix &src, const int *unused,
                        int &numUnused) {
  int row, col;
  int r2, c2;

  if (!unused) {
    dest = src;
    return 1;
  }

  if (numUnused < 0) {
    numUnused = 0;
    // need to compute # unused rows/cols and resize dest
    for (row = 0; row < src.nrows(); row++) {
      if (unused[row]) numUnused++;
    }
    if (numUnused == 0) {
      dest = src;
      return 1;
    } else
      dest.resize(src.nrows() - numUnused, src.ncols() - numUnused);
  }

  r2 = 0;
  for (row = 0; row < src.nrows(); row++) {
    if (unused && unused[row]) continue;

    c2 = 0;
    for (col = 0; col < src.ncols(); col++) {
      if (unused && unused[col]) continue;
      dest(r2, c2) = src(row, col);
      c2++;
    }
    r2++;
  }

  return 1;
}

int restoreUnusedDims(matrix &dest, const matrix &src, const int *unused) {
  int row, col;
  int r2, c2;

  if (!unused) {
    dest = src;
    return 1;
  }

  r2 = 0;
  for (row = 0; row < dest.nrows(); row++) {
    if (unused && unused[row]) {
      dest.clearRow(row);
      continue;
    }

    c2 = 0;
    for (col = 0; col < dest.ncols(); col++) {
      if (unused && unused[col]) {
        dest(row, col) = 0;
        continue;
      }
      dest(row, col) = src(r2, c2);
      c2++;
    }
    r2++;
  }
  return 1;
}

inline void swap(double &d1, double &d2) {
  double temp = d1;
  d1 = d2;
  d2 = temp;
}

// This code was converted from that in Andrew Wilmott's SVL library
// (http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html)
int inverse(matrix &B, const matrix &m, const int *unused, double *determinant,
            double singTol) {
  int i, j = 0, k;
  int n = m.nr;
  double t, pivot, det;
  double max;
  double *p, *p2;
  matrix A;
  int numUnused = -1;

  if (unused) {
    eliminateUnusedDims(A, m, unused, numUnused);
    n = A.nr;
  } else {
    A = m;
  }

  B.resize(A.nr, A.nr);
  B.makeIdentity();

  // Forward elimination

  det = 1.0;

  for (i = 0; i < n; i++) {
    // Eliminate in column i, below diag
    max = -1.0;

    p = A.addr(i, i);
    for (k = i; k < n; k++, p += A.nc) {
      // Find a pivot for column i
      double temp = fabs(*p);
      if (temp > max) {
        max = temp;
        j = k;
      }
    }

    if (max <= singTol) {
      logError("inverse");
      logPrintf("  matrix is not invertible.\n");
      fflush(stderr);
      return 0;
    }

    if (j != i) {
      // Swap rows i and j
      p = A.addr(i, i);
      p2 = A.addr(j, i);
      for (k = i; k < n; k++, p++, p2++) {
        // Swap(A(i, k), A(j, k));
        swap(*p, *p2);
      }

      p = B.rowAddr(i);
      p2 = B.rowAddr(j);
      for (k = 0; k < n; k++, p++, p2++) {
        // Swap(B(i, k), B(j, k));
        swap(*p, *p2);
      }

      det = -det;
    }

    pivot = A(i, i);
    if (fabs(pivot) < singTol) {
      logError("inverse");
      logPrintf("  matrix is not invertible.\n");
      return 0;
    }

    det *= pivot;
    pivot = 1.0 / pivot;

    p = A.addr(i, i + 1);
    for (k = i + 1; k < n; k++, p++) {
      // Only do elements to the right of the pivot
      // A(i, k) *= pivot;
      *p *= pivot;
    }

    p = B.rowAddr(i);
    for (k = 0; k < n; k++, p++) {
      *p *= pivot;
    }

    // We know that A(i, i) will be set to 1, so don't bother to do it

    for (j = i + 1; j < n; j++) {
      // Eliminate in rows below i
      t = A(j, i);
      // We're gonna zero this guy
      // (Ignore k <= i, we know they're 0)

      p = A.addr(j, i + 1);
      p2 = A.addr(i, i + 1);
      for (k = i + 1; k < n; k++, p++, p2++) {
        // Subtract scaled row i from row j
        // A(j, k) -= A(i, k) * t;
        *p -= *p2 * t;
      }

      p = B.rowAddr(j);
      p2 = B.rowAddr(i);
      for (k = 0; k < n; k++, p++, p2++) {
        *p -= *p2 * t;
      }
    }
  }

  // Backward elimination

  for (i = n - 1; i > 0; i--) {
    // Eliminate in column i, above diag
    for (j = 0; j < i; j++) {
      // Eliminate in rows above i
      t = A(j, i);

      // We're gonna zero this guy
      p = B.rowAddr(j);
      p2 = B.rowAddr(i);
      for (k = 0; k < n; k++, p++, p2++) {
        // Subtract scaled row i from row j
        // B(j, k) -= B(i, k) * t;
        *p -= *p2 * t;
      }
    }
  }

  if (determinant) {
    *determinant = det;
  }

  if (numUnused) {
    // need to resize B back to original dimensions
    A = B;
    B.resize(m.nrows(), m.ncols());
    restoreUnusedDims(B, A, unused);
  }

  return 1;
}

int matrix::compose(double rx, double ry, double rz) {
  double cosRoll, sinRoll;
  double cosYaw, sinYaw;
  double cosPitch, sinPitch;
  if (nr != 3 || nc != 3) resize(3, 3);

  cosRoll = cos(rz);
  sinRoll = sin(rz);
  cosPitch = cos(rx);
  sinPitch = sin(rx);
  cosYaw = cos(ry);
  sinYaw = sin(ry);

  ptr[0] = cosRoll * cosYaw;
  ptr[1] = cosRoll * sinYaw * sinPitch - sinRoll * cosPitch;
  ptr[2] = cosRoll * sinYaw * cosPitch + sinRoll * sinPitch;

  ptr[3] = sinRoll * cosYaw;
  ptr[4] = sinRoll * sinYaw * sinPitch + cosRoll * cosPitch;
  ptr[5] = sinRoll * sinYaw * cosPitch - cosRoll * sinPitch;

  ptr[6] = -sinYaw;
  ptr[7] = cosYaw * sinPitch;
  ptr[8] = cosYaw * cosPitch;

  return 1;
}

int matrix::decompose(double &rx, double &ry, double &rz) {
  double temp;

  if (nr != 3 || nc != 3) {
    logError("matrix::decompose");
    logPrintf("  matrix is %d x %d, but must be 3x3 for this function\n", nr,
              nc);
    return 0;
  }
  ry = atan2(-ptr[6], sqrt(sq(ptr[0]) + sq(ptr[3])));
  temp = cos(ry);
  if (temp) {
    temp = 1.0 / temp;
    rz = atan2(ptr[3] * temp, ptr[0] * temp);
    rx = atan2(ptr[7] * temp, ptr[8] * temp);
  } else {
    rz = atan2(ptr[3], ptr[0]);
    rx = atan2(ptr[7], ptr[8]);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//
//  tmatrix code
//
//
//////////////////////////////////////////////////////////////////////
/* Constructs an identity tmatrix */
tmatrix::tmatrix(void) {
  int i;

  for (i = 1; i < 15; i++) {
    m[i] = 0.0;
  }
  m[0] = m[5] = m[10] = m[15] = 1.0;
}

/* input: an array of 16 doubles
 * output: constructs a tmatrix such that the first four elements
 * of the array are the first row of the tmatrix, the
 * second four elements are the second row, etc.
 * assumptions: the array must represent a valid transformation
 * tmatrix
 * on error: the tmatrix will not represent a valid transformation */
tmatrix::tmatrix(const double d[16]) {
  int i;

  for (i = 0; i < 16; i++) {
    m[i] = d[i];
  }
}

/* input: an array of 16 floats
 * output: constructs a tmatrix such that the first four elements
 * of the array are the first row of the tmatrix, the
 * second four elements are the second row, etc.
 * assumptions: the array must represent a valid transformation
 * tmatrix
 * on error: the tmatrix will not represent a valid transformation */
tmatrix::tmatrix(const float f[16]) {
  int i;

  for (i = 0; i < 16; i++) {
    m[i] = f[i];
  }
}

/* input: a mode (one of {ROTX, ROTY, ROTZ}, and a double
 * specifying the angle of rotation (in radians) about the
 * axis of rotation.
 * output: constructs a tmatrix which will perform the specified
 * rotation
 * assumptions: all rotations assume a right-handed coordinate
 * system */
tmatrix::tmatrix(axis a, double d) {
  int i;
  double sinTheta, cosTheta;

  for (i = 0; i < 16; i++) {
    m[i] = 0.0;
  }
  switch (a) {
    case tmatrix::x:
      sinTheta = sin(d);
      cosTheta = cos(d);
      m[0] = m[15] = 1.0;
      m[5] = cosTheta;
      m[6] = -sinTheta;
      m[9] = sinTheta;
      m[10] = cosTheta;
      break;
    case tmatrix::y:
      sinTheta = sin(d);
      cosTheta = cos(d);
      m[0] = cosTheta;
      m[2] = sinTheta;
      m[8] = -sinTheta;
      m[10] = cosTheta;
      m[5] = m[15] = 1.0;
      break;
    case tmatrix::z:
      sinTheta = sin(d);
      cosTheta = cos(d);
      m[0] = cosTheta;
      m[1] = -sinTheta;
      m[4] = sinTheta;
      m[5] = cosTheta;
      m[10] = m[15] = 1.0;
      break;
  }
}

/* input: a mode (one of {RPY, TRANSLATE}) and three doubles.
 * output: if mode == RPY, a transformation tmatrix is constructed
 * equivalent to rot(z, d1)*rot(x, d2)*rot(y, d3) where
 * rot(u, v) specifies a rotation of v radians about the
 * axis u.  if mode == TRANSLATE, then a translation tmatrix
 * with tx = d1, ty = d2, and tz = d3 is constructed. */
tmatrix::tmatrix(transformation t, double d1, double d2, double d3) {
  int i;
  double cosRoll, sinRoll, cosPitch, sinPitch, cosYaw, sinYaw;

  for (i = 0; i < 16; i++) {
    m[i] = 0.0;
  }
  switch (t) {
    case tmatrix::translate:
      m[0] = m[5] = m[10] = m[15] = 1.0;
      m[3] = d1;
      m[7] = d2;
      m[11] = d3;
      break;
    case tmatrix::rpy:
      cosRoll = cos(d1);
      sinRoll = sin(d1);
      cosPitch = cos(d2);
      sinPitch = sin(d2);
      cosYaw = cos(d3);
      sinYaw = sin(d3);

      m[0] = cosRoll * cosYaw;
      m[1] = cosRoll * sinYaw * sinPitch - sinRoll * cosPitch;
      m[2] = cosRoll * sinYaw * cosPitch + sinRoll * sinPitch;

      m[4] = sinRoll * cosYaw;
      m[5] = sinRoll * sinYaw * sinPitch + cosRoll * cosPitch;
      m[6] = sinRoll * sinYaw * cosPitch - cosRoll * sinPitch;

      m[8] = -sinYaw;
      m[9] = cosYaw * sinPitch;
      m[10] = cosYaw * cosPitch;

      m[15] = 1.0;
      break;
  }
}

/* input: six doubles
 * output: a tmatrix is constructed which is equivalent to
 * tmatrix(RPY, roll, pitch, yaw) multiplied by
 * TTMATRIX(TRANSLATE, xtrans, ytrans, ztrans). */
tmatrix::tmatrix(double rx, double ry, double rz, double xtrans, double ytrans,
                 double ztrans) {
  double cosRoll, sinRoll, cosPitch, sinPitch, cosYaw, sinYaw;

  cosRoll = cos(rz);
  sinRoll = sin(rz);
  cosPitch = cos(rx);
  sinPitch = sin(rx);
  cosYaw = cos(ry);
  sinYaw = sin(ry);

  m[0] = cosRoll * cosYaw;
  m[1] = cosRoll * sinYaw * sinPitch - sinRoll * cosPitch;
  m[2] = cosRoll * sinYaw * cosPitch + sinRoll * sinPitch;
  m[3] = xtrans;

  m[4] = sinRoll * cosYaw;
  m[5] = sinRoll * sinYaw * sinPitch + cosRoll * cosPitch;
  m[6] = sinRoll * sinYaw * cosPitch - cosRoll * sinPitch;
  m[7] = ytrans;

  m[8] = -sinYaw;
  m[9] = cosYaw * sinPitch;
  m[10] = cosYaw * cosPitch;
  m[11] = ztrans;

  m[12] = m[13] = m[14] = 0.0;
  m[15] = 1.0;
}

tmatrix::tmatrix(const quaternion &q) { *this = q; }

tmatrix::tmatrix(const quaternion &q, const triple &t) {
  *this = q;
  m[3] = t.v[0];
  m[7] = t.v[1];
  m[11] = t.v[2];
}

tmatrix &tmatrix::operator=(const matrix &mm) {
  if (mm.nr == 3 && mm.nc == 3) {
    bcopy(mm.rowAddr(0), m, 3 * sizeof(double));
    bcopy(mm.rowAddr(1), m + 4, 3 * sizeof(double));
    bcopy(mm.rowAddr(2), m + 8, 3 * sizeof(double));
    bzero(m + 12, 3 * sizeof(double));
    m[3] = m[7] = m[11] = 0;
    m[15] = 1.0;
  } else if (mm.nr == 4 && mm.nc == 4) {
    bcopy(mm.ptr, m, 16 * sizeof(double));
  }
  return *this;
}

tmatrix &tmatrix::operator=(const quaternion &q) {
  m[0] = 1.0 - 2.0 * (sq(q.j) + sq(q.k));
  m[1] = 2.0 * (q.i * q.j - q.r * q.k);
  m[2] = 2.0 * (q.i * q.k + q.r * q.j);
  m[4] = 2.0 * (q.i * q.j + q.r * q.k);
  m[5] = 1.0 - 2.0 * (sq(q.i) + sq(q.k));
  m[6] = 2.0 * (q.j * q.k - q.r * q.i);
  m[8] = 2.0 * (q.i * q.k - q.r * q.j);
  m[9] = 2.0 * (q.j * q.k + q.r * q.i);
  m[10] = 1.0 - 2.0 * (sq(q.i) + sq(q.j));
  m[3] = m[7] = m[11] = 0.0;
  m[12] = m[13] = m[14] = 0.0;
  m[15] = 1.0;
  return *this;
}

void tmatrix::set(double d[16]) {
  int i;

  for (i = 0; i < 16; i += 4) {
    m[i] = d[i];
    m[i + 1] = d[i + 1];
    m[i + 2] = d[i + 2];
    m[i + 3] = d[i + 3];
  }
}

void tmatrix::set(float f[16]) {
  int i;

  for (i = 0; i < 16; i += 4) {
    m[i] = f[i];
    m[i + 1] = f[i + 1];
    m[i + 2] = f[i + 2];
    m[i + 3] = f[i + 3];
  }
}

/* input: six double references, and an instance of a tmatrix.
 * output: the double references are changed so that calling the
 * six-parameter tmatrix constructor with the doubles
 * as parameters will produce a tmatrix identical to the
 * one being decomposed.
 * assumputions: the tmatrix to be decomposed must be a valid
 * transformation tmatrix which represents only
 * rotations and translations. */
void tmatrix::decompose(double &rx, double &ry, double &rz, double &xtrans,
                        double &ytrans, double &ztrans) const {
  double temp;

  ry = atan2(-m[8], sqrt(sq(m[0]) + sq(m[4])));
  temp = cos(ry);
  if (temp) {
    temp = 1.0 / temp;
    rz = atan2(m[4] * temp, m[0] * temp);
    rx = atan2(m[9] * temp, m[10] * temp);
  } else {
    rz = atan2(m[4], m[0]);
    rx = atan2(m[9], m[10]);
  }
  xtrans = m[3];
  ytrans = m[7];
  ztrans = m[11];
}

void tmatrix::decompose(matrix &r, triple &t) {
  r.resize(3, 3);
  r.setRow(0, &m[0]);
  r.setRow(1, &m[4]);
  r.setRow(2, &m[8]);
  t(0) = m[3];
  t(1) = m[7];
  t(2) = m[11];
}

/* input: a tmatrix, and an array of 16 doubles
 * output: the elements of the tmatrix will be copied into the array
 * such that the first four elements of the array are
 * equal to the first row of the tmatrix, the second four
 * elements in the array are equal to the second row of the
 * tmatrix, etc. */
void tmatrix::dump(double d[16]) const {
  int i;

  for (i = 0; i < 16; i++) {
    d[i] = m[i];
  }
}

/* input: a tmatrix, and an array of 16 floats
 * output: the elements of the tmatrix will be copied into the array
 * such that the first four elements of the array are
 * equal to the first row of the tmatrix, the second four
 * elements in the array are equal to the second row of the
 * tmatrix, etc. */
void tmatrix::dump(float f[16]) const {
  int i;

  for (i = 0; i < 16; i++) {
    f[i] = m[i];
  }
}

/* input: a tmatrix
 * output: a tmatrix which is the inverse of the input tmatrix.
 * assumptions: the tmatrix to be inverted must be composed only of
 * rotation and translation transformations.
 * on error: the tmatrix returned will not be the inverse of the
 * input tmatrix */
tmatrix tmatrix::inverse(const tmatrix &m) {
  double temp[16];

  temp[0] = m.m[0];
  temp[1] = m.m[4];
  temp[2] = m.m[8];
  temp[4] = m.m[1];
  temp[5] = m.m[5];
  temp[6] = m.m[9];
  temp[8] = m.m[2];
  temp[9] = m.m[6];
  temp[10] = m.m[10];

  temp[3] = -m.m[3] * temp[0] - m.m[7] * temp[1] - m.m[11] * temp[2];
  temp[7] = -m.m[3] * temp[4] - m.m[7] * temp[5] - m.m[11] * temp[6];
  temp[11] = -m.m[3] * temp[8] - m.m[7] * temp[9] - m.m[11] * temp[10];

  temp[12] = temp[13] = temp[14] = 0.0;
  temp[15] = 1.0;
  return tmatrix(temp);
}

/* output: a tmatrix which is the inverse of tmatrix.
 * assumptions: the tmatrix to be inverted must be composed only of
 * rotation and translation transformations.
 * on error: the tmatrix returned will not be the inverse of the
 * input tmatrix */
void tmatrix::getInverse(tmatrix &temp) {
  temp.m[0] = m[0];
  temp.m[1] = m[4];
  temp.m[2] = m[8];
  temp.m[4] = m[1];
  temp.m[5] = m[5];
  temp.m[6] = m[9];
  temp.m[8] = m[2];
  temp.m[9] = m[6];
  temp.m[10] = m[10];

  temp.m[3] = -m[3] * temp.m[0] - m[7] * temp.m[1] - m[11] * temp.m[2];
  temp.m[7] = -m[3] * temp.m[4] - m[7] * temp.m[5] - m[11] * temp.m[6];
  temp.m[11] = -m[3] * temp.m[8] - m[7] * temp.m[9] - m[11] * temp.m[10];

  temp.m[12] = temp.m[13] = temp.m[14] = 0.0;
  temp.m[15] = 1.0;
}

void tmatrix::invert(void) {
  double temp[16];

  temp[0] = m[0];
  temp[1] = m[4];
  temp[2] = m[8];
  temp[4] = m[1];
  temp[5] = m[5];
  temp[6] = m[9];
  temp[8] = m[2];
  temp[9] = m[6];
  temp[10] = m[10];

  temp[3] = -m[3] * temp[0] - m[7] * temp[1] - m[11] * temp[2];
  temp[7] = -m[3] * temp[4] - m[7] * temp[5] - m[11] * temp[6];
  temp[11] = -m[3] * temp[8] - m[7] * temp[9] - m[11] * temp[10];

  temp[12] = temp[13] = temp[14] = 0.0;
  temp[15] = 1.0;

  for (int i = 0; i < 16; i += 4) {
    m[i] = temp[i];
    m[i + 1] = temp[i + 1];
    m[i + 2] = temp[i + 2];
    m[i + 3] = temp[i + 3];
  }
}

/* input: a tmatrix
 * output: the determinant of the tmatrix.
 * assumption: the last row of the tmatrix is 0 0 0 1, as it should be
 *     for a valid ttmatrix.
 * */
double tmatrix::determinant(const tmatrix &m) {
  double d;

  d = m.m[0] * (m.m[5] * m.m[10] - m.m[6] * m.m[9]);
  d -= m.m[4] * (m.m[1] * m.m[10] - m.m[2] * m.m[9]);
  d += m.m[8] * (m.m[1] * m.m[6] - m.m[2] * m.m[5]);
  return (d);
}

/* input: two matrices m1 and m2
 * output: the tmatrix m1*m2 */
tmatrix operator*(const tmatrix &m1, const tmatrix &m2) {
  tmatrix temp;
#if 0
  int i;
  
  for (i = 0; i < 16; i += 4) {
    temp[i]   = m1.m[i]*m2.m[0]   + m1.m[i+1]*m2.m[4] 
	+ m1.m[i+2]*m2.m[8] + m1.m[i+3]*m2.m[12];
    temp[i+1] = m1.m[i]*m2.m[1]   + m1.m[i+1]*m2.m[5] 
	+ m1.m[i+2]*m2.m[9] + m1.m[i+3]*m2.m[13];
    temp[i+2] = m1.m[i]*m2.m[2]    + m1.m[i+1]*m2.m[6]
	+ m1.m[i+2]*m2.m[10] + m1.m[i+3]*m2.m[14];
    temp[i+3] = m1.m[i]*m2.m[3]    + m1.m[i+1]*m2.m[7] 
	+ m1.m[i+2]*m2.m[11] + m1.m[i+3]*m2.m[15];
  }
#else
  temp.m[0] = m1.m[0] * m2.m[0] + m1.m[1] * m2.m[4] + m1.m[2] * m2.m[8] +
              m1.m[3] * m2.m[12];
  temp.m[1] = m1.m[0] * m2.m[1] + m1.m[1] * m2.m[5] + m1.m[2] * m2.m[9] +
              m1.m[3] * m2.m[13];
  temp.m[2] = m1.m[0] * m2.m[2] + m1.m[1] * m2.m[6] + m1.m[2] * m2.m[10] +
              m1.m[3] * m2.m[14];
  temp.m[3] = m1.m[0] * m2.m[3] + m1.m[1] * m2.m[7] + m1.m[2] * m2.m[11] +
              m1.m[3] * m2.m[15];

  temp.m[4] = m1.m[4] * m2.m[0] + m1.m[5] * m2.m[4] + m1.m[6] * m2.m[8] +
              m1.m[7] * m2.m[12];
  temp.m[5] = m1.m[4] * m2.m[1] + m1.m[5] * m2.m[5] + m1.m[6] * m2.m[9] +
              m1.m[7] * m2.m[13];
  temp.m[6] = m1.m[4] * m2.m[2] + m1.m[5] * m2.m[6] + m1.m[6] * m2.m[10] +
              m1.m[7] * m2.m[14];
  temp.m[7] = m1.m[4] * m2.m[3] + m1.m[5] * m2.m[7] + m1.m[6] * m2.m[11] +
              m1.m[7] * m2.m[15];

  temp.m[8] = m1.m[8] * m2.m[0] + m1.m[9] * m2.m[4] + m1.m[10] * m2.m[8] +
              m1.m[11] * m2.m[12];
  temp.m[9] = m1.m[8] * m2.m[1] + m1.m[9] * m2.m[5] + m1.m[10] * m2.m[9] +
              m1.m[11] * m2.m[13];
  temp.m[10] = m1.m[8] * m2.m[2] + m1.m[9] * m2.m[6] + m1.m[10] * m2.m[10] +
               m1.m[11] * m2.m[14];
  temp.m[11] = m1.m[8] * m2.m[3] + m1.m[9] * m2.m[7] + m1.m[10] * m2.m[11] +
               m1.m[11] * m2.m[15];

  temp.m[12] = m1.m[12] * m2.m[0] + m1.m[13] * m2.m[4] + m1.m[14] * m2.m[8] +
               m1.m[15] * m2.m[12];
  temp.m[13] = m1.m[12] * m2.m[1] + m1.m[13] * m2.m[5] + m1.m[14] * m2.m[9] +
               m1.m[15] * m2.m[13];
  temp.m[14] = m1.m[12] * m2.m[2] + m1.m[13] * m2.m[6] + m1.m[14] * m2.m[10] +
               m1.m[15] * m2.m[14];
  temp.m[15] = m1.m[12] * m2.m[3] + m1.m[13] * m2.m[7] + m1.m[14] * m2.m[11] +
               m1.m[15] * m2.m[15];
#endif
  return temp;
}

/* input: a tmatrix m2
 * side effects: the tmatrix pointed to by this will be postmultiplied
 * by m2
 * output: returns the changed tmatrix pointed to by this */
tmatrix &tmatrix::operator*=(const tmatrix &m2) {
  double temp[16];
  int i;

  for (i = 0; i < 16; i += 4) {
    temp[i] = m[i] * m2.m[0] + m[i + 1] * m2.m[4] + m[i + 2] * m2.m[8] +
              m[i + 3] * m2.m[12];
    temp[i + 1] = m[i] * m2.m[1] + m[i + 1] * m2.m[5] + m[i + 2] * m2.m[9] +
                  m[i + 3] * m2.m[13];
    temp[i + 2] = m[i] * m2.m[2] + m[i + 1] * m2.m[6] + m[i + 2] * m2.m[10] +
                  m[i + 3] * m2.m[14];
    temp[i + 3] = m[i] * m2.m[3] + m[i + 1] * m2.m[7] + m[i + 2] * m2.m[11] +
                  m[i + 3] * m2.m[15];
  }
  bcopy(temp, m, 16 * sizeof(double));
  return *this;
}

/* input: a file pointer and a tmatrix
 * output: pretty-prints the elements of the tmatrix to the file specified
 * by the file pointer. */
void tmatrix::print(FILE *fp) const {
  int i;

  for (i = 0; i < 16; i += 4) {
    fprintf(fp, "[%12.6lf %12.6lf %12.6lf %12.6lf]\n", m[i], m[i + 1], m[i + 2],
            m[i + 3]);
  }
}

int tmatrix::read(FILE *infile) {
  int i;

  for (i = 0; i < 16; i += 4) {
    if (fscanf(infile, "%lf %lf %lf %lf", &m[i], &m[i + 1], &m[i + 2],
               &m[i + 3]) != 4) {
      return 0;
    }
  }
  return 1;
}

void tmatrix::write(FILE *outfile) const {
  int i;

  for (i = 0; i < 16; i += 4) {
    fprintf(outfile, "%12.6f %12.6f %12.6f %12.6f\n", m[i], m[i + 1], m[i + 2],
            m[i + 3]);
  }
}

void tmatrix::getTranspose(double d[16]) {
  int i, j;
  for (i = 0; i < 4; i++) {
    for (j = 0; j < 4; j++) {
      d[i + (j << 2)] = m[(i << 2) + j];
    }
  }
}

void tmatrix::getTranspose(float d[16]) {
  int i, j;
  for (i = 0; i < 4; i++) {
    for (j = 0; j < 4; j++) {
      d[i + (j << 2)] = m[(i << 2) + j];
    }
  }
}
