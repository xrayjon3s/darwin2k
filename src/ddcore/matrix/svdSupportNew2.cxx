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
//   $Id: svdSupportNew2.cxx,v 1.12 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: svdSupportNew2.cxx,v $
//   Revision 1.12  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.11  2002/04/01 15:14:53  underdog
//   Found problems with Lapack SVD again, so turned it off.  Argh!!
//
//   Revision 1.10  2002/03/27 16:20:51  underdog
//   (doSVD):
//   Fixed Lapack SVD.
//
//   Since Fortran uses column-major matrices, everything looks transposed to
//   it.  So instead of
//
//           A = UWV,
//
//   if we don't transpose A then the Lapack routine will actually solve
//
//           A^T = (U W V)^T = V^T W^T U^T = V^T W U^T
//
//   but since it will write V^T and U^T as column-major matrices, the result
//   actually looks like normal V and U matrices to C code like yours.  So
//   the only thing you need to do when calling the SVD routine is swap the V
//   and U matrices in the argument list (which is what the code above does).
//
//   Also, dgesvd computes V^T instead of V, so in our code here we need to
//   transpose U after the computation.
//
//   Revision 1.9  2002/02/05 04:02:39  xrayjones
//   Preparing for 0.90 release
//
//   Revision 1.8  2002/01/28 04:01:23  xrayjones
//   Messing w/ LAPACK stuff
//
//   Revision 1.7  2002/01/27 20:20:43  xrayjones
//   Trying to get LAPACK SVD working
//
//   Revision 1.6  2001/12/13 21:45:26  xrayjones
//   Fixing bugs found by Insure
//
//   Revision 1.5  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <ddglobals.h>
#include <mathClasses.h>
#include <matsvd.h>
#include <synObject.h>

#define USE_CHECKS 1
#define USE_BCOPY 1

#include <svd.h>
#include "svdconfig.h"
#include "../svd/svd-core.h"
#include "../svd/svd-lapack.h"

//////////////////////////////////////////////////////////////////////
//
// storage management stuff for SVD routines
//
//////////////////////////////////////////////////////////////////////
typedef struct _svdState {
  int m, m2, n;
  matrix *A;
  vector *w;
  vector *rv;
  matrix *u, *v;
  vector *wt;
  vector *x, *b;
  struct _svdState *next;
} svdState;

typedef struct _ludState {
  int n;
  double d;
  double **A, *x, *b;
  double *vv;
  int *idx;
  struct _ludState *next;
} ludState;

static double small = 1e-12;
static svdState *svdFreeList = NULL;
static int svdAllocCount = 0;
static ludState *ludFreeList = NULL;
static int ludAllocCount = 0;

//////////////////////////////////////////////////////////////////////
//
// static functions
//
//////////////////////////////////////////////////////////////////////
static svdState *makeSVDMatrices(int m, int n, int makeTempVectors = 0) {
  int m2;

  if (m < n) {
    // printf("Adding %d extra zero row(s) to A.\n", n-m);
    m2 = n;
  } else
    m2 = m;

  svdState *st = svdFreeList;
  svdState *prev = svdFreeList;

  while (st && (st->m != m || st->n != n)) {
    prev = st;
    st = st->next;
  }

  if (st) {
    *st->A = 0;
    *st->u = 0;
    *st->w = 0;
    *st->v = 0;

    if (st->b) *st->b = 0;
    if (st->x) *st->x = 0;
    if (st->wt) *st->wt = 0;
    if (st->rv) *st->rv = 0;

    if (st == svdFreeList)
      svdFreeList = st->next;
    else
      prev->next = st->next;

  } else {
    st = new svdState;

    st->m = m;
    st->m2 = m2;
    st->n = n;

    st->A = new matrix(m2, n);
    st->w = new vector(n);
    st->u = new matrix(m, n);
    st->v = new matrix(n, n);
    st->wt = new vector(n);
    st->rv = new vector(n);
    st->x = st->b = NULL;

    svdAllocCount++;
  }

  if (makeTempVectors) {
    if (!st->b) st->b = new vector(m);
    if (!st->x) st->x = new vector(n);
  }

  st->next = NULL;
  return st;
}

static void freeSVDMatrices(svdState *st) {
  st->next = svdFreeList;
  svdFreeList = st;
}

//////////////////////////////////////////////////////////////////////
//
// misc util routines for SVD stuff
//
//////////////////////////////////////////////////////////////////////

static void solveSVD(const vector &b, const matrix &U, const vector &W,
                     const matrix &V, vector &wt, int &rank, double &omega,
                     vector &x) {
  int i, n;
  n = V.nrows();

  rank = 0;
  omega = 1.0;
  for (i = 0; i < n; i++) {
    if (W(i) > small) {
      omega *= W(i);
      wt(i) = 1.0 / W(i);
      rank++;
    } else
      wt(i) = 0.0;
  }

  x = b * U;

  for (i = 0; i < n; i++) {
    x(i) = wt(i) * x(i);
  }

  x = V * x;

  if (rank != n && svdVerboseLevel >= SO_DEBUG) {
    logPrintf("solveSVD: singular matrix.\n");
    logPrintf("  n: %d  rank: %d\n", n, rank);
    PRINT_MATRIX(U);
    PRINT_VECTOR(W);
    PRINT_MATRIX(V);
  }
}

static void decomposeMatrix(const matrix &m1, matrix &m2) {
  bcopy(m1.elem(), m2.elem(), m2.nrows() * m2.ncols() * sizeof(double));
}

static int vectorToDiagMatrix(vector &M, matrix &m) {
  int row, col;

#if USE_CHECKS
  if (m.nrows() != m.ncols()) {
    fprintf(stderr, "vToDM: matrix not diagonal (%d x %d)\n", m.nrows(),
            m.ncols());
    return 0;
  }
#endif

  for (row = 0; row < m.nrows(); row++) {
    for (col = 0; col < m.ncols(); col++) {
      if (row != col)
        m(row, col) = 0;
      else
        m(row, col) = M(row);
    }
  }

  return 1;
}

static void composeVector(vector &v, vector &mv, const int *unused) {
  int i, i2;

  i2 = 0;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) {
      mv(i) = 0;
      continue;
    }
    mv(i) = v(i2);
    i2++;
  }
}

static void decomposeVector(const vector &mv, vector &v, const int *unused) {
  int i, i2;

  i2 = 0;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) continue;
    v(i2) = mv(i);
    i2++;
  }
}

static void composeMatrix(const matrix &m1, matrix &m2) {
  bcopy(m1.elem(), m2.elem(), m1.nrows() * m1.ncols() * sizeof(double));
}

static void composeMatrix(const matrix &M11, const matrix &M12,
                          const matrix &M2, matrix &m2) {
  int row;
  const double *arr, *arr2;

  arr = M11.elem();
  arr2 = M12.elem();
  for (row = 0; row < M11.nrows(); row++) {
    bcopy(arr, &m2(row, 0), M11.ncols() * sizeof(double));
    bcopy(arr2, &m2(row, M11.ncols()), M12.ncols() * sizeof(double));
    arr += M11.ncols();
    arr2 += M12.ncols();
  }

  arr = M2.elem();
  for (row = 0; row < M2.nrows(); row++) {
    bcopy(arr, &m2(row + M11.nrows(), 0), M2.ncols() * sizeof(double));
    arr += M2.ncols();
  }
}

static void composeMatrix(const matrix &M11, const matrix &M12,
                          const matrix &M2, matrix &m2, const int *unused) {
  int row, col;
  int r2, c2;

  r2 = 0;
  for (row = 0; row < M11.nrows(); row++) {
    if (unused && unused[row]) continue;

    c2 = 0;
    for (col = 0; col < M11.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2(r2, c2) = M11(row, col);
      c2++;
    }

    for (col = 0; col < M12.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2(r2, c2) = M12(row, col + M11.ncols());
      c2++;
    }
    r2++;
  }

  for (row = 0; row < M2.nrows(); row++) {
    if (unused && unused[row + M11.nrows()]) continue;

    c2 = 0;
    for (col = 0; col < M2.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2(r2, c2) = M2(row, col);
      c2++;
    }
    r2++;
  }
}

static void composeMatrix(const matrix &m1, matrix &m2, const int *unusedRows,
                          const int *unusedCols) {
  int row, col;
  int r2, c2;

  r2 = 0;
  for (row = 0; row < m1.nrows(); row++) {
    if (unusedRows && unusedRows[row]) continue;

    c2 = 0;
    for (col = 0; col < m1.ncols(); col++) {
      if (unusedCols && unusedCols[col]) continue;
      m2(r2, c2) = m1(row, col);
      c2++;
    }
    r2++;
  }
}

//////////////////////////////////////////////////////////////////////
//
// useful public SVD functions
//
//////////////////////////////////////////////////////////////////////
void setMinSV(double s) { small = s; }

void freeSVDList(void) {
  svdState *st = svdFreeList;

  if (svdVerboseLevel >= SO_INFO) {
    printf("[new svd]\n");
    printf("svdAllocCount: %d\n", svdAllocCount);
  }

  while (st) {
    delete st->A;
    delete st->rv;

    delete st->u;
    delete st->w;
    delete st->v;
    delete st->wt;
    if (st->b) delete st->b;
    if (st->x) delete st->x;

    svdState *temp = st;
    st = st->next;
    delete temp;
  }
  svdFreeList = NULL;
  freeLUDList();
}

int doSVD(const matrix &A, vector &x, const vector &b, int *rank, double *omega,
          matrix *nullSpace, const int *unusedRows, const int *unusedCols) {
  svdState *st;
  int i, j;
  int nr = A.nrows(), nc = A.ncols();
  int Rank;
  double Omega;

  if (!rank) rank = &Rank;
  if (!omega) omega = &Omega;

  if (unusedRows) {
    for (int i = 0; i < b.size(); i++) {
      if (unusedRows[i]) nr--;
    }
  }

  if (unusedCols) {
    for (int i = 0; i < x.size(); i++) {
      if (unusedCols[i]) nc--;
    }
  }

  st = makeSVDMatrices(nr, nc, (unusedRows || unusedCols) ? 1 : 0);

  if (unusedRows || unusedCols) {
    composeMatrix(A, *st->A, unusedRows, unusedCols);
  } else {
    composeMatrix(A, *st->A);
  }

#if HAVE_LAPACK
#undef HAVE_LAPACK
#define HAVE_LAPACK 0
#endif
#if HAVE_LAPACK
  if (!svd_sgesvd(*st->v, *st->w, *st->u, *st->A)) {
    if (svdVerboseLevel >= SO_WARNINGS) {
      logPrintf("svd_sgesvd failed\n");
    }
  }
  st->u->transpose();
#else
  if (svdTryOrder == 0) {
    if (!svdnew(*st->A, *st->w, *st->v, *st->rv)) {
      if (svdVerboseLevel >= SO_WARNINGS) {
        logWarning("doSVD");
        logPrintf("  svdnew failed\n");
      }
      // rebuild A and try a different routine.
      if (unusedRows || unusedCols) {
        composeMatrix(A, *st->A, unusedRows, unusedCols);
      } else {
        composeMatrix(A, *st->A);
      }
      if (svdVerboseLevel >= SO_ULTRASPEW) {
        PRINT_MATRIX(*st->A);
      }
      if (!SVDecomp(*st->A, *st->w, *st->v, *st->rv)) {
        if (svdVerboseLevel >= SO_ERRORS) {
          logError("doSVD");
          logPrintf("  SVDecomp and svdnew both failed\n");
        }
        freeSVDMatrices(st);
        return -1;
      }
    }
  } else {
    if (!SVDecomp(*st->A, *st->w, *st->v, *st->rv)) {
      if (svdVerboseLevel >= SO_WARNINGS) {
        logWarning("doSVD");
        logPrintf("  SVDecomp failed\n");
      }
      // rebuild A and try a different routine.
      if (unusedRows || unusedCols) {
        composeMatrix(A, *st->A, unusedRows, unusedCols);
      } else {
        composeMatrix(A, *st->A);
      }
      if (svdVerboseLevel >= SO_ULTRASPEW) {
        PRINT_MATRIX(*st->A);
      }
      if (!svdnew(*st->A, *st->w, *st->v, *st->rv)) {
        if (svdVerboseLevel >= SO_ERRORS) {
          logError("doSVD");
          logPrintf("  svdNew and SVDecomp both failed\n");
        }
        freeSVDMatrices(st);
        return -1;
      }
    }
  }

  decomposeMatrix(*st->A, *st->u);
#endif
  /*
  LPRINT_MATRIX(*st->u);
  LPRINT_MATRIX(*st->w);
  LPRINT_MATRIX(*st->v);
  */
  if (unusedRows || unusedCols) {
    int j;

    vector *xptr = &x;
    const vector *bptr = &b;

    // copy b into btemp if necessary
    if (unusedRows) {
      j = 0;
      for (i = 0; i < b.size(); i++) {
        if (unusedRows[i]) continue;
        (*st->b)(j++) = b(i);
      }
      bptr = st->b;
    }
    if (unusedCols) xptr = st->x;

    solveSVD(*bptr, *st->u, *st->w, *st->v, *st->wt, *rank, *omega, *xptr);

    if (unusedCols) {
      // copy xtemp into x if necessary
      j = 0;
      for (i = 0; i < x.size(); i++) {
        if (unusedCols[i]) {
          x(i) = 0;
        } else {
          x(i) = (*st->x)(j++);
        }
      }
    }
  } else {
    solveSVD(b, *st->u, *st->w, *st->v, *st->wt, *rank, *omega, x);
  }

  int k = 0;

  if (*rank != st->w->size()) {
    if (nullSpace) {
      nullSpace->resize(A.ncols(), st->w->size() - *rank);
      if (unusedCols) {
        for (i = 0; i < st->v->ncols(); i++) {
          int row = 0;
          if (st->w->elem(i) > small) continue;
          // the corresponding column of v is a nullspace basis vector
          for (j = 0; j < st->v->nrows(); j++) {
            if (unusedCols[j]) {
              (*nullSpace)(j, k) = 0;
            } else {
              (*nullSpace)(j, k) = (*st->v)(row++, i);
            }
          }
          k++;
        }
      } else {
        for (i = 0; i < st->v->ncols(); i++) {
          if (st->w->elem(i) > small) continue;
          // the corresponding column of v is a nullspace basis vector
          for (j = 0; j < st->v->nrows(); j++) {
            (*nullSpace)(j, k) = (*st->v)(j, i);
          }
          k++;
        }
      }
      if (k != st->w->size() - *rank) {
        logError("doSVD");
        logPrintf("k (%d) not equal to n-rank (%d)\n", k,
                  st->w->size() - *rank);
      }
    }
    freeSVDMatrices(st);
    return 1;
  }
  freeSVDMatrices(st);
  return 0;
}

int doSVD2(const matrix &A11, const matrix &A12, const matrix &A2, vector &x,
           const vector &b1, const vector &b2, const int *unused) {
  svdState *st;
  int i;
  int n = A2.ncols();
  int rank;
  double omega;

#if USE_CHECKS
  if (A11.ncols() + A12.ncols() != A11.nrows() + A2.nrows() ||
      A11.nrows() != A12.nrows() || A11.ncols() + A12.ncols() != A2.ncols()) {
    logError("doSVD2");
    logPrintf("bad matrix sizes: A11 = %dx%d, A12 = %dx%d, A2 = %dx%d\n",
              A11.nrows(), A11.ncols(), A12.nrows(), A12.ncols(), A2.nrows(),
              A2.ncols());
    return 0;
  }

#endif

  if (unused) {
    for (int i = 0; i < n; i++) {
      if (unused[i]) n--;
    }
  }

  st = makeSVDMatrices(n, n, 1);

  if (unused) {
    composeMatrix(A11, A12, A2, *st->A, unused);
  } else {
    composeMatrix(A11, A12, A2, *st->A);
  }

  if (svdVerboseLevel >= SO_DEBUG) {
    PRINT_MATRIX(A11);
    PRINT_MATRIX(A12);
    PRINT_MATRIX(A2);
    LPRINT_MATRIX(*st->A);
  }

  if (!svdnew(*st->A, *st->w, *st->v, *st->rv)) {
    if (svdVerboseLevel >= SO_WARNINGS) {
      logWarning("doSVD2");
      logPrintf("  svdnew failed.\n");
    }
    if (unused) {
      composeMatrix(A11, A12, A2, *st->A, unused);
    } else {
      composeMatrix(A11, A12, A2, *st->A);
    }
    if (!SVDecomp(*st->A, *st->w, *st->v, *st->rv)) {
      if (svdVerboseLevel >= SO_ERRORS) {
        logError("doSVD2");
        logPrintf("  SVDecomp failed.\n");
      }
      freeSVDMatrices(st);
      return -1;
    }
  }

  decomposeMatrix(*st->A, *st->u);

  if (svdVerboseLevel >= SO_ULTRASPEW) {
    PRINT_MATRIX(*st->A);
    PRINT_VECTOR(*st->w);
    PRINT_MATRIX(*st->v);
    PRINT_VECTOR(*st->b);
  }

  if (unused) {
    int j;

    // copy b into btemp if necessary
    j = 0;
    for (i = 0; i < b1.size(); i++) {
      if (unused[i]) continue;
      (*st->b)(j++) = b1(i);
    }
    for (i = 0; i < b2.size(); i++) {
      if (unused[i + b1.size()]) continue;
      (*st->b)(j++) = b2(i);
    }

    solveSVD(*st->b, *st->u, *st->w, *st->v, *st->wt, rank, omega, *st->x);

    // copy xtemp into x if necessary
    j = 0;
    for (i = 0; i < x.size(); i++) {
      if (unused[i]) {
        x(i) = 0;
      } else {
        x(i) = (*st->x)(j++);
      }
    }
  } else {
    // copy b1, b2 into b
    bcopy(&b1(0), &((*st->b)(0)), b1.size() * sizeof(double));
    bcopy(&b2(0), &((*st->b)(b1.size())), b2.size() * sizeof(double));

    solveSVD(*st->b, *st->u, *st->w, *st->v, *st->wt, rank, omega, *st->x);

    // copy result into x1, x2
    bcopy(&((*st->x)(0)), &x(0), x.size() * sizeof(double));
  }

  if (svdVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("doSVD2:\n");
    logPrintf("rank: %d\n", rank);
    if (unused) {
      composeMatrix(A11, A12, A2, *st->A, unused);
    } else {
      composeMatrix(A11, A12, A2, *st->A);
    }
    PRINT_VECTOR(*st->w);
    PRINT_VECTOR(*st->x);
    PRINT_VECTOR(x);
    PRINT_VECTOR(*st->b);
    PRINT_VECTOR(*st->A * *st->x - *st->b);
    PRINT_VECTOR(*st->A * x - *st->b);
    PRINT_VECTOR(b1);
    PRINT_VECTOR(b2);
  }

  freeSVDMatrices(st);

  return 1;
}

//////////////////////////////////////////////////////////////////////
// findNullspace(const matrix &A, matrix &NS, int *unusedRows,
//               int *unusedCols)
// computes the basis vectors of the nullspace of A, and stores them
// in the columns of NS.
//
// if unusedRows != 0 and unusedRows[i] == 1, then the ith element of
// vectors in the range of A (e.g. a(i) in a = A*x) are "don't cares"--
// we don't care about how they are affected, and so there will be
// extra nullspace basis vectors accordingly.
//
// if unusedCols != 0 and unusedCols[i] == 1, then the ith element
// of vectors in the domain of A (e.g. x(i) in a = A*x) are assumed to
// always be zero.  To enforce this, the nullspace basis vectors have
// their ith elements set to zero.
//
// The vectors returned are orthonormal, so computing a projection
// onto the nullspace can be done with the outer product
// P = NS*transpose(NS).
//////////////////////////////////////////////////////////////////////
int findNullspace(const matrix &A, matrix &NS, int *unusedRows,
                  int *unusedCols) {
  int i, j, retval;
  int m = A.nrows(), n = A.ncols();

  if (unusedRows) {
    if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("unusedRows: ");
    for (int i = 0; i < A.nrows(); i++) {
      if (unusedRows[i]) m--;
      if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("%d", unusedRows[i]);
    }
    if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("\n");
  }

  if (unusedCols) {
    if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("unusedCols: ");
    for (int i = 0; i < A.ncols(); i++) {
      if (unusedCols[i]) n--;
      if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("%d", unusedCols[i]);
    }
    if (nullspaceVerboseLevel >= SO_DEBUG) logPrintf("\n");
  }
  svdState *st = makeSVDMatrices(m, n, (unusedRows || unusedCols) ? 1 : 0);

  if (unusedRows || unusedCols) {
    composeMatrix(A, *st->A, unusedRows, unusedCols);
  } else {
    composeMatrix(A, *st->A);
  }

  if (nullspaceVerboseLevel >= SO_DEBUG) {
    logPrintf("A:\n");
    PRINT_MATRIX(*st->A);
  }

  if (!svdnew(*st->A, *st->w, *st->v, *st->rv)) {
    if (nullspaceVerboseLevel >= SO_WARNINGS) {
      logWarning("findNullspace");
      logPrintf("svdnew failed.\n");
    }
    if (unusedRows || unusedCols) {
      composeMatrix(A, *st->A, unusedRows, unusedCols);
    } else {
      composeMatrix(A, *st->A);
    }

    if (!SVDecomp(*st->A, *st->w, *st->v, *st->rv)) {
      freeSVDMatrices(st);
      if (nullspaceVerboseLevel >= SO_ERRORS) {
        logError("findNullspace");
        logPrintf("SVDecomp failed.\n");
      }
      return 0;
    }
  }

  decomposeMatrix(*st->A, *st->u);

  int rank = 0;
  for (i = 0; i < st->n; i++) {
    if (st->w->elem(i) > small) {
      rank++;
    }
  }

  int k = 0;
  if (rank != st->w->size()) {
    NS.resize(A.ncols(), st->w->size() - rank);
    if (unusedCols) {
      for (i = 0; i < st->v->ncols(); i++) {
        if (st->w->elem(i) > small) continue;
        // ith column of v is a nullspace basis vector
        int row = 0;
        for (j = 0; j < st->v->nrows(); j++) {
          if (unusedCols[j]) {
            NS(j, k) = 0;
          } else {
            NS(j, k) = (*st->v)(row++, i);
          }
        }
        k++;
      }
    } else {
      for (i = 0; i < st->v->ncols(); i++) {
        if (st->w->elem(i) > small) continue;
        // ith column of v is a nullspace basis vector
        for (j = 0; j < st->v->nrows(); j++) {
          NS(j, k) = (*st->v)(j, i);
        }
        k++;
      }
    }
    retval = 1;
    if (k != st->w->size() - rank) {
      logError("findNullspace");
      logPrintf("k (%d) not equal to n-rank (%d)\n", k, st->w->size() - rank);
    }
  } else {
    retval = 0;
  }
  freeSVDMatrices(st);

  return retval;
}

int pseudoInverse(const matrix &A, matrix &inv) {
  svdState *st;
  int m = A.nrows(), n = A.ncols();

  // need to do this here to force makeSVDMatrices() to allocate
  // u with proper # rows
  if (m < n) m = n;

  st = makeSVDMatrices(m, n);
  composeMatrix(A, *st->A);

  if (!svdnew(*st->A, *st->w, *st->v, *st->rv)) {
    *st->A = A;
    if (svdVerboseLevel >= SO_WARNINGS) {
      logWarning("pseudoInverse");
      logPrintf("  svdnew failed\n");
    }
    if (!SVDecomp(*st->A, *st->w, *st->v, *st->rv)) {
      if (svdVerboseLevel >= SO_ERRORS) {
        logError("pseudoInverse");
        logPrintf("  SVDecomp failed\n");
      }
      freeSVDMatrices(st);
      return 0;
    }
  }

  decomposeMatrix(*st->A, *st->u);

  for (int i = 0; i < st->n; i++) {
    if ((*st->w)(i) > small) {
      (*st->w)(i) = 1.0 / (*st->w)(i);
    } else
      (*st->w)(i) = 0.0;
  }

  if (inv.nrows() != st->v->nrows() || inv.ncols() != st->u->nrows()) {
    inv.resize(st->v->nrows(), st->u->nrows());
  }

  // matrix utranspose = ~(*st->u);
  // inv = (*st->v)*(*st->w)*utranspose;

  diagMatrixMult(*st->v, *st->w);
  mmultTranspose(inv, *st->v, *st->u);

  freeSVDMatrices(st);

  return 1;
}
