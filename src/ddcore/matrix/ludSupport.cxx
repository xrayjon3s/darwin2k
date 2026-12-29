#define D2K_INTERNAL
#include <systemIncs.h>

#include <float.h>

#include <algorithm>

#include <mathClasses.h>
#include <svd.h>
#include <synObject.h>

#include "../svd/svd-core.h"
#include "svdconfig.h"

#define USE_CHECKS 1
#define USE_BCOPY 1

#if USE_OLD_LUD

typedef struct _ludState {
  int n;
  double d;
  double **A, *x, *b;
  double *vv;
  int *idx;
  struct _ludState *next;
} ludState;

static ludState *ludFreeList = NULL;
static int ludAllocCount = 0;

//////////////////////////////////////////////////////////////////////
//
// misc util routines for NR SVD stuff
//
//////////////////////////////////////////////////////////////////////

static void printNrcMatrix(double **M, int nr, int nc) {
  int row, col;

  for (row = 1; row <= nr; row++) {
    for (col = 1; col <= nc; col++) {
      printf("%.6f ", M[row][col]);
    }
    printf("\n");
  }
}

static void printNrcVector(double *v, int nc) {
  int col;

  for (col = 1; col <= nc; col++) {
    printf("%.6f ", v[col]);
  }
  printf("\n");
}

static void nrcVectorToMvector(const double *v, vector &mv) {
  bcopy(v + 1, &mv(0), mv.size() * sizeof(double));
}

static void nrcVectorToMvector(const double *v, vector &mv, const int *unused) {
  int i, i2;

  i2 = 1;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) {
      mv(i) = 0;
      continue;
    }
    mv(i) = v[i2];
    i2++;
  }
}

static void matrixToNrcMatrix(const matrix &m1, double **m2) {
  bcopy(m1.elem(), &(m2[1][1]), m1.nrows() * m1.ncols() * sizeof(double));
}

static void matrixToNrcMatrix(const matrix &m1, double **m2,
                              const int *unusedRows, const int *unusedCols) {
  int row, col;
  int r2, c2;

  r2 = 1;
  for (row = 0; row < m1.nrows(); row++) {
    if (unusedRows && unusedRows[row]) continue;

    c2 = 1;
    for (col = 0; col < m1.ncols(); col++) {
      if (unusedCols && unusedCols[col]) continue;
      m2[r2][c2] = m1(row, col);
      c2++;
    }
    r2++;
  }
}

static void vectorToNrcVector(const vector &mv, double *v) {
  bcopy(&(mv(0)), v + 1, mv.size() * sizeof(double));
}

static void vectorToNrcVector(const vector &mv, double *v, const int *unused) {
  int i, i2;

  i2 = 1;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) continue;
    v[i2] = mv(i);
    i2++;
  }
}

static ludState *makeLUDMatrices(int n) {
  ludState *st = ludFreeList;
  ludState *prev = ludFreeList;

  while (st && st->n != n) {
    prev = st;
    st = st->next;
  }

  if (st) {
    if (st == ludFreeList)
      ludFreeList = st->next;
    else
      prev->next = st->next;

  } else {
    st = new ludState;

    st->n = n;

    st->A = dmatrix(1, n, 1, n);
    st->x = dvector(1, n);
    st->b = dvector(1, n);
    st->idx = new int[n + 1];
    st->vv = dvector(1, n);
    ludAllocCount++;
  }

  st->next = NULL;
  return st;
}

static void freeLUDMatrices(ludState *st) {
  st->next = ludFreeList;
  ludFreeList = st;
}

void freeLUDList(void) {
  ludState *st = ludFreeList;

  if (ludVerboseLevel >= SO_INFO) {
    printf("[old lud]\n");
    printf("ludAllocCount: %d\n", ludAllocCount);
  }

  while (st) {
    free_dmatrix(st->A, 1, st->n, 1, st->n);
    free_dvector(st->x, 1, st->n);
    free_dvector(st->b, 1, st->n);
    free_dvector(st->vv, 1, st->n);

    delete[] st->idx;

    ludState *temp = st;
    st = st->next;
    delete temp;
  }
  ludFreeList = NULL;
}

// Whether the matrix is singular according to its LU decomposition. Its pivots
// may then be the result of rounding only, instead of zero.
static int isSingular(double **lu, int n) {
  double smallest = fabs(lu[1][1]), largest = smallest;
  for (int i = 2; i <= n; i++) {
    smallest = std::min(smallest, fabs(lu[i][i]));
    largest = std::max(largest, fabs(lu[i][i]));
  }
  // like the default cutoff of the singular values in doSVD
  const double cutoff = 1e-12;
  return !(smallest > cutoff && smallest > n * DBL_EPSILON * largest);
}

int doLUD(const matrix &A, vector &x, const vector &b, const int *unused,
          int trySVD) {
  int n = A.nrows();
  if (n == 0) return 1;
  ludState *st;

  if (unused) {
    int numUsed = n;
    for (int i = 0; i < n; i++) {
      if (unused[i]) numUsed--;
    }
    if (numUsed == 0) {
      x = 0;
      return 1;
    }

    st = makeLUDMatrices(numUsed);
    matrixToNrcMatrix(A, st->A, unused, unused);
    vectorToNrcVector(b, st->b, unused);
  } else {
    st = makeLUDMatrices(n);
    matrixToNrcMatrix(A, st->A);
    vectorToNrcVector(b, st->b);
  }

  if (ludVerboseLevel >= SO_DEBUG) {
    logPrintf("doLUD matrices:\nA:\n");
    printNrcMatrix(st->A, st->n, st->n);
    logPrintf("b: ");
    printNrcVector(st->b, st->n);
  }

  if (!ludcmp(st->A, st->n, st->idx, &st->d, st->vv) ||
      isSingular(st->A, st->n)) {
    if (ludVerboseLevel >= SO_WARNINGS) {
      logWarning("doLUD");
      logPrintf("matrix was not invertible.\n");
      logPrintf("using SVD instead\n");
    }
    freeLUDMatrices(st);
    if (!trySVD) {
      return 0;
    }
    if (doSVD(A, x, b, NULL, NULL, NULL, unused, unused) == -1) {
      if (ludVerboseLevel >= SO_ERRORS) {
        logError("doLUD");
        logPrintf("  LUD and SVD both failed.\n");
      }
      return 0;
    }
    return 1;
  }
  lubksb(st->A, st->n, st->idx, st->b);

  if (unused) {
    nrcVectorToMvector(st->b, x, unused);
  } else {
    nrcVectorToMvector(st->b, x);
  }

  if (ludVerboseLevel >= SO_DEBUG) {
    logPrintf("x: ");
    printNrcVector(st->b, st->n);
  }
  freeLUDMatrices(st);
  return 1;
}

#endif

#if USE_NEW_LUD
//////////////////////////////////////////////////////////////////////
// new LUD routines
//////////////////////////////////////////////////////////////////////

typedef struct _ludState {
  int n;
  double d;
  double **A, *x, *b;
  double *vv;
  int *idx;
  struct _ludState *next;
} ludState;

static ludState *ludFreeList = NULL;
static int ludAllocCount = 0;

static void freeLUDMatrices(ludState *st) {
  st->next = ludFreeList;
  ludFreeList = st;
}

static ludState *makeLUDMatrices(int n) {
  ludState *st = ludFreeList;
  ludState *prev = ludFreeList;

  while (st && st->n != n) {
    prev = st;
    st = st->next;
  }

  if (st) {
    if (st == ludFreeList)
      ludFreeList = st->next;
    else
      prev->next = st->next;

  } else {
    st = new ludState;

    st->n = n;

    st->A = dmatrix(0, n - 1, 0, n - 1);
    st->x = dvector(0, n - 1);
    st->b = dvector(0, n - 1);
    st->idx = new int[n + 1];
    st->vv = dvector(0, n - 1);
    ludAllocCount++;
  }

  st->next = NULL;
  return st;
}

static void matrixToNrcMatrix(const matrix &m1, double **m2) {
  bcopy(m1.elem(), &(m2[0][0]), m1.nrows() * m1.ncols() * sizeof(double));
}

static void vectorToNrcVector(const vector &mv, double *v) {
  bcopy(&(mv(0)), v, mv.size() * sizeof(double));
}

static void vectorToNrcVector(const vector &mv, double *v, const int *unused) {
  int i, i2;

  i2 = 0;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) continue;
    v[i2] = mv(i);
    i2++;
  }
}

int doLUD(const matrix &A, vector &x, const vector &b, const int *unused) {
  int n = A.nrows();
  ludState *st;

  if (unused) {
    int numUsed = n;
    for (int i = 0; i < n; i++) {
      if (unused[i]) numUsed--;
    }

    st = makeLUDMatrices(numUsed);
    composeMatrix(A, *st->A, unused, unused);
    composeVector(b, *st->b, unused);
  } else {
    st = makeLUDMatrices(n);
    composeMatrix(A, *st->A);
    *st->b = b;
  }

  if (ludVerboseLevel >= SO_DEBUG) {
    logPrintf("doLUD matrices:\nA:\n");
    PRINT_MATRIX(*st->A);
    PRINT_VECTOR(*st->b);
  }

  if (!ludnew(st->A, st->n, st->idx, &st->d, st->vv)) {
    logError("doLUD");
    logPrintf("matrix was not invertible.\n");
    freeLUDMatrices(st);
    logPrintf("using SVD instead\n");
    if (doSVD(A, x, b, NULL, NULL, NULL, unused, unused) == -1) return 0;
    return 1;
  }
  ludSolve(st->A, st->n, st->idx, st->b);

  if (unused) {
    decomposeVector(*st->b, x, unused);
  } else {
    x = *st->b;
  }

  if (ludVerboseLevel >= SO_DEBUG) {
    PRINT_VECTOR(st->b);
  }
  freeLUDMatrices(st);
  return 1;
}

void freeLUDList(void) {
  ludState *st = ludFreeList;

  if (ludVerboseLevel >= SO_INFO) {
    printf("[new lud]\n");
    printf("ludAllocCount: %d\n", ludAllocCount);
  }

  while (st) {
    free_dmatrix(st->A, 0, st->n - 1, 0, st->n - 1);
    free_dvector(st->x, 0, st->n - 1);
    free_dvector(st->b, 0, st->n - 1);
    free_dvector(st->vv, 0, st->n - 1);

    delete[] st->idx;

    ludState *temp = st;
    st = st->next;
    delete temp;
  }
  ludFreeList = NULL;
}

#endif
