#include <systemIncs.h>

#include <mathClasses.h>
#include <svd.h>
#include <synObject.h>


#define USE_CHECKS 1
#define USE_BCOPY 1

#include "svdcmp.h" 

int ludVerboseLevel = SO_DEBUG;
int nullspaceVerboseLevel = SO_ERRORS;

static double small = 1e-6;

void setMinSV(double s) {
  small = s;
}

//////////////////////////////////////////////////////////////////////
//
// storage management stuff for SVD routines
//
//////////////////////////////////////////////////////////////////////
typedef struct _svdState {
  int m, m2, n;
  double **A, **V, *W;
  double *rv;
  matrix *u, *w, *v;
  vector *wt;
  vector *x, *b;
  struct _svdState *next;
} svdState;

static svdState *svdFreeList = NULL;
static int svdAllocCount = 0;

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

svdState *makeSVDMatrices(int m, int n, int makeTempVectors = 0) {
  int m2;

  if (m < n) {
    //printf("Adding %d extra zero row(s) to A.\n", n-m);
    m2 = n;
  } else m2 = m;

  svdState *st = svdFreeList;
  svdState *prev = svdFreeList;

  while (st && (st->m != m || st->n != n)) {
    prev = st;
    st = st->next;
  }

  if (st) {
    clear_dmatrix(st->A, 0, st->m2-1, 0, st->n-1);
    clear_dmatrix(st->V, 0, st->n-1, 0, st->n-1);
    bzero(st->W, n*sizeof(double));
    bzero(st->u->elem(), m*n*sizeof(double));
    bzero(st->w->elem(), n*n*sizeof(double));
    bzero(st->v->elem(), n*n*sizeof(double));

    if (st == svdFreeList) svdFreeList = st->next;
    else prev->next = st->next;

  } else {
    st = new svdState;

    st->m = m;
    st->m2 = m2;
    st->n = n;

    st->A = dmatrix(0, m2-1, 0, n-1);
    st->V = dmatrix(0, n-1, 0, n-1);
    st->W = dvector(0, n-1);
    st->u = new matrix(m, n);
    st->w = new matrix(n, n);
    st->v = new matrix(n, n);
    st->wt = new vector(n);
    st->rv = dvector(0, n-1);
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

void freeSVDMatrices(svdState *st) {
  st->next = svdFreeList;
  svdFreeList = st;
}

void freeSVDList(void) {
  svdState *st = svdFreeList;

  printf("svdAllocCount: %d\n", svdAllocCount);

  while (st) {
    free_dmatrix(st->A, 0, st->m2-1, 0, st->n-1);
    free_dmatrix(st->V, 0, st->n-1, 0, st->n-1);
    free_dvector(st->W, 0, st->n-1);
    free_dvector(st->rv, 0, st->n-1);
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

ludState *makeLUDMatrices(int n) {
  ludState *st = ludFreeList;
  ludState *prev = ludFreeList;

  while (st && st->n != n) {
    prev = st;
    st = st->next;
  }

  if (st) {
    if (st == ludFreeList) ludFreeList = st->next;
    else prev->next = st->next;

  } else {
    st = new ludState;

    st->n = n;

    st->A = dmatrix(0, n-1, 0, n-1);
    st->x = dvector(0, n-1);
    st->b = dvector(0, n-1);
    st->idx = new int[n+1];
    st->vv = dvector(0, n-1);
    ludAllocCount++;
  } 

  st->next = NULL;
  return st;
}

void freeLUDMatrices(ludState *st) {
  st->next = ludFreeList;
  ludFreeList = st;
}

void freeLUDList(void) {
  ludState *st = ludFreeList;

  printf("ludAllocCount: %d\n", ludAllocCount);

  while (st) {
    free_dmatrix(st->A, 0, st->n-1, 0, st->n-1);
    free_dvector(st->x, 0, st->n-1);
    free_dvector(st->b, 0, st->n-1);
    free_dvector(st->vv, 0, st->n-1);

    delete [] st->idx;

    ludState *temp = st;
    st = st->next;
    delete temp;
  }
  ludFreeList = NULL;
}

//////////////////////////////////////////////////////////////////////
//
// misc util routines for NR SVD stuff
//
//////////////////////////////////////////////////////////////////////

void printNrcMatrix(double **M, int nr, int nc) {
  int row, col;

  for (row = 0; row < nr; row++) {
    for (col = 0; col < nc; col++) {
      printf("%.6f ", M[row][col]);
    }
    printf("\n");
  }
}

void printNrcVector(double *v, int nc) {
  int col;
  
  for (col = 0; col < nc; col++) {
    printf("%.6f ", v[col]);
  }
  printf("\n");
}

void solveSVD(const vector &b, const matrix &U, const matrix &W, 
	      const matrix &V, vector &wt, 
	      int &rank, double &omega, vector &x) {
  int i, n;
  n = V.nrows();

  rank = 0;
  omega = 1.0;
  for (i = 0; i < n; i++) {
    if (W(i, i) > small) { 
      omega *= W(i, i);
      wt(i) = 1.0/W(i,i);
      rank++;
    }
    else wt(i) = 0.0;
  }

  x = b*U;
  
  for (i = 0; i < n; i++) {
    x(i) = wt(i)*x(i);
  }

  x = V*x;
}

void nrcMatrixToMatrix(double **M, matrix &m) {
#if USE_BCOPY
  bcopy(&(M[0][0]), m.elem(), m.nrows()*m.ncols()*sizeof(double));
  int nr = m.nrows();
  int nc = m.ncols();

#else 
  int row, col;

  for (row = 0; row < nr; row++) {
    for (col = 0; col < nc; col++) {
      m(row, col) = M[row][col];
    }
  }
#endif
}

void nrcMatrixToMatrix(double **M, matrix &m, const int *unused) {
  int nr = m.nrows();
  int nc = m.ncols();
  int row, col, r2, c2;

  r2 = 0;
  for (row = 0; row < nr; row++) {

    if (unused[row]) continue;
    c2 = 0;

    for (col = 0; col < nc; col++) {
      if (unused[col]) continue;

      m(row, col) = M[r2][c2];
      c2++;
    }

    r2++;
  }
}

int nrcVectorToDiagMatrix(const double *M, matrix &m) {
  int nr = m.nrows();
  int row, col;

#if USE_CHECKS
  if (m.nrows() != m.ncols()) {
    fprintf(stderr, "nvToDM: matrix not diagonal (%d x %d)\n", m.nrows(), m.ncols());
    return 0;
  }
#endif

  for (row = 0; row < m.nrows(); row++) {
    for (col = 0; col < m.ncols(); col++) {
      if (row != col) m(row, col) = 0;
      else m(row, col) = M[row];
    }
  }

  return 1;
}

void nrcVectorToMvector(const double *v, vector &mv) {
  bcopy(v, &mv(0), mv.size()*sizeof(double));
}

void nrcVectorToMvector(const double *v, vector &mv, const int *unused) {
  int i, i2;

  i2 = 0;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) {
      mv(i) = 0;
      continue;
    }
    mv(i) = v[i2];
    i2++;
  }
}

void vectorToNrcVector(const vector &mv, double *v) {
  bcopy(&(mv(0)), v, mv.size()*sizeof(double)); 
}

void vectorToNrcVector(const vector &mv, double *v, const int *unused) {
  int i, i2;

  i2 = 0;

  for (i = 0; i < mv.size(); i++) {
    if (unused[i]) continue;
    v[i2] = mv(i);
    i2++;
  }
}

void nrcMatrixSetRow(double **m, int row, int numCols, double *vals) {
#if USE_BCOPY
  bcopy(vals, &(m[row][0]), numCols*sizeof(double));
#else
  int i;

  for (i = 0; i < numCols; i++) {
    m[row][i] = vals[i];
  }
#endif
}

void matrixToNrcMatrix(const matrix &m1, double **m2) {
#if USE_BCOPY
  bcopy(m1.elem(), &(m2[0][0]), m1.nrows()*m1.ncols()*sizeof(double));
#else
  int row, col;

  for (row = 0; row < m1.nrows(); row++) {
    for (col = 0; col < m1.ncols(); col++) {
      m2[row][col] = m1(row, col);
    }
  }
#endif
}

void matricesToNrcMatrix(const matrix &M11, const matrix &M12,
			 const matrix &M2, double **m2) {
  int row;
  const double *arr, *arr2;

  arr = M11.elem();
  arr2 = M12.elem();
  for (row = 0; row < M11.nrows(); row++) {
#if USE_BCOPY
    bcopy(arr, &(m2[row][0]), M11.ncols()*sizeof(double));
    bcopy(arr2, &(m2[row][M11.ncols()]), 
	  M12.ncols()*sizeof(double));
    arr += M11.ncols();
    arr2 += M12.ncols();
#else
    for (col = 0; col < M11.ncols(); col++) {
      m2[row][col] = M11(row, col);
    }
    for (col = 0; col < M12.ncols(); col++) {
      m2[row][col+M11.ncols()] = M12(row, col);
    }
#endif
  }

  arr = M2.elem();
  for (row = 0; row < M2.nrows(); row++) {
#if USE_BCOPY
    bcopy(arr, &(m2[row+M11.nrows()][0]), M2.ncols()*sizeof(double));
    arr += M2.ncols();
#else
    for (col = 0; col < M2.ncols(); col++) {
      m2[row+M11.nrows()][col] = m2(row, col);
    }
#endif
  }
}

void matricesToNrcMatrix(const matrix &M11, const matrix &M12,
			 const matrix &M2, double **m2, 
			 const int *unused) {
  int row, col;
  int r2, c2;

  r2 = 0;
  for (row = 0; row < M11.nrows(); row++) {
    if (unused && unused[row]) continue;

    c2 = 0;
    for (col = 0; col < M11.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2[r2][c2] = M11(row, col);
      c2++;
    }

    for (col = 0; col < M12.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2[r2][c2] = M12(row, col+M11.ncols());
      c2++;
    }
    r2++;
  }

  for (row = 0; row < M2.nrows(); row++) {
    if (unused && unused[row+M11.nrows()]) continue;

    c2 = 0;
    for (col = 0; col < M2.ncols(); col++) {
      if (unused && unused[col]) continue;
      m2[r2][c2] = M2(row, col);
      c2++;
    }
    r2++;
  }
}


void matrixToNrcMatrix(const matrix &m1, double **m2, 
		       const int *unusedRows,
		       const int *unusedCols) {
  int row, col;
  int r2, c2;

  r2 = 0;
  for (row = 0; row < m1.nrows(); row++) {
    if (unusedRows && unusedRows[row]) continue;

    c2 = 0;
    for (col = 0; col < m1.ncols(); col++) {
      if (unusedCols && unusedCols[col]) continue;
      m2[r2][c2] = m1(row, col);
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

int doSVD(const matrix &A, vector &x, const vector &b, int *rank, 
	  double *omega, matrix *nullSpace,
	  const int *unusedRows, const int *unusedCols) {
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
    matrixToNrcMatrix(A, st->A, unusedRows, unusedCols);
  } else {
    matrixToNrcMatrix(A, st->A);
  }

  if (!svdcmp(st->A, st->m2, st->n, st->W, st->V, st->rv)) {
    freeSVDMatrices(st);
    return -1;
  }

  nrcMatrixToMatrix(st->A, *st->u);
  nrcVectorToDiagMatrix(st->W, *st->w);
  nrcMatrixToMatrix(st->V, *st->v); 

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

  if (*rank != st->w->nrows()) {
    if (nullSpace) {
      nullSpace->resize(A.ncols(), st->w->nrows()-*rank);
      if (unusedCols) {
	for (i = 0; i < st->v->ncols(); i++) {
	  int row = 0;
	  if (st->w->elem(i, i) > small) continue;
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
	  if (st->w->elem(i, i) > small) continue;
	  // the corresponding column of v is a nullspace basis vector
	  for (j = 0; j < st->v->nrows(); j++) {
	    (*nullSpace)(j, k) = (*st->v)(j, i);
	  }
	  k++;
	}
      }
      if (k != st->w->nrows()-*rank) {
	logError("doSVD");
	logPrintf("k (%d) not equal to n-rank (%d)\n", 
		  k, st->w->nrows()-*rank);
      }
    }
    freeSVDMatrices(st);
    return 1;
  } else {
    freeSVDMatrices(st);
    return 0;
  }
}

int doSVD2(const matrix &A11, const matrix &A12, const matrix &A2,
	   vector &x, const vector &b1, const vector &b2,
	   const int *unused) {
  svdState *st;
  int i;
  int n = A2.ncols();
  int rank;
  double omega;
  

#if USE_CHECKS
  if (A11.ncols() + A12.ncols() !=
      A11.nrows() + A2.nrows() ||
      A11.nrows() != A12.nrows() ||
      A11.ncols() + A12.ncols() != A2.ncols()) {
    logError("doSVD2");
    logPrintf("bad matrix sizes: A11 = %dx%d, A12 = %dx%d, A2 = %dx%d\n",
	      A11.nrows(), A11.ncols(),
	      A12.nrows(), A12.ncols(),
	      A2.nrows(), A2.ncols());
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
    matricesToNrcMatrix(A11, A12, A2, st->A, unused);
  } else {
    matricesToNrcMatrix(A11, A12, A2, st->A);
#if 0
    PRINT_MATRIX(A11);
    PRINT_MATRIX(A12);
    PRINT_MATRIX(A2);
    printNrcMatrix(st->A, n, n);
#endif
  }

  if (!svdcmp(st->A, st->m2, st->n, st->W, st->V, st->rv)) {
    freeSVDMatrices(st);
    return -1;
  }

  nrcMatrixToMatrix(st->A, *st->u);
  nrcVectorToDiagMatrix(st->W, *st->w);
  nrcMatrixToMatrix(st->V, *st->v); 
  
  if (unused) {
    int j;

    // copy b into btemp if necessary
    if (unused) {
      j = 0;
      for (i = 0; i < b1.size(); i++) {
	if (unused[i]) continue;
	(*st->b)(j++) = b1(i);
      }
      for (i = 0; i < b2.size(); i++) {
	if (unused[i+b1.size()]) continue;
	(*st->b)(j++) = b2(i);
      }
    }

    solveSVD(*st->b, *st->u, *st->w, *st->v, *st->wt, rank, omega, *st->x);

    if (unused) {
      // copy xtemp into x if necessary
      j = 0;
      for (i = 0; i < x.size(); i++) {
	if (unused[i]) {
	  x(i) = 0;
	} else {
	  x(i) = (*st->x)(j++);
	}
      }
    }
  } else {
    // copy b1, b2 into b
    bcopy(&b1(0), &((*st->b)(0)), b1.size()*sizeof(double));
    bcopy(&b2(0), &((*st->b)(b1.size())), b2.size()*sizeof(double));

    solveSVD(*st->b, *st->u, *st->w, *st->v, *st->wt, rank, omega, *st->x);

    // copy result into x1, x2
    bcopy(&((*st->x)(0)), &x(0), x.size()*sizeof(double));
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
    matrixToNrcMatrix(A, st->A, unusedRows, unusedCols);
  } else {
    matrixToNrcMatrix(A, st->A);
  }

  if (nullspaceVerboseLevel >= SO_DEBUG) {
    logPrintf("A:\n");
    printNrcMatrix(st->A, st->m2, st->n);
  }

  if (!svdcmp(st->A, st->m2, st->n, st->W, st->V, st->rv)) {
    freeSVDMatrices(st);
    logError("findNullspace");
    logPrintf("svdcmp failed.\n");
    return 0;
  }
    
  nrcMatrixToMatrix(st->A, *st->u); 
  nrcVectorToDiagMatrix(st->W, *st->w);
  nrcMatrixToMatrix(st->V, *st->v); // was m x n

  int rank = 0;
  for (i = 0; i < st->n; i++) {
    if (st->w->elem(i, i) > small) {
      rank++;
    }
  }

  int k = 0;
  if (rank != st->w->nrows()) {
    NS.resize(A.ncols(), st->w->nrows()-rank);
    if (unusedCols) {
      for (i = 0; i < st->v->ncols(); i++) {
	if (st->w->elem(i, i) > small) continue;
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
	if (st->w->elem(i, i) > small) continue;
	// ith column of v is a nullspace basis vector
	for (j = 0; j < st->v->nrows(); j++) {
	  NS(j, k) = (*st->v)(j, i);
	}
	k++;
      }
    }
    retval = 1;
    if (k != st->w->nrows()-rank) {
      logError("findNullspace");
      logPrintf("k (%d) not equal to n-rank (%d)\n", k, st->w->nrows()-rank);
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
  matrixToNrcMatrix(A, st->A);

  if (!svdcmp(st->A, st->m, st->n, st->W, st->V, st->rv)) {
    freeSVDMatrices(st);
    return 0;
  }

  nrcMatrixToMatrix(st->A, *st->u);
  nrcVectorToDiagMatrix(st->W, *st->w);
  nrcMatrixToMatrix(st->V, *st->v); 
    
  for (int i = 0; i < st->n; i++) {
    if ((*st->w)(i, i) > small) {
      (*st->w)(i, i) = 1.0/(*st->w)(i,i);
    }
    else (*st->w)(i, i) = 0.0;
  }

  if (inv.nrows() != st->v->nrows() || inv.ncols() != st->u->nrows()) {
    inv.resize(st->v->nrows(), st->u->nrows());
  }

  //matrix utranspose = ~(*st->u);
  //inv = (*st->v)*(*st->w)*utranspose;

  *st->w = (*st->u)*(*st->w);
  inv = (*st->v)*(*st->w);

  freeSVDMatrices(st);

  return 1;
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

  if (!ludcmp(st->A, st->n, st->idx, &st->d, st->vv)) {
    logError("doLUD");
    logPrintf("matrix was not invertible.\n");
    freeLUDMatrices(st);
    logPrintf("using SVD instead\n");
    if (doSVD(A, x, b, NULL, NULL, NULL, unused, unused) == -1) return 0;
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


