#if HAVE_LAPACK
#define D2K_INTERNAL
#include <systemIncs.h>
#include <mathClasses.h>

#include "svd-lapack.h"

/* Computes the singular value decomposition (SVD) of a real M-by-N
 * matrix A, optionally computing the left and/or right singular vectors.
 * The SVD is written
 *
 *  A = U * d * transpose(V)
 *
 * where SIGMA is an M-by-N matrix which is zero except for its min(m,n)
 * diagonal elements, U is an M-by-M orthogonal matrix, and V is an N-by-N
 * orthogonal matrix.  The diagonal elements of SIGMA are the singular
 * values of A; they are real and non-negative, and are returned in
 * descending order.  The first min(m,n) columns of U and V are the left
 * and right singular vectors of A.
 *
 * Note that the routine returns V**T, not V, and d (a diagnal matrix) is
 *  actually returned as a vector.
 */

extern "C" {
extern void F77_FUNC(dgesvd,DGESVD) (char*, char*, int*, int*, double*,
				     int*, double*,
				     double*, int*, double*, int*,
				     double*, int*, int*);
}

int
svd_sgesvd(matrix &U, vector &d, matrix &VT, const matrix &A)
{
  int  m, n, info;
  matrix useA = A;

  m = A.nrows(); /* also lda, ldu */
  n = A.ncols(); /* also ldvt */

  d.resize(m);
  U.resize(m,m);
  VT.resize(n,n);

  {
    int min_ind = (m > n ? n : m);
    int max_ind = (m > n ? m : n);
    int lwork_a = (3*min_ind + max_ind);
    int lwork;
    double *work;
    
    lwork = 5*min_ind - 4;
    
    if ( lwork_a > lwork ) { lwork = lwork_a; }
    lwork *= 2;

    work = (double*) malloc (sizeof(double) * lwork);

    {
      char chA = 'A';
      F77_FUNC(dgesvd,DGESVD) (&chA, &chA, &m, &n, useA.elem(), &m, d.elem(),
			       U.elem(), &m, VT.elem(), &n, work, &lwork, &info);
    }
    free (work);
  }
  if ( info < 0 ) {
    logError ("svd_sgesvd");
    logPrintf ("argument number %d has illegal value", -info);
    return 0;
  } else if ( info > 0 ) {
    logError ("svd_sgesvd");
    logPrintf ("%d superdiagnoals did not converge to zero", info);
    return 0;
  }
  return 1;
}
#endif
