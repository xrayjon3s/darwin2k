#ifndef INCsvd_lapack_h
#define INCsvd_lapack_h

#ifdef D2K_INTERNAL
# include <matrix.h>
#else
# include <darwin2k/matrix.h>
#endif

int svd_sgesvd(matrix &U, vector &d, matrix &VT, const matrix &A);

#endif /* INCsvd_lapack_h */

