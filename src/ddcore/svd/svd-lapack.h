#ifndef INCsvd-lapack_h
#define INCsvd-lapack_h

#ifdef D2K_INTERNAL
# include <matrix.h>
#else
# include <darwin2k/matrix.h>
#endif

int svd_sgesvd(matrix &U, vector &d, matrix &VT, const matrix &A);

#endif /* INCsvd-lapack_h */
