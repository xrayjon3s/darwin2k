
///////////////////////////////////////////////////////////////////////////
//
// Copyright (C) 1993 David E. Steward & Zbigniew Leyk, all rights reserved.
//
//			     Meschach Library
// 
// This Meschach Library is provided "as is" without any express 
// or implied warranty of any kind with respect to this software. 
// In particular the authors shall not be liable for any direct, 
// indirect, special, incidental or consequential damages arising 
// in any way from use of the software.
// 
// Everyone is granted permission to copy, modify and redistribute this
// Meschach Library, provided:
//  1.  All copies contain this copyright notice.
//  2.  All modified copies shall carry a notice stating who
//      made the last modification and the date of such modification.
//  3.  No charge is made for this software or works derived from it.  
//      This clause shall not be construed as constraining other software
//      distributed on the same medium as this software, nor is a
//      distribution fee considered a charge.
//
//
//  Modified by Chris Leger for use w/ Darwin2K, 23 October 2000
//
////////////////////////////////////////////////////////////////////////////


/*
	File containing routines for computing the SVD of matrices
*/

#include <systemIncs.h>
#include <mathClasses.h>

#ifdef DBL_EPSILON
#define MACHEPS DBL_EPSILON
#else
#define MACHEPS 2.22045e-16
#endif

static char rcsid[] = "$Id: mes-svd.cxx,v 1.1 2000/10/24 00:58:18 xrayjones Exp $";


inline int imin(int d1, int d2) {
  if (d1 < d2) return d1;
  return d2;
}

#define	sgn(x)	((x) >= 0 ? 1 : -1)
#define	MAX_STACK	100

/* __ip__ -- inner product */
static double  __ip__(double *dp1, double *dp2, int len) {
    register int        len4;
    register double       sum1, sum2, sum3;
    register int        i;
    register double     sum;

    sum = 0.0;
    sum1 = sum2 = sum3 = 0.0;
    
    len4 = len / 4;
    len  = len % 4;
    
    for ( i = 0; i < len4; i++ )
    {
        sum  += dp1[4*i]*dp2[4*i];
        sum1 += dp1[4*i+1]*dp2[4*i+1];
        sum2 += dp1[4*i+2]*dp2[4*i+2];
        sum3 += dp1[4*i+3]*dp2[4*i+3];
    }
    sum  += sum1 + sum2 + sum3;
    dp1 += 4*len4;      dp2 += 4*len4;
    
    for ( i = 0; i < len; i++ )
        sum  += dp1[i]*dp2[i];
    
    return sum;
}

static void givens(double x, double y, double *c, double *s) {
  double	norm;

  norm = sqrt(x*x+y*y);
  if ( norm == 0.0 ) {
    *c = 1.0;	
    *s = 0.0;	
  } else {
    /* identity */
    *c = x/norm;
    *s = y/norm;	
  }
}


/* rot_rows -- premultiply mat by givens rotation described by c,s */
int rot_rows(matrix &mat, int i, int k, double c, double s, matrix &out) {
  int j;
  double temp;

  if ( i >= mat.nrows() || k >= mat.nrows() ) {
    logError("rot_rows");
    logPrintf("bad i, k\n");
    return 0;
  }
  
  out = mat;

  for ( j=0; j < mat.ncols(); j++ ) {
    /* temp = c*out(i,j) + s*out(k,j); */
    temp = c*out(i, j) + s*out(k, j);
    /* out(k,j) = -s*out(i,j) + c*out(k,j); */
    out(k,j) =  -s*out(i, j) + c*out(k, j);
    /* out(i,j) = temp; */
    out(i,j) = temp;
  }
  return 1;
}



/* hhvec -- calulates Householder vector to eliminate all entries after the
	i0 entry of the vector vec. It is returned as out. May be in-situ */
void hhvec(vector &vec, int i0, double *beta, vector &out, double *newval) {
  int i;
  double norm;

  bcopy(vec.elem(), out.elem(), i0*sizeof(double));
  norm = 0;
  for (i = 0; i < i0; i++) {
    norm += out(i)*out(i);
  }
  norm = sqrt(norm);

  if ( norm <= 0.0 ) {
    *beta = 0.0;
    return;
  }
  *beta = 1.0/(norm * (norm+fabs(out(i0))));
  if ( out(i0) > 0.0 ) {
    *newval = -norm;
  } else {
    *newval = norm;
  }
  out(i0) -= *newval;
}

void __mltadd__(double *dp1, double *dp2, double s, int len) {
  register int        i;
  register int        len4;
    
  len4 = len / 4;
  len  = len % 4;
  for ( i = 0; i < len4; i++ ) {
    dp1[4*i]   += s*dp2[4*i];
    dp1[4*i+1] += s*dp2[4*i+1];
    dp1[4*i+2] += s*dp2[4*i+2];
    dp1[4*i+3] += s*dp2[4*i+3];
  }
  dp1 += 4*len4;      
  dp2 += 4*len4;
    
  for ( i = 0; i < len; i++ ) {
    dp1[i] += s*dp2[i];
  }
}

/* hhtrvec -- apply Householder transformation to vector -- may be in-situ */
int hhtrvec(vector &hh, double beta, int i0, vector &in, vector &out) {
  double	scale;

  if ( in.size() != hh.size() ) {
    logError("hhtrvec");
    logPrintf("bad sizes for in, hh: %d %d\n", in.size(), hh.size());
    return 0;
  }
  if ( i0 > in.size() ) {
    logError("hhtrvec");
    logPrintf("i0 > in.size(): %d %d\n", i0, in.size());
    return 0;
  }

  // was: scale = beta*_in_prod(hh,in,i0);
  scale = 0;
  for (int i = 0; i < i0; i++) {
    scale += hh.elem(i)*in.elem(i);
  }
  scale *= beta;

  out = in;
  __mltadd__(&(out(i0)),&(hh(i0)),-scale,(int)(in.size()-i0));

  return 1;
}

/* hhtrrows -- transform a matrix by a Householder vector by rows
	starting at row i0 from column j0 -- in-situ */
int hhtrrows(matrix &M, int i0, int j0, vector &hh, double beta) {
  double	ip, scale;
  int	i /*, j */;

  if ( M.ncols() != hh.size() ) {
    logError("hhtrrows");
    logPrintf("mismatched M, hh size: %d %d\n", M.ncols(), hh.size());
    return 0;
  }
  if ( i0 > M.nrows() || j0 > M.ncols() ) {
    logError("hhtrrows");
    logPrintf("bad i0 and/or j0 %d %d\n", i0, j0);
    return 0;
  }

  if ( beta == 0.0 ) return 1;

  /* for each row ... */
  for ( i = i0; i < M.nrows(); i++ ) {     /* compute inner product */
    ip = __ip__(&(M(i,j0)),&(hh(j0)),(int)(M.ncols()-j0));
    scale = beta*ip;
    if ( scale == 0.0 ) continue;

    /* do operation */
    __mltadd__(&(M(i,j0)),&(hh(j0)),-scale,
	       (int)(M.ncols()-j0));
  }

  return 1;
}


/* hhtrcols -- transform a matrix by a Householder vector by columns
	starting at row i0 from column j0 -- in-situ */
int hhtrcols(matrix &M, int i0, int j0, vector &hh, double beta) {
  /* double	ip, scale; */
  int	i /*, k */;
  vector w(M.ncols());

  if ( M.nrows() != hh.size() ) {
    logError("hhtrcols");
    logPrintf("bad size for M, hh: %d %d\n", M.nrows(), hh.size());
    return 0;
  }
  if ( i0 > M.nrows() || j0 > M.ncols() ) {
    logError("hhtrcols");
    logPrintf("bad i0 or j0: %d %d\n", i0, j0);
    return 0;
  }

  if ( beta == 0.0 )	return 1;

  w = 0;
  for ( i = i0; i < M.nrows(); i++ )
    if ( hh(i) != 0.0 )
      __mltadd__(&(w(j0)),&(M(i,j0)),hh(i),
		 (int)(M.ncols()-j0));
  for ( i = i0; i < M.nrows(); i++ )
    if ( hh(i) != 0.0 )
      __mltadd__(&(M(i,j0)),&(w(j0)),-beta*hh(i),
		 (int)(M.ncols()-j0));
  return 1;
}


/* fixsvd -- fix minor details about SVD
	-- make singular values non-negative
	-- sort singular values in decreasing order
	-- variables as for bisvd()
	-- no argument checking */
static int fixsvd(vector &d, matrix &U, matrix &V) {
  int		i, j, k, l, r, stack[MAX_STACK], sp;
  double	tmp, v;

  /* make singular values non-negative */
  for ( i = 0; i < d.size(); i++ ) {
    if ( d(i) < 0.0 ) {
      d(i) = - d(i);
      for ( j = 0; j < U.nrows(); j++ ) {
	U(i, j) = - U(i, j);
      }
    }
  }
  
  /* sort singular values */
  /* nonrecursive implementation of quicksort due to R.Sedgewick,
     "Algorithms in C", p. 122 (1990) */
  sp = -1;
  l = 0;	r = d.size() - 1;
  for ( ; ; ) {
    while ( r > l ) {
      /* i = partition(d->ve,l,r) */
      v = d(r);
	  
      i = l - 1;
      j = r;
      for ( ; ; ) {
	/* inequalities are "backwards" for **decreasing** order */
	while ( d(++i) > v );
	while ( d(--j) < v );
	if ( i >= j ) break;
	/* swap entries in d->ve */
	tmp = d(i);	  
	d(i) = d(j);	
	d(j) = tmp;

	/* swap rows of U & V as well */
	for ( k = 0; k < U.ncols(); k++ ) {
	  tmp = U(i, k);
	  U(i, k) = U(j, k);
	  U(j, k) = tmp;
	}
	for ( k = 0; k < V.ncols(); k++ ) {
	  tmp = V(i, k);
	  V(i, k) = V(j, k);
	  V(j, k) = tmp;
	}
      }
      tmp = d(i);    d(i) = d(r);    d(r) = tmp;
      for ( k = 0; k < U.ncols(); k++ ) {
	tmp = U(i, k);
	U(i, k) = U(r, k);
	U(r, k) = tmp;
      }
      for ( k = 0; k < V.ncols(); k++ ) {
	tmp = V(i, k);
	V(i, k) = V(r, k);
	V(r, k) = tmp;
      }
      /* end i = partition(...) */
      if ( i - l > r - i ) {
		stack[++sp] = l;    stack[++sp] = i-1;	l = i+1;    
      } else {
	stack[++sp] = i+1;  stack[++sp] = r;	r = i-1;    
      }
    }
    if ( sp < 0 ) break;
    r = stack[sp--];	l = stack[sp--];
  }
}


/* bisvd -- svd of a bidiagonal m x n matrix represented by d (diagonal) and
			f (super-diagonals)
	-- returns with d set to the singular values, f zeroed
	-- if U, V non-NULL, the orthogonal operations are accumulated
		in U, V; if U, V == I on entry, then SVD == U^T.A.V
		where A is initial matrix
	-- returns d on exit */
int bisvd(vector &d, vector &f, matrix &U, matrix &V) {
  int	i, j, n;
  int	i_min, i_max, split;
  double	c, s, shift, size, z;
  double	d_tmp, diff, t11, t12, t22, *d_ve, *f_ve;
  
  if ( d.size() != f.size() + 1 ) {
    logError("bisvd");
    logPrintf("bad size for d, f: %d & %d\n", d.size(), f.size());
    return 0;
  }

  n = d.size();
  if ( U.ncols() < n || V.nrows() < n) {
    logError("bisvd");	
    logPrintf("U and/or V are badly sized.\n");
    return 0;
  }
  if ( U.nrows() != U.ncols() || V.nrows() != V.ncols() ) {
    logError("bisvd");
    logPrintf("U and/or V aren't square\n");
    return 0;
  }


  if ( n == 1 ) return 1;
  d_ve = d.elem();	
  f_ve = f.elem();

  // was: size = v_norm_inf(d) + v_norm_inf(f);
  size = -1;
  for (i = 0; i < d.size(); i++) {
    if (fabs(d(i)) > size) size = fabs(d(i));
  }
  for (i = 0; i < d.size(); i++) {
    if (fabs(f(i)) > size) size = fabs(f(i));
  }

  i_min = 0;
  while ( i_min < n ) {            /* outer while loop */
    
    /* find i_max to suit;
       submatrix i_min..i_max should be irreducible */
    i_max = n - 1;
    for ( i = i_min; i < n - 1; i++ ) {
      if ( d_ve[i] == 0.0 || f_ve[i] == 0.0 ) { 
	i_max = i;
	if ( f_ve[i] != 0.0 ) {
	  /* have to ``chase'' f[i] element out of matrix */
	  z = f_ve[i];	f_ve[i] = 0.0;
	  for ( j = i; j < n-1 && z != 0.0; j++ ) {
	    givens(d_ve[j+1],z, &c, &s);
	    s = -s;
	    d_ve[j+1] =  c*d_ve[j+1] - s*z;
	    if ( j+1 < n-1 ) {
	      z         = s*f_ve[j+1];
	      f_ve[j+1] = c*f_ve[j+1];
	    }
	    rot_rows(U,i,j+1,c,s,U);
	  }
	}
	break;
      }
    }
    if ( i_max <= i_min ) {
      i_min = i_max + 1;
      continue;
    }
    /* printf("bisvd: i_min = %d, i_max = %d\n",i_min,i_max); */

    split = 0;
    while ( ! split ) {
      /* compute shift */
      t11 = d_ve[i_max-1]*d_ve[i_max-1] +
	(i_max > i_min+1 ? f_ve[i_max-2]*f_ve[i_max-2] : 0.0);
      t12 = d_ve[i_max-1]*f_ve[i_max-1];
      t22 = d_ve[i_max]*d_ve[i_max] + f_ve[i_max-1]*f_ve[i_max-1];
      /* use e-val of [[t11,t12],[t12,t22]] matrix
	 closest to t22 */
      diff = (t11-t22)/2;
      shift = t22 - t12*t12/(diff +
			     sgn(diff)*sqrt(diff*diff+t12*t12));
	
      /* initial Givens' rotation */
      givens(d_ve[i_min]*d_ve[i_min]-shift,
	     d_ve[i_min]*f_ve[i_min], &c, &s);
	
      /* do initial Givens' rotations */
      d_tmp         = c*d_ve[i_min] + s*f_ve[i_min];
      f_ve[i_min]   = c*f_ve[i_min] - s*d_ve[i_min];
      d_ve[i_min]   = d_tmp;
      z             = s*d_ve[i_min+1];
      d_ve[i_min+1] = c*d_ve[i_min+1];
      rot_rows(V,i_min,i_min+1,c,s,V);
      /* 2nd Givens' rotation */
      givens(d_ve[i_min],z, &c, &s);
      d_ve[i_min]   = c*d_ve[i_min] + s*z;
      d_tmp         = c*d_ve[i_min+1] - s*f_ve[i_min];
      f_ve[i_min]   = s*d_ve[i_min+1] + c*f_ve[i_min];
      d_ve[i_min+1] = d_tmp;
      if ( i_min+1 < i_max ) {
	z             = s*f_ve[i_min+1];
	f_ve[i_min+1] = c*f_ve[i_min+1];
      }
      rot_rows(U,i_min,i_min+1,c,s,U);
      for ( i = i_min+1; i < i_max; i++ ) {
	/* get Givens' rotation for zeroing z */
	givens(f_ve[i-1],z, &c, &s);
	f_ve[i-1] = c*f_ve[i-1] + s*z;
	d_tmp     = c*d_ve[i] + s*f_ve[i];
	f_ve[i]   = c*f_ve[i] - s*d_ve[i];
	d_ve[i]   = d_tmp;
	z         = s*d_ve[i+1];
	d_ve[i+1] = c*d_ve[i+1];
	rot_rows(V,i,i+1,c,s,V);
	/* get 2nd Givens' rotation */
	givens(d_ve[i],z, &c, &s);
	d_ve[i]   = c*d_ve[i] + s*z;
	d_tmp     = c*d_ve[i+1] - s*f_ve[i];
	f_ve[i]   = c*f_ve[i] + s*d_ve[i+1];
	d_ve[i+1] = d_tmp;
	if ( i+1 < i_max ) {
	  z         = s*f_ve[i+1];
	  f_ve[i+1] = c*f_ve[i+1];
	}
	rot_rows(U,i,i+1,c,s,U);
      }
      /*  should matrix be split? */
      for ( i = i_min; i < i_max; i++ )
	if ( fabs(f_ve[i]) <
	     MACHEPS*(fabs(d_ve[i])+fabs(d_ve[i+1])) ) {
	  split = 1;
	  f_ve[i] = 0.0;
	} else if ( fabs(d_ve[i]) < MACHEPS*size ) {
	  split = 1;
	  d_ve[i] = 0.0;
	}
      /* printf("bisvd: d =\n");	v_output(d); */
      /* printf("bisvd: f = \n");	v_output(f); */
    }
  }
  if (!fixsvd(d,U,V)) return 0;
  
  return 1;
}

/* bifactor -- perform preliminary factorisation for bisvd
	-- updates U and/or V, which ever is not NULL */
int bifactor(matrix &A, matrix &U, matrix &V) {
  int	k;
  double	beta;
  vector tmp1(A.nrows());
  vector tmp2(A.ncols());
  
  if ( A.nrows() >= A.ncols() ) {
    for ( k = 0; k < A.ncols(); k++ ) {
      A.getCol(k, tmp1);
      hhvec(tmp1,k,&beta,tmp1,&(A(k, k)));
      hhtrcols(A,k,k+1,tmp1,beta);
      hhtrcols(U,k,0,tmp1,beta);
      if ( k+1 >= A.ncols() ) {
	continue;
      }
      A.getRow(k,tmp2);
      hhvec(tmp2,k+1,&beta,tmp2,&(A(k, k+1)));
      hhtrrows(A,k+1,k+1,tmp2,beta);
      hhtrcols(V,k+1,0,tmp2,beta);
    }
  } else {
    for ( k = 0; k < A.nrows(); k++ ) {
      A.getRow(k,tmp2);
      hhvec(tmp2,k,&beta,tmp2,&(A(k, k)));
      hhtrrows(A,k+1,k,tmp2,beta);
      hhtrcols(V,k,0,tmp2,beta);
      if ( k+1 >= A.nrows() ) {
	continue;
      }
      A.getCol(k, tmp1);
      hhvec(tmp1,k+1,&beta,tmp1,&(A(k+1, k)));
      hhtrcols(A,k+1,k+1,tmp1,beta);
	hhtrcols(U,k+1,0,tmp1,beta);
    }
  }
  return 1;
}

/* svd -- returns vector of singular values in d
	-- also updates U and/or V, if one or the other is non-NULL
	-- destroys A */
int SVDecomp2(matrix &A, matrix &U, matrix &V, vector &d) {
  int	i, limit;
  vector f;
  
  if ( ( U.nrows() != U.ncols() ) || 
       ( V.nrows() != V.ncols() ) ) {
    logError("SVDecomp2");
    logPrintf("U and V must be square\n");
    return 0;
  }

  if ( U.nrows() != A.nrows() || V.nrows() != A.ncols() ) {
    logError("SVDecomp2");
    logPrintf("bad sizes for U & V relative to A\n");
    return 0;
  }

  matrix A_tmp(A);
  U.makeIdentity();
  V.makeIdentity();

  limit = imin(A_tmp.nrows(), A_tmp.ncols());
  d.resize(limit);
  f.resize(limit-1);

  bifactor(A_tmp,U,V);
  if ( A_tmp.nrows() >= A_tmp.ncols() ) {
    for ( i = 0; i < limit; i++ ) {
      d(i) = A_tmp(i, i);
      if ( i+1 < limit ) {
	f(i) = A_tmp(i, i+1);
      }
    }
  } else {
    for ( i = 0; i < limit; i++ ) {
      d(i) = A_tmp(i, i);
      if ( i+1 < limit ) {
	f(i) = A_tmp(i+1, i);
      }
    }
  }
  
  if ( A_tmp.nrows() >= A_tmp.ncols() ) {
    if (!bisvd(d,f,U,V)) {
      logError("svd");
      logPrintf("  bisvd failed.\n");
      return 0;
    }
  } else {
    if (!bisvd(d,f,V,U)) {
      logError("SVDecomp2");
      logPrintf("  bisvd failed.\n");
      return 0;
    }
  }  
  return 1;
}

