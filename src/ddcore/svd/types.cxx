#define D2K_INTERNAL
#include <systemIncs.h>
#include "svd-core.h" 

void nrerror(char *error_text) {
  /* This added to cause a core dump so I can see what went wrong -CJP.*/
  /*int *ptr = NULL;*/
  
  fprintf(stderr, "Numerical Recipes run-time error...\n");
  fprintf(stderr, "%s\n",error_text);
  fprintf(stderr, "...now exiting to system...\n");
  /*  *ptr = 5;*/
}

double *dvector(int nl, int nh) {
  double *v;
  int n = nh-nl+1;
  
  v= new double[n];
  bzero(v, n*sizeof(double));
  if (!v) nrerror("allocation failure in dvector()");
  return v-nl;
}

void clear_dmatrix(double **m, int nrl, int nrh, int ncl, int nch) {
  bzero(&(m[nrl][ncl]), (nrh-nrl+1)*(nch-ncl+1)*sizeof(double));
}

double **dmatrix(int nrl, int nrh, int ncl, int nch) {
  int i;
  double **m, *arr;
  int nrows = nrh-nrl+1;
  int rowsize = nch-ncl+1;
  
  m = new double *[nrows];
  if (!m) nrerror("allocation failure 1 in dmatrix()");

  arr = new double[nrows*rowsize];
  bzero(arr, nrows*rowsize*sizeof(double));
  
  for(i = 0; i < nrows; i++) {
    m[i] = arr - ncl;
    arr += rowsize;
  }

  m -= nrl;

  return m;
}


void free_dvector(double *v, int nl, int nh) {
  v += nl; 
  delete [] v;
}

void free_dmatrix(double **m, int nrl, int nrh, int ncl, int nch) {
  int i;
  delete [] &(m[nrl][ncl]);

  m += nrl;

  delete [] m;
}
