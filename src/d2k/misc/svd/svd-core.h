#ifndef INCsvdcmp_h
#define INCsvdcmp_h

double *dvector(int nl, int nh);
double **dmatrix(int nrl, int nrh, int ncl, int nch);
void free_dvector(double *v, int nl, int nh);
void free_dmatrix(double **m, int nrl, int nrh, int ncl,int nch);
void nrerror(char *);

void clear_dmatrix(double **m, int nrl, int nrh, int ncl, int nch);

int  svdcore(double **a, int m, int n, double *w, double **v, double *rv1);
int  svdnew(double **a, int m, int n, double *w, double **v, double *rv1);
void lubSolve(double **a, int n, int *indx, double b[]);
int ludNew(double **a, int n, int *indx, double *d, double *vv);
void lubksb(double **a, int n, int *indx, double b[]);
int ludcmp(double **a, int n, int *indx, double *d, double *vv);

#endif /* INCsvdcmp_h */
