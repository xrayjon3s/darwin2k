#include <cfgLocal.h>       
#pragma hdrstop
#include <constraint.h>

#include <dsolve.h>
#include "o8para.h"
#undef DONLP2_FD_GRADIENTS

void donlp2(void);
void ef(DOUBLE [], DOUBLE *);
void egradf(DOUBLE[], DOUBLE *);
void eh(INTEGER, DOUBLE [], DOUBLE *);
void egradh(INTEGER, DOUBLE [], DOUBLE []);
void eg(INTEGER, DOUBLE [], DOUBLE *);
void egradg(INTEGER, DOUBLE [], DOUBLE []);
void setup0(void);
void solchk(void);


//////////////////////////////////////////////////////////////////////
//
// static and global variables
//
//////////////////////////////////////////////////////////////////////
static donlpSolver *ds;





//////////////////////////////////////////////////////////////////////
//
// Functions
//
//////////////////////////////////////////////////////////////////////
int computeConstraintsDonlp2(donlpSolver *dlps) {
  ds = dlps;
}

//////////////////////////////////////////////////////////////////////
//
// void setup(void) - some setup stuff for DONLP2 
//
//////////////////////////////////////////////////////////////////////
void setup(void) {
#define X extern
#include "o8comm.h"
#undef X
  silent = FALSE;
}

//////////////////////////////////////////////////////////////////////
//
// void setup0(void) - perform local initialization for DONLP2 use
//
//////////////////////////////////////////////////////////////////////
void setup0(void) {

#define X extern
#include "o8comm.h"
#ifdef DONLP2_FD_GRADIENTS
#include "of8int.h"
#endif
#undef X
  
  static INTEGER i;
  n = ds->n;   // number of variables
  nh = ds->ne; // number of equality constraints
  ng = ds->ni; // number of inequality constraints

  tau0 = 0.1;
  del0 = 0.1;

  nreset = 2*n;
  strcpy(name, "dsolve");

  analyt = TRUE;

  epsdif = 1e-8;

  //FIX THESE
  for (i = 0; i < nh+ng; i++) {
    gunit[1][i] = -1;
    gunit[2][i] = 0;
    gunit[3][i] = 0;
  }
}

void solchk(void) {
#define X extern
#include "o8comm.h"
#undef X
  //#include "o8cons.h"

  int i;

  bcopy(x+1, ds->f.elem(), n*sizeof(double));
}

//////////////////////////////////////////////////////////////////////
//
// void ef(DOUBLE x_off_by_one[], DOUBLE *fx) 
//   compute F(x_off_by_one) and store in fx.  Note that the elements
//   in x_off_by_one start at 1, not 0 
//
//////////////////////////////////////////////////////////////////////
void ef(DOUBLE x_off_by_one[], DOUBLE *fx) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
  vector a = ds->A*x + ds->b;
  *fx = 0.5*a*a;
}

//////////////////////////////////////////////////////////////////////
//
// void egradf(DOUBLE x_off_by_one[], DOUBLE gradf_off_by_one[]) 
//   compute the gradient of F at F(x_off_by_one) and store in 
//   gradf_off_by_one. Note that the elements in x_off_by_one start 
//   at 1, not 0 
//
//////////////////////////////////////////////////////////////////////
void egradf(DOUBLE x_off_by_one[], DOUBLE gradf_off_by_one[]) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
}


//////////////////////////////////////////////////////////////////////
//
// void eh(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *hxi) 
//   compute the ith element of h(x_off_by_one) and store in hxi.  
//   Note that i starts at 1, not 0.
//   Note that the elements in x_off_by_one start at 1, not 0. 
//
//////////////////////////////////////////////////////////////////////
void eh(INTEGER i, DOUBLE *x_off_by_one, DOUBLE *hxi) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
}

//////////////////////////////////////////////////////////////////////
//
// void egradh(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *gradhi_off_by_one) 
//   compute the gradient for the ith element of h(x_off_by_one) 
//   and store in hxi.  
//
//   Note that i starts at 1, not 0, as do the elements of x_off_by_one
//   and gradhi_off_by_one
//
//////////////////////////////////////////////////////////////////////
void egradh(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *gradhi_off_by_one) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
}

//////////////////////////////////////////////////////////////////////
//
// void eg(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *gxi) 
//   compute the ith element of g(x_off_by_one) and store in gxi.  
//   Note that i starts at 1, not 0.
//   Note that the elements in x_off_by_one start at 1, not 0. 
//
//////////////////////////////////////////////////////////////////////
void eg(INTEGER i, DOUBLE *x_off_by_one, DOUBLE *gxi) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
}

//////////////////////////////////////////////////////////////////////
//
// void egradg(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *gradgi_off_by_one) 
//   compute the gradient for the ith element of g(x_off_by_one) 
//   and store in hxi.  
//
//   Note that i starts at 1, not 0, as do the elements of x_off_by_one
//   and gradgi_off_by_one
//
//////////////////////////////////////////////////////////////////////
void egradg(INTEGER i, DOUBLE x_off_by_one[], DOUBLE *gradgi_off_by_one) {
#define X extern
#include "o8fuco.h"
#undef X
  vector x(ds->n, x_off_by_one+1);
}

void eval_extern(INTEGER mode) {
  // empty, but must be defined for DONLP2
  return;
}

