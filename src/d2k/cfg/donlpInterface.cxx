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
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop
#include <constraint.h>

#include <dsolve.h>

extern "C" {
#define X extern
#include "o8para.h"
#include "o8comm.h"
//#include "o8fuco.h"
//#include "o8fint.h"
#undef X
};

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
static vector grad;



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
  silent = FALSE;
}

//////////////////////////////////////////////////////////////////////
//
// void setup0(void) - perform local initialization for DONLP2 use
//
//////////////////////////////////////////////////////////////////////
void setup0(void) {
  static INTEGER i;
  n = ds->nf;   // number of variables
  nh = ds->ne; // number of equality constraints
  ng = ds->ni; // number of inequality constraints

  tau0 = 1e-3 * (nh+ng);
  del0 = 0.1;

  analyt = TRUE;
  cold = TRUE;
  nreset = 2*n;

  strcpy(name, "dsolve");

  // copy initial guess
  bcopy(ds->dlpf.elem(), x+1, n*sizeof(double));

  for (i = 0; i < nh+ng+1; i++) {
    gunit[1][i] = -1;
    gunit[2][i] = 0;
    gunit[3][i] = 0;
  }

  gconst[0] = 0; // objective does not have constant gradient
  for (i = 0; i < ds->constraints.n; i++) {
    constraint *c = ds->getConstraint(i);
    int j;

    for (j = 0; j < c->ne(); j++) {
      gconst[c->eindex+j+1] = c->eqAffine(j);
    }
    for (j = 0; j < c->ni(); j++) {
      gconst[nh+c->iindex+j+1] = c->ineqAffine(j);
    }
  }
  grad.resize(n);
}

void solchk(void) {
  ds->updateState(x+1);
}

//////////////////////////////////////////////////////////////////////
//
// void ef(DOUBLE x_off_by_one[], DOUBLE *fx) 
//   compute F(x_off_by_one) and store in fx.  Note that the elements
//   in x_off_by_one start at 1, not 0 
//
//////////////////////////////////////////////////////////////////////
void ef(DOUBLE x_off_by_one[], DOUBLE *fx) {
  if (ds->needsStateUpdate()) ds->updateState(x_off_by_one+1);
  *fx = 0.5*ds->a*ds->a;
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
  if (ds->needsStateUpdate()) {
    ds->updateState(x_off_by_one+1);
    grad = ds->a * ds->Ad;
  }
  bcopy(grad.elem(), gradf_off_by_one+1, ds->nf*sizeof(double));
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
  if (ds->needsStateUpdate()) ds->updateState(x_off_by_one+1);
  i--;
  constraint *c = ds->constraintFromHIndex[i];

  *hxi = c->computeEqVal(ds->a, ds->f, i-c->eindex);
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
  if (ds->needsStateUpdate()) ds->updateState(x_off_by_one+1);
  i--;

  constraint *c = ds->constraintFromHIndex[i];

  c->computeEqGrad(ds->a, ds->f, ds->Ad, i-c->eindex, gradhi_off_by_one+1);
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
  if (ds->needsStateUpdate()) ds->updateState(x_off_by_one+1);
  i--;
  constraint *c = ds->constraintFromGIndex[i];

  *gxi = c->computeEqVal(ds->a, ds->f, i-c->eindex);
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
  if (ds->needsStateUpdate()) ds->updateState(x_off_by_one+1);
  i--;

  constraint *c = ds->constraintFromGIndex[i];

  c->computeIneqGrad(ds->a, ds->f, ds->Ad, i-c->iindex, gradgi_off_by_one+1);
}

void eval_extern(INTEGER mode) {
  // empty, but must be defined for DONLP2
  logError("eval_extern");
  logPrintf("hot dabbit! don't call this function!\n");
  return;
}

