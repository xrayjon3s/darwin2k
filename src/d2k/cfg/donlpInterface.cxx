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
// CVS ID:
//   $Id: donlpInterface.cxx,v 1.10 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: donlpInterface.cxx,v $
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <cfgLocal.h>       
#pragma hdrstop
#include <dynoConstraint.h>

#include <dsolve.h>

#define X extern
#include "o8para.h"
#include "o8comm.h"
//#include "o8fuco.h"
//#include "o8fint.h"
#undef X

void donlp2(void);
void ef(DOUBLE [], DOUBLE *);
void egradfARGH(DOUBLE[], DOUBLE []);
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
// void setup(void) - some setup stuff for DONLP2 
//
//////////////////////////////////////////////////////////////////////
void setup(void) {
  silent = FALSE;
  if (dsolveVerboseLevel >= SO_DEBUG) {
    logPrintf("in setup()\n");
  }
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
  del0 = 0.01;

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
  if (dsolveVerboseLevel >= SO_DEBUG) {
    logPrintf("in setup0()\n");
  }
}

void solchk(void) {
  ds->updateState(x+1);
  if (dsolveVerboseLevel >= SO_DEBUG) {
    logPrintf("in solchk()\n");
  }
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
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("f(x): %g\n", *fx);
  }
}

//////////////////////////////////////////////////////////////////////
//
// void egradf(DOUBLE x_off_by_one[], DOUBLE gradf_off_by_one[]) 
//   compute the gradient of F at F(x_off_by_one) and store in 
//   gradf_off_by_one. Note that the elements in x_off_by_one start 
//   at 1, not 0 
//
// this is COMPLETELY FREAKING LAME, but g++ refuses to see egradf
// but works fine when i rename it egradfARGH.  whatever.
//
//////////////////////////////////////////////////////////////////////
void egradfARGH(DOUBLE x_off_by_one[], DOUBLE gradf_off_by_one[]) {
  if (ds->needsStateUpdate()) {
    ds->updateState(x_off_by_one+1);
    grad = ds->a * ds->Ad;
  }
  bcopy(grad.elem(), gradf_off_by_one+1, ds->nf*sizeof(double));
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    PRINT_VECTOR(grad);
  }
}

static void printArr(double *arr, int nelem) {
  for (int i = 0; i < nelem; i++) {
    logPrintf("%.6f ", arr[i]);
  }
  logPrintf("\n");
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
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("h[%d] = %g    <%d %s>\n", i, *hxi,
	      c->index(), c->className());
  }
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
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("gradh[%d] = <%d %s>  ", i, c->index(), c->className());
    printArr(gradhi_off_by_one+1, ds->ne);
  }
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

  *gxi = c->computeIneqVal(ds->a, ds->f, i-c->iindex);
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("g[%d] = %g <%d %s>\n", i, *gxi,
	      c->index(), c->className());
  }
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
  if (dsolveVerboseLevel >= SO_ULTRASPEW) {
    logPrintf("gradg[%d] = <%d %s>  ", i, c->index(), c->className());
    printArr(gradgi_off_by_one+1, ds->ni);
  }
}

void eval_extern(INTEGER mode) {
  // empty, but must be defined for DONLP2
  logError("eval_extern");
  logPrintf("hot dabbit! don't call this function!\n");
}

void user_eval(DOUBLE xvar[], INTEGER mode) {
  logError("user_eval");
  logPrintf("This function should not be called!\n");
}

//////////////////////////////////////////////////////////////////////
//
// Functions
//
//////////////////////////////////////////////////////////////////////
int computeConstraintsDonlp2(donlpSolver *dlps) {
  ds = dlps;
  donlp2();
  return 1;
}

