#include <ctrlLocal.h>
#pragma hdrstop
#include <systemIncs.h>
#include <mathClasses.h>
#include <svd.h>

vector computeSRIJointDiffs(matrix *J, vector &dx, double &lastOmega,  
			     double mu, double lambda0, int &singular,
			     int &hasNullspace,
			     matrix *nullSpace,
			     const int *locked,
			     const int *unusedOutput) {
  int rank;

  double omega, lambda;
  static vector dq;
  
  if (dq.size() != J->ncols()) dq.resize(J->ncols());

  hasNullspace = doSVD(*J, dq, dx, &rank, &omega, nullSpace, unusedOutput,
		       locked);
  if (hasNullspace < 0) { 
    // svdcmp failed
    logError("computeSRIJointDiffs");
    logPrintf("svdcmp failed.\n"); 
    PRINT_MATRIX(*J);
    
    singular = -1;
    return dq;
  }

  if (omega < 0 || omega < MATRIX_TOL) {
    omega = 0;
    singular = 1;
  } else singular = 0;


  if (lastOmega < 0) lastOmega = omega;  // first time

  if (singular || omega/lastOmega < mu) {
    singular = 1;
    matrix Jt = transpose(*J);

    // approaching a singular point, so use non-zero scale factor
    lambda = lambda0 * sq(1 - omega/lastOmega);
    if (lastOmega < MATRIX_TOL) lambda = lambda0; 
    matrix temp = (*J)*Jt;
    //temp += lambda * matrix::unity(J->nrows());
    for (int i = 0; i < J->nrows(); i++) {
      temp(i, i) += lambda;
    }
    matrix tempInv;
    inverse(tempInv, temp);
    matrix Jstar = Jt*tempInv;
    dq = Jstar*dx;
  } else {
    // not near a singular point, so use regular matrix
    // Jstar = Jt*(JJt.inverse());
    // now, just keep SVD solution
  }

  lastOmega = omega;

  return dq;
}

