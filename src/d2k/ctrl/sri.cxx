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
    int i;
    // SVD failed
    logError("computeSRIJointDiffs");
    logPrintf("SVD failed.\n"); 
    PRINT_MATRIX(*J);
    if (unusedOutput) {
      logPrintf("unused rows: ");
      for (i = 0; i < J->nrows(); i++) {
	logPrintf("%d", unusedOutput[i]);
      }
      logPrintf("\n");
    }
    if (locked) {
      logPrintf("locked: ");
      for (i = 0; i < J->ncols(); i++) {
	logPrintf("%d", locked[i]);
      }
      logPrintf("\n");
    }
    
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

