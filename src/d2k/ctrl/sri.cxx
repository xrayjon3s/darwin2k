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
//   $Id: sri.cxx,v 1.8 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: sri.cxx,v $
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop
#include <globals.h>
#include <mathClasses.h>
#include <svd.h>

double smallestSingularValue(const matrix &J, const int *unusedOutput,
                             const int *locked) {
  std::vector<int> outputs, joints;
  for (int i = 0; i < J.nrows(); i++) {
    if (!unusedOutput || !unusedOutput[i]) outputs.push_back(i);
  }
  for (int i = 0; i < J.ncols(); i++) {
    if (!locked || !locked[i]) joints.push_back(i);
  }
  if (outputs.empty() || outputs.size() > joints.size()) return 0;
  const Eigen::MatrixXd used = d2kMath::base(J)(outputs, joints);
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(
      used * used.transpose(), Eigen::EigenvaluesOnly);
  return sqrt(std::max(solver.eigenvalues()(0), 0.0));
}

vector computeSRIJointDiffs(matrix *J, vector &dx, double &lastOmega, double mu,
                            double lambda0, int &singular, int &hasNullspace,
                            matrix *nullSpace, const int *locked,
                            const int *unusedOutput, double minSingularValue) {
  int rank;

  double omega = 0, lambda;
  vector dq;

  if (dq.size() != J->ncols()) dq.resize(J->ncols());

  // Damping that depends on the pose only, so that the robot can neither start
  // close to a singularity nor approach one slowly without it.  If there are
  // more outputs than joints, J J' is always singular.
  double poseLambda = 0;
  int numOutputs = 0, numJoints = 0;
  for (int i = 0; i < J->nrows(); i++) {
    if (!unusedOutput || !unusedOutput[i]) numOutputs++;
  }
  for (int i = 0; i < J->ncols(); i++) {
    if (!locked || !locked[i]) numJoints++;
  }
  if (minSingularValue > 0 && numOutputs > 0 && numOutputs <= numJoints) {
    const double ratio =
        smallestSingularValue(*J, unusedOutput, locked) / minSingularValue;
    if (ratio < 1) poseLambda = lambda0 * (1 - sq(ratio));
  }

  if (useSVDforSRI) {
    hasNullspace =
        doSVD(*J, dq, dx, &rank, &omega, nullSpace, unusedOutput, locked);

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
    } else
      singular = 0;
    if (lastOmega < 0) lastOmega = omega;  // first time
    if (omega / lastOmega < mu) {
      singular = 1;
    }
  } else {
    hasNullspace =
        nullSpace && findNullspace(*J, *nullSpace, unusedOutput, locked);
    singular = 0;
  }

  if (!useSVDforSRI || singular || poseLambda > 0) {
    matrix unlocked(*J);  // locked joints don't move
    for (int i = 0; locked && i < J->ncols(); i++) {
      if (!locked[i]) continue;
      for (int j = 0; j < J->nrows(); j++) unlocked(j, i) = 0;
    }
    matrix Jt;
    transpose(Jt, unlocked);
    matrix JJt;
    mmult(JJt, unlocked, Jt);
    matrix JJtInv;

    if (!useSVDforSRI) {
      // need to compute inverse now to get omega; it is the product of the
      // singular values of J, as for doSVD(), and so the square root of the
      // determinant of J J'
      // (inverse() leaves omega alone if it fails, which is no error here)
      const bool regular =
          inverse(JJtInv, JJt, unusedOutput, &omega, MATRIX_TOL, 0);
      omega = sqrt(std::max(omega, 0.0));
      if (!regular)
        singular = 1;
      else if (lastOmega < 0)
        lastOmega = omega;  // first time
      else if (omega / lastOmega < mu)
        singular = 1;
    }

    if (singular || poseLambda > 0) {
      lambda = 0;
      if (singular) {
        lambda = lambda0 * sq(1 - omega / lastOmega);
        if (lastOmega < MATRIX_TOL) lambda = lambda0;
      }
      // damping by the pose alone doesn't count as singular: the evaluators
      // give up after a few singular steps
      lambda = std::max(lambda, poseLambda);

      for (int i = 0; i < J->nrows(); i++) {
        JJt(i, i) += lambda;
      }
      // keep omega: with the one of the damped matrix as lastOmega, the next
      // step would look like a sudden drop, and so on
      inverse(JJtInv, JJt, unusedOutput);
    }

    matrix Jstar;
    mmult(Jstar, Jt, JJtInv);
    dq = Jstar * dx;
  }

  lastOmega = omega;

  return dq;
}
