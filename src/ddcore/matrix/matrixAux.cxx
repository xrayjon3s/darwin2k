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
//   $Id: matrixAux.cxx,v 1.8 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: matrixAux.cxx,v $
//   Revision 1.8  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>
#include <mathClasses.h>

int isNan(const triple &x) { return isNan(x(0)) || isNan(x(1)) || isNan(x(2)); }

int isNan(volatile double x) {
  volatile double y = x;

  if (x != y) {
    return 1;
  }
  return 0;
}

void composeTmatrix(tmatrix &m, const triple &X, const triple &Y,
                    const triple &Z, const triple &offset) {
  m.topLeftCorner<3, 3>() << X, Y, Z;
  m.topRightCorner<3, 1>() = offset;
  m.row(3) << 0, 0, 0, 1;
}

void composeTmatrix(tmatrix &m, const quaternion &q, const triple &t) {
  m = tmatrix(q, t);
}

void decomposeTmatrix(quaternion &q, triple &t, const tmatrix &m) {
  q = quaternion(m);
  t = m.topRightCorner<3, 1>();
}

void composeTmatrix(tmatrix &m, const matrix3 &ma, const triple &t) {
  m = ma;
  m.topRightCorner<3, 1>() = t;
  m.row(3) << 0, 0, 0, 1;
}

/////////////////////////////////////////////////////////////////////////////
//
//  gets a column vector from the Jacobian, returns it in v and omega
//
/////////////////////////////////////////////////////////////////////////////
void getColumnFromJacobian(matrix &J, int col, triple &v, triple &omega) {
  v = J.col(col).segment<3>(0);
  omega = J.col(col).segment<3>(3);
}

/////////////////////////////////////////////////////////////////////////////
//
// puts v and omega into the specified column of the Jacobian J
//
/////////////////////////////////////////////////////////////////////////////
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v,
                           const triple &omega) {
  J.col(col).segment<3>(startRow) = v;
  J.col(col).segment<3>(startRow + 3) = omega;
}

/////////////////////////////////////////////////////////////////////////////
//
// puts v into the specified column of the Jacobian J
//
/////////////////////////////////////////////////////////////////////////////
void putColumnIntoJacobian(matrix &J, int startRow, int col, const triple &v) {
  J.col(col).segment<3>(startRow) = v;
}

void putBlockIntoJacobian(matrix &J, matrix &subJ, int row, int col) {
  J.setBlock(subJ, row, col);
}

void clearBlockInJacobian(matrix &J, int row, int col, int nr, int nc) {
  J.clearBlock(row, col, nr, nc);
}

void makeProjectionMatrixFromTriple(const triple &v, matrix3 &m) {
  m = Eigen::Matrix3d::Identity() - d2kMath::base(v) * v.transpose();
}

matrix outerProduct(const vector &v1, const vector &v2) {
  matrix m(v1.size(), v2.size());
  outerProduct(m, v1, v2);
  return m;
}

/*
 * Given an initial orientation q0, a final orientation q1, and a time
 * interval dt, this routine computes an angular velocity omega such that
 * after dt time, a body that starts with orientation q0 will have orientation
 * q1, assuming the body has a constant angular velocity omega.  We'll assume
 * q1 and q0 are not exactly opposite.
 *
 * Strategy: suppose q0 was the identity transform. Then the rotation from q0
 * to q1 is just q1 itself, so we know that omega has to be about q1's axis.
 * Solution: perform the computation in q0's coordinate system, shifting the
 * derived omega when done.
 */

triple computeOmega(quaternion q0, quaternion q1, double dt) {
  q0 = q0 / abs(q0);  // just in case
  q1 = q1 / abs(q1);

  quaternion q0_inv = ~q0;
  quaternion nq1 = q0_inv * q1;  // what q1 would be if q0 was (1,0,0,0)
  triple spin_axis(nq1);

  if (abs(spin_axis) < 1.e-10)  // q1 == q0
    return 0;

  double speed = (acos(nq1.w()) * 2);
  if (isNan(speed)) return 0;

  if (speed > M_PI)
    speed -= 2 * M_PI;
  else if (speed < -M_PI)
    speed += 2 * M_PI;

  speed /= dt;

  triple omega = speed * normalize(spin_axis);

  return q0 * omega * q0_inv;
}

void printVector(const vector &v, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < v.size(); i++) {
    printf(fmt, v(i));
  }
}

void printMatrix(const matrix &m, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < m.nrows(); i++) {
    for (int j = 0; j < m.ncols(); j++) {
      printf(fmt, m(i, j));
    }
    printf("\n");
  }
}

void printTatrix(const tmatrix &m, int numDigits) {
  const char *fmt;
  char str[30];
  if (numDigits == 3) {
    fmt = "%.3f ";
  } else {
    sprintf(str, "%%.%df ", numDigits);
    fmt = str;
  }

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      printf(fmt, m(i, j));
    }
    printf("\n");
  }
}

void printTriple(const triple &t, int numDigits) {
  char str[30];

  if (numDigits == 3) {
    printf("%.3f %.3f %.3f", t(0), t(1), t(2));
  } else {
    sprintf(str, "%%.%df %%.%df %%.%df", numDigits, numDigits, numDigits);
    printf(str, t(0), t(1), t(2));
  }
}

void printQuaternion(const quaternion &q, int numDigits) {
  char str[30];

  if (numDigits == 3) {
    printf("%.3f %.3f %.3f %.3f", q.w(), q.x(), q.y(), q.z());
  } else {
    sprintf(str, "%%.%df %%.%df %%.%df %%.%df", numDigits, numDigits, numDigits,
            numDigits);
    printf(str, q.w(), q.x(), q.y(), q.z());
  }
}
