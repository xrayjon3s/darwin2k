/////////////////////////////////////////////////////////////////////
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
//   $Id: matrix.cxx,v 1.13 2002/02/23 21:57:45 xrayjones Exp $
//
// Change history:
//   $Log: matrix.cxx,v $
//   Revision 1.13  2002/02/23 21:57:45  xrayjones
//   Fixed bug in operator==(matrix &, matrix&)
//
//   Revision 1.12  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>

#include <mathClasses.h>

tmatrix tmatrix::identity;

void quaternion::setRotation(const Eigen::Matrix3d &m) {
  // Eigen's conversion prefers a positive scalar component, while this makes
  // the largest one positive
  const Eigen::Array4d squares =
      Eigen::Array4d(
          1 + m(0, 0) + m(1, 1) + m(2, 2), 1 + m(0, 0) - m(1, 1) - m(2, 2),
          1 - m(0, 0) + m(1, 1) - m(2, 2), 1 - m(0, 0) - m(1, 1) + m(2, 2)) /
      4;
  int largest;
  squares.maxCoeff(&largest);

  const double root = sqrt(squares(largest));
  const double f = 1.0 / (4.0 * root);
  const double yz = (m(2, 1) - m(1, 2)) * f, zx = (m(0, 2) - m(2, 0)) * f,
               xy = (m(1, 0) - m(0, 1)) * f;
  switch (largest) {
    case 0:
      *this = quaternion(root, yz, zx, xy);
      break;
    case 1:
      *this = quaternion(yz, root, (m(0, 1) + m(1, 0)) * f,
                         (m(0, 2) + m(2, 0)) * f);
      break;
    case 2:
      *this = quaternion(zx, (m(0, 1) + m(1, 0)) * f, root,
                         (m(1, 2) + m(2, 1)) * f);
      break;
    case 3:
      *this = quaternion(xy, (m(0, 2) + m(2, 0)) * f, (m(1, 2) + m(2, 1)) * f,
                         root);
      break;
  }
}

int mmult(matrix &result, const matrix &a, const matrix &b, const int *ignoredR,
          const int *ignoredC) {
  if (result.nrows() == 0) result.resize(a.rows(), b.cols());
  for (int row = 0; row < result.nrows(); row++) {
    if (ignoredR[row]) continue;
    for (int col = 0; col < result.ncols(); col++) {
      if (!ignoredC[col]) result(row, col) = a.row(row).dot(b.col(col));
    }
  }
  return 1;
}

int eliminateUnusedDims(matrix &dest, const matrix &src, const int *unused,
                        int &numUnused) {
  int row, col;
  int r2, c2;

  if (!unused) {
    dest = src;
    return 1;
  }

  if (numUnused < 0) {
    numUnused = 0;
    // need to compute # unused rows/cols and resize dest
    for (row = 0; row < src.nrows(); row++) {
      if (unused[row]) numUnused++;
    }
    if (numUnused == 0) {
      dest = src;
      return 1;
    } else
      dest.resize(src.nrows() - numUnused, src.ncols() - numUnused);
  }

  r2 = 0;
  for (row = 0; row < src.nrows(); row++) {
    if (unused && unused[row]) continue;

    c2 = 0;
    for (col = 0; col < src.ncols(); col++) {
      if (unused && unused[col]) continue;
      dest(r2, c2) = src(row, col);
      c2++;
    }
    r2++;
  }

  return 1;
}

int restoreUnusedDims(matrix &dest, const matrix &src, const int *unused) {
  int row, col;
  int r2, c2;

  if (!unused) {
    dest = src;
    return 1;
  }

  r2 = 0;
  for (row = 0; row < dest.nrows(); row++) {
    if (unused && unused[row]) {
      dest.clearRow(row);
      continue;
    }

    c2 = 0;
    for (col = 0; col < dest.ncols(); col++) {
      if (unused && unused[col]) {
        dest(row, col) = 0;
        continue;
      }
      dest(row, col) = src(r2, c2);
      c2++;
    }
    r2++;
  }
  return 1;
}

// This code was converted from that in Andrew Wilmott's SVL library
// (http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html)
int inverse(matrix &B, const matrix &m, const int *unused, double *determinant,
            double singTol) {
  int i, j = 0, k;
  int n = m.nrows();
  double t, pivot, det;
  double max;
  double *p, *p2;
  matrix A;
  int numUnused = -1;

  if (unused) {
    eliminateUnusedDims(A, m, unused, numUnused);
    n = A.nrows();
  } else {
    A = m;
  }

  B.resize(A.nrows(), A.nrows());
  B.makeIdentity();

  // Forward elimination

  det = 1.0;

  for (i = 0; i < n; i++) {
    // Eliminate in column i, below diag
    max = -1.0;

    p = A.addr(i, i);
    for (k = i; k < n; k++, p += A.ncols()) {
      // Find a pivot for column i
      double temp = fabs(*p);
      if (temp > max) {
        max = temp;
        j = k;
      }
    }

    if (max <= singTol) {
      logError("inverse");
      logPrintf("  matrix is not invertible.\n");
      fflush(stderr);
      return 0;
    }

    if (j != i) {
      // Swap rows i and j
      p = A.addr(i, i);
      p2 = A.addr(j, i);
      for (k = i; k < n; k++, p++, p2++) {
        // swap(A(i, k), A(j, k));
        std::swap(*p, *p2);
      }

      p = B.rowAddr(i);
      p2 = B.rowAddr(j);
      for (k = 0; k < n; k++, p++, p2++) {
        // swap(B(i, k), B(j, k));
        std::swap(*p, *p2);
      }

      det = -det;
    }

    pivot = A(i, i);
    if (fabs(pivot) < singTol) {
      logError("inverse");
      logPrintf("  matrix is not invertible.\n");
      return 0;
    }

    det *= pivot;
    pivot = 1.0 / pivot;

    p = A.addr(i, i + 1);
    for (k = i + 1; k < n; k++, p++) {
      // Only do elements to the right of the pivot
      // A(i, k) *= pivot;
      *p *= pivot;
    }

    p = B.rowAddr(i);
    for (k = 0; k < n; k++, p++) {
      *p *= pivot;
    }

    // We know that A(i, i) will be set to 1, so don't bother to do it

    for (j = i + 1; j < n; j++) {
      // Eliminate in rows below i
      t = A(j, i);
      // We're gonna zero this guy
      // (Ignore k <= i, we know they're 0)

      p = A.addr(j, i + 1);
      p2 = A.addr(i, i + 1);
      for (k = i + 1; k < n; k++, p++, p2++) {
        // Subtract scaled row i from row j
        // A(j, k) -= A(i, k) * t;
        *p -= *p2 * t;
      }

      p = B.rowAddr(j);
      p2 = B.rowAddr(i);
      for (k = 0; k < n; k++, p++, p2++) {
        *p -= *p2 * t;
      }
    }
  }

  // Backward elimination

  for (i = n - 1; i > 0; i--) {
    // Eliminate in column i, above diag
    for (j = 0; j < i; j++) {
      // Eliminate in rows above i
      t = A(j, i);

      // We're gonna zero this guy
      p = B.rowAddr(j);
      p2 = B.rowAddr(i);
      for (k = 0; k < n; k++, p++, p2++) {
        // Subtract scaled row i from row j
        // B(j, k) -= B(i, k) * t;
        *p -= *p2 * t;
      }
    }
  }

  if (determinant) {
    *determinant = det;
  }

  if (numUnused) {
    // need to resize B back to original dimensions
    A = B;
    B.resize(m.nrows(), m.ncols());
    restoreUnusedDims(B, A, unused);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  tmatrix code
//
//////////////////////////////////////////////////////////////////////

namespace {

const Eigen::Vector3d axes[] = {Eigen::Vector3d::UnitX(),
                                Eigen::Vector3d::UnitY(),
                                Eigen::Vector3d::UnitZ()};

/// returns a rotation by rx about x, then by ry about y, then by rz about z
Eigen::Matrix3d composeRotation(double rx, double ry, double rz) {
  const double cx = cos(rx), sx = sin(rx), cy = cos(ry), sy = sin(ry),
               cz = cos(rz), sz = sin(rz);
  Eigen::Matrix3d m;
  m << cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,  //
      sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,   //
      -sy, cy * sx, cy * cx;
  return m;
}

}  // namespace

tmatrix::tmatrix(axis a, double d) : tmatrix() {
  topLeftCorner<3, 3>() = Eigen::AngleAxisd(d, axes[a]).toRotationMatrix();
}

tmatrix::tmatrix(transformation t, double d1, double d2, double d3)
    : tmatrix() {
  switch (t) {
    case tmatrix::translate:
      topRightCorner<3, 1>() = Eigen::Vector3d(d1, d2, d3);
      break;
    case tmatrix::rpy:
      topLeftCorner<3, 3>() = composeRotation(d2, d3, d1);
      break;
  }
}

tmatrix::tmatrix(double rx, double ry, double rz, double xtrans, double ytrans,
                 double ztrans)
    : tmatrix() {
  topLeftCorner<3, 3>() = composeRotation(rx, ry, rz);
  topRightCorner<3, 1>() = Eigen::Vector3d(xtrans, ytrans, ztrans);
}

void tmatrix::decompose(double &rx, double &ry, double &rz, double &xtrans,
                        double &ytrans, double &ztrans) const {
  const tmatrix &m = *this;

  ry = atan2(-m(2, 0), hypot(m(0, 0), m(1, 0)));
  double temp = std::cos(ry);
  if (temp) {
    temp = 1.0 / temp;
    rz = atan2(m(1, 0) * temp, m(0, 0) * temp);
    rx = atan2(m(2, 1) * temp, m(2, 2) * temp);
  } else {
    rz = atan2(m(1, 0), m(0, 0));
    rx = atan2(m(2, 1), m(2, 2));
  }
  xtrans = m(0, 3);
  ytrans = m(1, 3);
  ztrans = m(2, 3);
}

tmatrix tmatrix::inverse(const tmatrix &m) {
  const Eigen::Isometry3d transform(d2kMath::base(m));
  return tmatrix(transform.inverse().matrix());
}

void tmatrix::print(FILE *fp) const {
  for (int i = 0; i < 4; i++) {
    const double *m = (*this)[i];
    fprintf(fp, "[%12.6lf %12.6lf %12.6lf %12.6lf]\n", m[0], m[1], m[2], m[3]);
  }
}

int tmatrix::read(FILE *infile) {
  for (int i = 0; i < 4; i++) {
    double *m = (*this)[i];
    if (fscanf(infile, "%lf %lf %lf %lf", &m[0], &m[1], &m[2], &m[3]) != 4) {
      return 0;
    }
  }
  return 1;
}

void tmatrix::write(FILE *outfile) const {
  for (int i = 0; i < 4; i++) {
    const double *m = (*this)[i];
    fprintf(outfile, "%12.6f %12.6f %12.6f %12.6f\n", m[0], m[1], m[2], m[3]);
  }
}
