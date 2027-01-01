// Solution of linear systems, with the decompositions of Eigen.

#define D2K_INTERNAL
#include <systemIncs.h>

#include <float.h>

#include <vector>

#include <ddglobals.h>
#include <mathClasses.h>
#include <svd.h>
#include <synObject.h>

namespace {

typedef matrix::Base Matrix;
typedef vector::Base Vector;

// Singular values up to this are treated as zero. It is not relative to the
// largest one.
static thread_local double minSV = 1e-12;

// The indices from 0 to size - 1 without those that are unused.
std::vector<int> usedIndices(int size, const int *unused) {
  std::vector<int> used;
  for (int i = 0; i < size; i++) {
    if (!unused || !unused[i]) used.push_back(i);
  }
  return used;
}

// The singular value decomposition of the used rows and columns of a matrix.
class Decomposition {
 public:
  Decomposition(const matrix &A, const int *unusedRows, const int *unusedCols,
                double relativeTol = 0)
      : numCols(A.ncols()),
        rows(usedIndices(A.nrows(), unusedRows)),
        cols(usedIndices(A.ncols(), unusedCols)) {
    if (rows.empty() || cols.empty()) return;
    // All columns of V are needed for the nullspace.
    svd.compute(d2kMath::base(A)(rows, cols),
                Eigen::ComputeThinU | Eigen::ComputeFullV);
    ok = svd.info() == Eigen::Success;
    if (!ok) return;
    // They are in decreasing order.
    const double smallest =
        std::max(minSV, relativeTol * svd.singularValues()(0));
    while (rank < svd.singularValues().size() &&
           svd.singularValues()(rank) > smallest) {
      rank++;
    }
  }

  // Returns 0 if the matrix has elements that are not finite.
  bool succeeded() const { return ok; }

  int getRank() const { return rank; }

  int numUsedCols() const { return int(cols.size()); }

  // The product of the singular values that are not zero.
  double omega() const {
    return rank ? svd.singularValues().head(rank).prod() : 1;
  }

  // The least squares solution with the smallest norm; zero for unused columns.
  // B may be a matrix.
  template <typename Derived>
  Matrix solve(const Eigen::MatrixBase<Derived> &b) const {
    Matrix x = Matrix::Zero(numCols, b.cols());
    if (rank > 0) {
      const Matrix coordinates =
          svd.matrixU().leftCols(rank).transpose() * b(rows, Eigen::all);
      x(cols, Eigen::all) =
          svd.matrixV().leftCols(rank) *
          svd.singularValues().head(rank).cwiseInverse().asDiagonal() *
          coordinates;
    }
    return x;
  }

  // An orthonormal basis, with zeros for unused columns.
  Matrix nullspace() const {
    const int dim = numUsedCols() - rank;
    Matrix basis = Matrix::Zero(numCols, dim);
    if (rows.empty()) {
      for (int i = 0; i < dim; i++) basis(cols[i], i) = 1;
    } else if (dim > 0) {
      basis(cols, Eigen::all) = svd.matrixV().rightCols(dim);
    }
    return basis;
  }

 private:
  const int numCols;
  const std::vector<int> rows, cols;
  Eigen::JacobiSVD<Matrix> svd;
  bool ok = true;
  int rank = 0;
};

}  // namespace

void setMinSV(double s) { minSV = s; }

int doSVD(const matrix &A, vector &x, const vector &b, int *rank, double *omega,
          matrix *nullSpace, const int *unusedRows, const int *unusedCols,
          double relativeTol) {
  const Decomposition svd(A, unusedRows, unusedCols, relativeTol);
  if (!svd.succeeded()) {
    if (svdVerboseLevel >= SO_ERRORS) {
      logError("doSVD");
      logPrintf("  the decomposition failed\n");
    }
    return -1;
  }
  if (rank) *rank = svd.getRank();
  if (omega) *omega = svd.omega();
  x = svd.solve(d2kMath::base(b)).col(0);
  if (svd.getRank() == svd.numUsedCols()) return 0;
  if (nullSpace) *nullSpace = svd.nullspace();
  return 1;
}

int findNullspace(const matrix &A, matrix &NS, const int *unusedRows,
                  const int *unusedCols) {
  if (nullspaceVerboseLevel >= SO_DEBUG) {
    logPrintf("findNullspace: A:\n");
    PRINT_MATRIX(A);
  }
  const Decomposition svd(A, unusedRows, unusedCols);
  if (!svd.succeeded()) {
    if (nullspaceVerboseLevel >= SO_ERRORS) {
      logError("findNullspace");
      logPrintf("  the decomposition failed\n");
    }
    return 0;
  }
  if (svd.getRank() == svd.numUsedCols()) return 0;
  NS = svd.nullspace();
  return 1;
}

int pseudoInverse(const matrix &A, matrix &inv) {
  const Decomposition svd(A, NULL, NULL);
  if (!svd.succeeded()) {
    if (svdVerboseLevel >= SO_ERRORS) {
      logError("pseudoInverse");
      logPrintf("  the decomposition failed\n");
    }
    return 0;
  }
  inv = svd.solve(Matrix(Matrix::Identity(A.nrows(), A.nrows())));
  return 1;
}

int doLUD(const matrix &A, vector &x, const vector &b, const int *unused,
          int trySVD, double relativeTol) {
  if (ludVerboseLevel >= SO_DEBUG) {
    logPrintf("doLUD matrices:\n");
    PRINT_MATRIX(A);
    PRINT_VECTOR(b);
  }

  const std::vector<int> used = usedIndices(A.nrows(), unused);
  if (used.empty()) {
    x = Vector::Zero(A.nrows());
    return 1;
  }

  const Eigen::PartialPivLU<Matrix> lu(
      unused ? Matrix(d2kMath::base(A)(used, used)) : d2kMath::base(A));

  // PartialPivLU does not tell whether the matrix is singular. Its pivots may
  // then be the result of rounding only, instead of zero. The absolute limit is
  // like the default one of the singular values.
  const auto pivots = lu.matrixLU().diagonal().cwiseAbs();
  const double smallest = pivots.minCoeff();
  if (!(smallest > 1e-12 &&
        smallest > std::max(relativeTol, used.size() * DBL_EPSILON) *
                       pivots.maxCoeff())) {
    if (!trySVD) return 0;
    if (ludVerboseLevel >= SO_WARNINGS) {
      logWarning("doLUD");
      logPrintf("matrix was not invertible.\nusing SVD instead\n");
    }
    return doSVD(A, x, b, NULL, NULL, NULL, unused, unused, relativeTol) != -1;
  }

  if (unused) {
    Vector solution = Vector::Zero(A.nrows());
    solution(used, 0) = Vector(lu.solve(Vector(d2kMath::base(b)(used, 0))));
    x = solution;
  } else {
    x = lu.solve(d2kMath::base(b)).eval();
  }
  if (ludVerboseLevel >= SO_DEBUG) PRINT_VECTOR(x);
  return 1;
}

int choleskySolve(const matrix &A, vector &x, const vector &b,
                  const int *unused) {
  const std::vector<int> used = usedIndices(A.nrows(), unused);
  if (used.empty()) {
    x = Vector::Zero(A.nrows());
    return 1;
  }
  const Eigen::LLT<Matrix> llt(d2kMath::base(A)(used, used));
  if (llt.info() != Eigen::Success) return 0;
  Vector solution = Vector::Zero(A.nrows());
  solution(used, 0) = Vector(llt.solve(Vector(d2kMath::base(b)(used, 0))));
  x = solution;
  return 1;
}

int inverse(matrix &result, const matrix &m, const int *unused,
            double *determinant, double singTol, int verbose) {
  const std::vector<int> used = usedIndices(m.nrows(), unused);
  double det = 1;
  Matrix inv = Matrix::Zero(m.nrows(), m.nrows());
  if (!used.empty()) {
    const Eigen::PartialPivLU<Matrix> lu(d2kMath::base(m)(used, used));
    if (!(lu.matrixLU().diagonal().cwiseAbs().minCoeff() > singTol)) {
      if (verbose) {
        logError("inverse");
        logPrintf("  matrix is not invertible.\n");
      }
      return 0;
    }
    det = lu.determinant();
    inv(used, used) = Matrix(lu.inverse());
  }
  result = inv;
  if (determinant) *determinant = det;
  return 1;
}
