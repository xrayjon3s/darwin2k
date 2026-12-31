//######################################################################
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
//   $Id: matrix.h,v 1.29 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: matrix.h,v $
//   Revision 1.29  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.28  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.27  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.26  2002/02/23 21:57:45  xrayjones
//   Fixed bug in operator==(matrix &, matrix&)
//
//   Revision 1.25  2002/02/11 01:14:17  xrayjones
//   Adding stuff for Featherstone dynamics algorithm
//
//   Revision 1.24  2002/01/31 07:51:45  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.23  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCmatrix_h
#define INCmatrix_h

#include <stdio.h>

#include <Eigen/Dense>
#include <type_traits>

#ifdef D2K_INTERNAL
#include <log.h>
#include <systemIncs.h>
#else
#include <darwin2k/log.h>
#include <darwin2k/systemIncs.h>
#endif

//######################################################################
/** @name matrix.h
 * @memo Matrix, vector, triple, and quaternion classes.
 * @doc The classes in this file are Eigen matrices and quaternions with some
 * additional constructors, functions, and operators, so that everything in
 * Eigen's documentation (https://eigen.tuxfamily.org) applies to them, with
 * these differences:
 * <ul>
 * <li> a*b is the dot product of two vectors or triples, and a^b is their
 * cross product.  Note that ^ has a lower precedence than + and -.
 * <li> matrices are stored in row-major form.
 * <li> triples are initialized to zero, quaternions and tmatrices to the
 * identity.  The elements of the other types are not initialized unless they
 * have a fixed size.
 * <li> size(), nrows(), and ncols() return an int.
 * </ul>
 * The operators defined here return objects, not Eigen's expressions; for long
 * expressions of large matrices, use Eigen's functions with noalias().
 */
//######################################################################

//@{
class tmatrix;
class quaternion;
class triple;
template <int N>
class basicVector;
template <int Rows, int Cols>
class basicMatrix;

/// vector of arbitrary length
using vector = basicVector<Eigen::Dynamic>;
/// spatial vector
using vector6 = basicVector<6>;

/// matrix of arbitrary size
using matrix = basicMatrix<Eigen::Dynamic, Eigen::Dynamic>;
/// matrix for rotations and moments of inertia
using matrix3 = basicMatrix<3, 3>;
/// matrix for spatial vectors
using matrix6 = basicMatrix<6, 6>;

#define MATRIX_TOL 1e-9

/// allows a function template only for numbers
#define D2K_FOR_SCALAR(S) \
  typename S, std::enable_if_t<std::is_arithmetic<S>::value, int> = 0

/** class for representing cartesian 3-space positions and directions.
 */
class triple : public Eigen::Vector3d {
 public:
  typedef Eigen::Vector3d Base;

  /// constructor for zero triples
  triple(void) : Base(Base::Zero()) {}

  /// constructor for zero triples (e.g. [0, 0, 0]).  The argument must be 0.
  triple(int zero) : triple(double(zero)) {}

  /// constructor for zero triples (e.g. [0, 0, 0]).  The argument must be 0.
  triple(double zero) : Base(Base::Zero()) { checkZero(zero); }

  /// constructor
  triple(double x, double y, double z) : Base(x, y, z) {}

  /// constructor for vectors, which must have 3 elements or be empty
  template <int N>
  triple(const basicVector<N> &v) : Base(Base::Zero()) {
    if (v.size()) Base::operator=(v);
  }

  /// constructor for Eigen's expressions
  template <typename Derived>
  triple(const Eigen::MatrixBase<Derived> &other) : Base(other) {}

  /// constructor.  The scalar component of q is ignored
  triple(const quaternion &q);

  /// assignment operator.  d must be 0.
  triple &operator=(double d) {
    checkZero(d);
    setZero();
    return *this;
  }

  template <typename Derived>
  triple &operator=(const Eigen::MatrixBase<Derived> &other) {
    Base::operator=(other);
    return *this;
  }

  /// negates the triple
  void negate(void) { *this = -Base(*this); }

  /// prints to a file
  void print(FILE *fp) const {
    fprintf(fp, "(%f %f %f)", (*this)(0), (*this)(1), (*this)(2));
  }

 private:
  static void checkZero(double d) {
    if (d != 0) {
      logError("triple::triple(double zero)");
      logPrintf("  non-zero constant.\n");
    }
  }
};

/** Class for vectors of N elements, or of any number if N is Eigen::Dynamic.
 */
template <int N>
class basicVector : public Eigen::Matrix<double, N, 1> {
 public:
  typedef Eigen::Matrix<double, N, 1> Base;
  static constexpr bool isDynamic = N == Eigen::Dynamic;

  /// constructor for zero-length vectors, or zero vectors of a fixed size
  basicVector(void) {
    if (!isDynamic) this->setZero();
  }

  /// constructor for a vector of length n; its elements are not initialized
  explicit basicVector(int n) : Base(n) {
    static_assert(isDynamic, "the size of the vector is fixed");
  }

  /** consructor for a vector of length n, with elements given by data, or zero
   * if data is NULL */
  basicVector(int n, const double *data) : Base(n) {
    if (data)
      set(data);
    else
      this->setZero();
  }

  /// constructor for a 3-vector equal to t
  basicVector(const triple &t) : Base(t) {}

  /// constructor for a 6-vector representing a spatial vector
  basicVector(const triple &r, const triple &l) {
    this->resize(6);
    setSV(r, l);
  }

  /// constructor for Eigen's expressions
  template <typename Derived>
  basicVector(const Eigen::MatrixBase<Derived> &other) : Base(other) {}

  /// returns the size of the vector
  int size(void) const { return int(Base::size()); }

  /// negates the vector
  void negate(void) { *this = -Base(*this); }

  /// sets the vector to the given spatial vector
  void setSV(const triple &r, const triple &l) {
    this->template head<3>() = r;
    this->template tail<3>() = l;
  }

  /// gets the spatial vector transpose
  template <int M>
  void getSVTranspose(basicVector<M> &v) const {
    v.template head<3>() = this->template tail<3>();
    v.template tail<3>() = this->template head<3>();
  }

  /// prints the vector to a file
  void print(FILE *fp) const {
    fprintf(fp, "(");
    for (int i = 0; i < size(); i++) fprintf(fp, "%f ", (*this)(i));
    fprintf(fp, ")");
  }

  /// sets the vector's elements to the values pointed to by d
  void set(const double *d) { setSlice(d, 0, size()); }

  /// sets v.n elements of the vector to v, starting at element n0
  template <int M>
  void setSlice(const basicVector<M> &v, int n0) {
    this->segment(n0, v.size()) = v;
  }

  /// sets len elements of the vector to v, starting at element n0
  void setSlice(const double *d, int n0, int len) {
    this->segment(n0, len) = Eigen::Map<const Eigen::VectorXd>(d, len);
  }

  /// copies v.n elements (starting at n0) into v
  template <int M>
  void getSlice(int n0, basicVector<M> &v) const {
    v = this->segment(n0, v.size()).eval();
  }

  /// copies len elements (starting at n0) into d
  void getSlice(int n0, int len, double *d) const {
    Eigen::Map<Eigen::VectorXd>(d, len) = this->segment(n0, len);
  }

  /// returns a pointer to the vector's elements
  double *elem(void) { return this->data(); }
  const double *elem(void) const { return this->data(); }

  /// returns a pointer to the vector's i'th element
  double *addr(int i) { return this->data() + i; }
  const double *addr(int i) const { return this->data() + i; }

  /// returns a reference to the i'th element
  double &elem(int i) { return (*this)(i); }
  const double &elem(int i) const { return (*this)(i); }

  /** assignment operator.  d must be 0, and all entries of the vector
   * are zeroed */
  basicVector &operator=(double d) {
    if (d != 0) {
      logError("vector::operator=(double d)");
      logPrintf("  non-zero constant.\n");
    }
    this->setZero();
    return *this;
  }

  template <typename Derived>
  basicVector &operator=(const Eigen::MatrixBase<Derived> &other) {
    Base::operator=(other);
    return *this;
  }
};

/** Quaternion class.  If you're not familiar with quaternions, their
 * key properties are: <ul>
 * <li> They're basically the 4-dimensional equivalent of complex
 * numbers
 * <li> They consist of a scalar component w() and three vector components
 * x(), y(), and z().  The constructor and the functions here take them in
 * this order, but note that coeffs() has w() at the end.
 * <li> They're very handy for representing orientations (or, equivalently,
 * rotations)
 * <li> Quaternions should be normalized (i.e. abs(q) = 1)
 * if you want them to represent rotations <em>correctly</em>.
 * </ul>
 * Quaternions can be manually initialized or they can be typecast from
 * matrix or tmatrix objects.  A handy trick for computing a quaternion
 * representing a rotation of 'a' about an axis 'axis' is:
 * <pre>
 quaternion q(cos(a/2), sin(a/2)*axis);
 </pre>
 *
 * To rotate a triple 't' by a quaternion 'q', the syntax is
 * <pre>
 tRotated = q*t*(~q);
 </pre>
 * where ~ is the complement operator for quaternions.  To rotate
 * a triple 't' by the <em>inverse</em> of a quaternion 'q', the
 * syntax is
 * <pre>
 tUnrotated = (~q)*t*q;
 </pre>
 * Note that it's a good idea to include the parentheses to ensure that
 * the complement is computed correctly.
 */
class quaternion : public Eigen::Quaterniond {
 public:
  typedef Eigen::Quaterniond Base;

  /** constructs a quaternion equal to (1, 0, 0, 0), which represents
   * a zero rotation */
  quaternion(void) : Base(1, 0, 0, 0) {}

  /** constructs a quaternion equal to (1, 0, 0, 0), which represents
   * a zero rotation */
  quaternion(int zero) : quaternion() { checkZero(zero); }

  quaternion(const Base &q) : Base(q) {}

  /** constructs a quaternion corresponding to a rotation matrix.
   * NOTE: m must be 3x3 or 4x4 (in which case only the upper-left 3x3
   * block is used), and must represent a valid rotation.
   */
  template <int R, int C>
  quaternion(const basicMatrix<R, C> &m);

  /// constructs a quaternion corresponding to t's rotation component.
  quaternion(const tmatrix &m);

  /// constructs a quaternion
  quaternion(double w, const triple &t) : Base(w, t(0), t(1), t(2)) {}

  /// constructs a quaternion with the supplied components
  quaternion(double w, double x, double y, double z) : Base(w, x, y, z) {}

  /// sets the quaternion to the zero rotation
  quaternion &operator=(int zero) {
    checkZero(zero);
    setIdentity();
    return *this;
  }

  /// scalar multiplication
  quaternion &operator*=(double d) {
    coeffs() *= d;
    return *this;
  }

  /// scalar division
  quaternion &operator/=(double d) {
    coeffs() /= d;
    return *this;
  }

  /// returns the negation of the quaternion
  quaternion operator-(void) const { return Base(-coeffs()); }

  /// returns the complement of the normalized quaternion
  quaternion operator~(void) const { return normalized().conjugate(); }

 private:
  static void checkZero(int zero) {
    if (zero != 0) {
      logError("quaternion::quaternion(int zero)");
      logPrintf("  constant must be zero (is %d)\n", zero);
    }
  }

  void setRotation(const Eigen::Matrix3d &m);
};

/** Class for matrices with a fixed or variable (Eigen::Dynamic) number of
 * rows and columns.  Matrix elements are stored in row-major form
 * (i.e. the first element in a matrix's array is for (row=0, col=0), the
 * second element in the array is for (row=0, col=1), and so on.
 */
template <int Rows, int Cols>
class basicMatrix : public Eigen::Matrix<double, Rows, Cols, Eigen::RowMajor> {
 public:
  typedef Eigen::Matrix<double, Rows, Cols, Eigen::RowMajor> Base;
  static constexpr bool isDynamic =
      Rows == Eigen::Dynamic || Cols == Eigen::Dynamic;

  /// constructs an empty matrix, or a zero matrix of a fixed size
  basicMatrix(void) {
    if (!isDynamic) this->setZero();
  }

  /// constructs an Nr x Nc matrix and sets the elements to 0 if clear is 1
  basicMatrix(int Nr, int Nc, int clear = 1) : Base(Nr, Nc) {
    if (clear) this->setZero();
  }

  /** constructs an Nr x Nc matrix and sets its elements to the values
   * pointed to by data.  Data must hold Nr x Nc elements in row-major
   * form.
   */
  basicMatrix(int Nr, int Nc, const double *data)
      : Base(Eigen::Map<const Base>(data, Nr, Nc)) {}

  /// constructor for Eigen's expressions
  template <typename Derived>
  basicMatrix(const Eigen::MatrixBase<Derived> &other) : Base(other) {}

  /** constructor for a 3x3 matrix corresponding to the rotation represented
   * by q.
   */
  basicMatrix(const quaternion &q) : Base(q.normalized().toRotationMatrix()) {}

  /// returns an N x N identity matrix
  static basicMatrix identity(int N) { return Base::Identity(N, N); }

  /// returns the number of rows in the matrix
  int nrows(void) const { return int(this->rows()); }

  /// returns the number of columns in the matrix
  int ncols(void) const { return int(this->cols()); }

  /// returns a reference to element (r, c)
  double &elem(int r, int c) { return (*this)(r, c); }
  double elem(int r, int c) const { return (*this)(r, c); }

  /// returns a reference to i'th element
  double &elem(int i) { return this->data()[i]; }
  double elem(int i) const { return this->data()[i]; }

  /// returns a pointer to the matrix's elements
  double *elem(void) { return this->data(); }
  const double *elem(void) const { return this->data(); }

  /// returns a pointer to the element at (r, c)
  double *addr(int r, int c) { return this->data() + r * ncols() + c; }
  const double *addr(int r, int c) const {
    return this->data() + r * ncols() + c;
  }

  /// returns a pointer to the first element in the indicated row
  double *rowAddr(int row) { return addr(row, 0); }
  const double *rowAddr(int row) const { return addr(row, 0); }

  /// returns non-zero if the matrix is square, 0 if not
  int isSquare(void) const { return this->rows() == this->cols(); }

  /** sets the matrix to the identity matrix, maintaining current dimensions
   * and <em>assuming the matrix is square</em>
   */
  basicMatrix &makeIdentity(void) {
    this->setIdentity();
    return *this;
  }

  /// prints the matrix to a file
  void print(FILE *fp) const {
    for (int row = 0; row < nrows(); row++) {
      for (int col = 0; col < ncols(); col++) {
        fprintf(fp, "%7.3f ", (*this)(row, col));
      }
      fprintf(fp, "\n");
    }
  }

  /// @name Row, column, and block operations
  //@{

  /// copies the r'th row into data
  void getRow(int r, double *data) const {
    Eigen::Map<Eigen::RowVectorXd>(data, ncols()) = this->row(r);
  }

  /// copies the r'th row into v
  template <int N>
  void getRow(int r, basicVector<N> &v) const {
    v = this->row(r).transpose();
  }

  /// copies the c'th col into data
  void getCol(int c, double *data) const {
    Eigen::Map<Eigen::VectorXd>(data, nrows()) = this->col(c);
  }

  /// copies the c'th col into v
  template <int N>
  void getCol(int c, basicVector<N> &v) const {
    v = this->col(c);
  }

  /// sets the r'th row to the elements pointed to by data
  void setRow(int r, const double *data) { setSubRow(r, 0, ncols(), data); }

  /// sets the r'th row to zero
  void clearRow(int r) { this->row(r).setZero(); }

  /// sets the c'th column to zero
  void clearColumn(int c) { this->col(c).setZero(); }

  /** Sets part of a row to the supplied values.  'size' entries starting
   * at column 'c0' in row 'r' are set to the values pointed to by 'data'.
   */
  void setSubRow(int r, int c0, int size, const double *data) {
    this->row(r).segment(c0, size) =
        Eigen::Map<const Eigen::RowVectorXd>(data, size);
  }

  /// sets the c'th column to the elements pointed to by data
  void setColumn(int c, const double *data) {
    setSubColumn(c, 0, nrows(), data);
  }

  /** Sets part of a column to the supplied values.  'size' entries starting
   * at row 'r0' in column 'c' are set to the values pointed to by 'data'.
   */
  void setSubColumn(int c, int r0, int size, const double *data) {
    this->col(c).segment(r0, size) =
        Eigen::Map<const Eigen::VectorXd>(data, size);
  }

  /// sets the sub-block starting at (r, c) to subM
  template <typename Derived>
  void setBlock(const Eigen::MatrixBase<Derived> &subM, int r, int c) {
    this->block(r, c, subM.rows(), subM.cols()) = subM;
  }

  /** copies the block ([mr0..mr1], [mc0..mc1]) of M into this matrix,
   * starting at (destr, destc).
   */
  template <typename Derived>
  void copyBlock(const Eigen::MatrixBase<Derived> &M, int destr, int destc,
                 int mr0, int mc0, int mr1, int mc1) {
    const int nr = mr1 - mr0 + 1, nc = mc1 - mc0 + 1;
    this->block(destr, destc, nr, nc) = M.block(mr0, mc0, nr, nc);
  }

  /// sets an nr by nc block (starting at (r, c)) to zero
  void clearBlock(int r, int c, int nr, int nc) {
    this->block(r, c, nr, nc).setZero();
  }
  //@}

  /** composes a 3x3 rotation matrix.  The matrix is equivalent to
   * the product of three rotation matrices: rotZ(rz)*rotY(ry)*rotX(rx)
   * where rotZ(rz) indicates a rotation about z by rz.
   */
  int compose(double rx, double ry, double rz);

  /** decomposes a 3x3 rotation matrix into the rotation angles
   * as specified by matrix::compose.  The matrix must be 3x3.
   */
  int decompose(double &rx, double &ry, double &rz) const;

  /// negates all elements in the matrix
  void negate(void) { *this = -Base(*this); }

  /** sets a matrix to either the zero matrix or the identity matrix.
   *  If zeroOrOne is 0, then the matrix will be zeroed; otherwise, it
   * will be set to the identity matrix <em>assuming the matrix is
   * square</em>.
   */
  basicMatrix &operator=(int zeroOrOne) {
    if (zeroOrOne)
      this->setIdentity();
    else
      this->setZero();
    return *this;
  }

  template <typename Derived>
  basicMatrix &operator=(const Eigen::MatrixBase<Derived> &other) {
    Base::operator=(other);
    return *this;
  }

  /** assignment operator.  Copies the rotation of src if the matrix is 3x3,
   * and otherwise all of it. */
  basicMatrix &operator=(const tmatrix &src);

  /** assignment operator.  Creates a 3x3 matrix corresponding to the
   * rotation represented by q.
   */
  basicMatrix &operator=(const quaternion &q) {
    Base::operator=(q.normalized().toRotationMatrix());
    return *this;
  }

  using Base::operator*=;

  /// matrix multiplication operator; computes (*this)*src
  template <int R, int C>
  basicMatrix &operator*=(const basicMatrix<R, C> &src) {
    *this = (static_cast<const Base &>(*this) *
             static_cast<const typename basicMatrix<R, C>::Base &>(src))
                .eval();
    return *this;
  }
};

/** Class for homogenous transformations.  tmatrix is a 4x4 matrix with
 * some convenience functions for constructing transformation matrices.
 */
class tmatrix : public Eigen::Matrix<double, 4, 4, Eigen::RowMajor> {
 public:
  typedef Eigen::Matrix<double, 4, 4, Eigen::RowMajor> Base;

  /// an enum to describe cartesian axes
  enum axis { x, y, z };

  /// an enum to describe transformations
  enum transformation { translate, rpy };

  /// the identity transform
  static tmatrix identity;

  /// constructs the identity transform
  tmatrix(void) : Base(Base::Identity()) {}

  /// constructs a tmatrix from an array of 16 elements in row-major order
  explicit tmatrix(const double d[16]) : Base(Eigen::Map<const Base>(d)) {}

  /// constructs a tmatrix from an array of 16 elements in row-major order
  explicit tmatrix(const float f[16]) { set(f); }

  /// constructor for Eigen's expressions
  template <typename Derived>
  tmatrix(const Eigen::MatrixBase<Derived> &other) : Base(other) {}

  /// constructs a tmatrix representing a rotation by d about axis a
  tmatrix(axis a, double d);

  /// constructs a tmatrix representing the rotation of q
  tmatrix(const quaternion &q) { *this = q; }

  /// constructs a tmatrix representing the rotation of q and translation by t
  tmatrix(const quaternion &q, const triple &t) {
    *this = q;
    topRightCorner<3, 1>() = t;
  }

  /** constructs a tmatrix representing a translation by (x, y, z), or
   * rotations by z about the y axis, y about x, and x about z (sic), as in
   * rotZ(x)*rotY(z)*rotX(y).
   */
  tmatrix(transformation t, double x, double y, double z);

  /** constructs a tmatrix that rotates by rx about x, then by ry about y, then
   * by rz about z, and then translates by (xtrans, ytrans, ztrans)
   */
  tmatrix(double rx, double ry, double rz, double xtrans, double ytrans,
          double ztrans);

  /// sets the elements from an array in row-major order
  template <typename T>
  void set(const T d[16]) {
    typedef Eigen::Matrix<T, 4, 4, Eigen::RowMajor> Source;
    Base::operator=(Eigen::Map<const Source>(d).template cast<double>());
  }

  /// returns a pointer to the i'th row
  double *operator[](int i) { return data() + 4 * i; }
  const double *operator[](int i) const { return data() + 4 * i; }

  /// returns a pointer to the elements
  operator double *(void) { return data(); }
  operator const double *(void) const { return data(); }

  /// sets m to the inverse; see inverse()
  void getInverse(tmatrix &m) const { m = inverse(*this); }

  /// inverts the transform; see inverse()
  void invert(void) { *this = inverse(*this); }

  /// computes the angles and translations as specified for the constructor
  void decompose(double &rx, double &ry, double &rz, double &xtrans,
                 double &ytrans, double &ztrans) const;

  /// decomposes the tmatrix into a rotation matrix and a translation
  template <int R, int C>
  void decompose(basicMatrix<R, C> &r, triple &t) const {
    r = topLeftCorner<3, 3>();
    t = topRightCorner<3, 1>();
  }

  /// copies the elements to an array in row-major order
  template <typename T>
  void dump(T d[16]) const {
    typedef Eigen::Matrix<T, 4, 4, Eigen::RowMajor> Target;
    Eigen::Map<Target> target(d);
    target = this->template cast<T>();
  }

  /// copies the elements to an array in column-major order, as used by OpenGL
  template <typename T>
  void getTranspose(T d[16]) const {
    typedef Eigen::Matrix<T, 4, 4, Eigen::ColMajor> Target;
    Eigen::Map<Target> target(d);
    target = this->template cast<T>();
  }

  /// prints the matrix to a file
  void print(FILE *fp) const;

  /// writes the matrix to a file, for read()
  void write(FILE *outfile) const;

  /// reads the matrix from a file.  Returns 1 on success, 0 on failure
  int read(FILE *infile);

  /** returns the inverse of m, assuming that m only consists of a rotation and
   * a translation */
  static tmatrix inverse(const tmatrix &m);

  /// returns the determinant, assuming that the last row is (0, 0, 0, 1)
  static double determinant(const tmatrix &m) {
    return m.topLeftCorner<3, 3>().determinant();
  }

  /// postmultiplies the transform by m2
  tmatrix &operator*=(const tmatrix &m2) {
    Base::operator*=(static_cast<const Base &>(m2));
    return *this;
  }

  template <typename Derived>
  tmatrix &operator=(const Eigen::MatrixBase<Derived> &other) {
    Base::operator=(other);
    return *this;
  }

  /// assignment operator; m must be 3x3 (for a rotation) or 4x4
  template <int R, int C>
  tmatrix &operator=(const basicMatrix<R, C> &m) {
    setIdentity();
    topLeftCorner(m.rows(), m.cols()) = m;
    return *this;
  }

  /// sets the transform to the rotation of q, which must be normalized
  tmatrix &operator=(const quaternion &q) {
    setIdentity();
    topLeftCorner<3, 3>() = q.toRotationMatrix();
    return *this;
  }

  /// rotates dir (without the translation)
  triple transformDirection(const triple &dir) const {
    return topLeftCorner<3, 3>() * static_cast<const triple::Base &>(dir);
  }

  /// rotates dir (without the translation)
  void transformDirection(const triple &dir, triple &result) const {
    result = transformDirection(dir);
  }
};

//######################################################################
//
// functions and operators for triples
//
//######################################################################

namespace d2kMath {

/// gives Eigen's type for one of ours, to reach Eigen's operators
template <typename T>
const typename T::Base &base(const T &m) {
  return m;
}

}  // namespace d2kMath

/// returns the magnitude of a vector or triple
template <typename Derived>
double abs(const Eigen::MatrixBase<Derived> &v) {
  return v.norm();
}

/// returns the square of the magnitude of a vector or triple
template <typename Derived>
double sqr(const Eigen::MatrixBase<Derived> &v) {
  return v.squaredNorm();
}

inline triple operator+(const triple &v1, const triple &v2) {
  return d2kMath::base(v1) + d2kMath::base(v2);
}

inline triple operator-(const triple &v1, const triple &v2) {
  return d2kMath::base(v1) - d2kMath::base(v2);
}

inline triple operator-(const triple &v) { return -d2kMath::base(v); }

/// dot product
inline double operator*(const triple &v1, const triple &v2) {
  return v1.dot(v2);
}

/// cross product
inline triple operator^(const triple &v1, const triple &v2) {
  return v1.cross(v2);
}

template <D2K_FOR_SCALAR(S)>
triple operator*(const triple &v, S d) {
  return d2kMath::base(v) * double(d);
}

template <D2K_FOR_SCALAR(S)>
triple operator*(S d, const triple &v) {
  return d2kMath::base(v) * double(d);
}

template <D2K_FOR_SCALAR(S)>
triple operator/(const triple &v, S d) {
  return d2kMath::base(v) / double(d);
}

/// returns v/abs(v)
inline triple normalize(const triple &v) { return v / abs(v); }

/// returns the z component of the cross product
inline double crossz(const triple &v1, const triple &v2) {
  return v1(0) * v2(1) - v2(0) * v1(1);
}

/// res = v1 + v2
inline triple &vadd(triple &res, const triple &v1, const triple &v2) {
  return res = v1 + v2;
}

/// res = v1 - v2
inline triple &vsub(triple &res, const triple &v1, const triple &v2) {
  return res = v1 - v2;
}

/// res = v1 ^ v2
inline triple &vcross(triple &res, const triple &v1, const triple &v2) {
  return res = v1 ^ v2;
}

/// element multiplication (i.e. r(i) = v1(i)*v2(i))
inline triple &vmult(triple &r, const triple &v1, const triple &v2) {
  return r = v1.cwiseProduct(v2);
}

/// element division (i.e. r(i) = v1(i)/v2(i))
inline triple &vdiv(triple &r, const triple &v1, const triple &v2) {
  return r = v1.cwiseQuotient(v2);
}

//######################################################################
//
// functions and operators for vectors
//
//######################################################################

template <int N, int M>
basicVector<N> operator+(const basicVector<N> &v1, const basicVector<M> &v2) {
  return d2kMath::base(v1) + d2kMath::base(v2);
}

template <int N, int M>
basicVector<N> operator-(const basicVector<N> &v1, const basicVector<M> &v2) {
  return d2kMath::base(v1) - d2kMath::base(v2);
}

template <int N>
basicVector<N> operator-(const basicVector<N> &v) {
  return -d2kMath::base(v);
}

/// dot product
template <int N, int M>
double operator*(const basicVector<N> &v1, const basicVector<M> &v2) {
  return v1.dot(v2);
}

/// cross product, assuming v1 and v2 are 3-vectors
template <int N, int M>
triple operator^(const basicVector<N> &v1, const basicVector<M> &v2) {
  return triple(v1) ^ triple(v2);
}

template <int N, D2K_FOR_SCALAR(S)>
basicVector<N> operator*(const basicVector<N> &v, S d) {
  return d2kMath::base(v) * double(d);
}

template <int N, D2K_FOR_SCALAR(S)>
basicVector<N> operator*(S d, const basicVector<N> &v) {
  return d2kMath::base(v) * double(d);
}

template <int N, D2K_FOR_SCALAR(S)>
basicVector<N> operator/(const basicVector<N> &v, S d) {
  return d2kMath::base(v) / double(d);
}

/// returns v/abs(v)
template <int N>
basicVector<N> normalize(const basicVector<N> &v) {
  return v / abs(v);
}

/// r = v1 + v2
template <int N, int M, int K>
basicVector<N> &vadd(basicVector<N> &r, const basicVector<M> &v1,
                     const basicVector<K> &v2) {
  r = d2kMath::base(v1) + d2kMath::base(v2);
  return r;
}

/// r = v1 - v2
template <int N, int M, int K>
basicVector<N> &vsub(basicVector<N> &r, const basicVector<M> &v1,
                     const basicVector<K> &v2) {
  r = d2kMath::base(v1) - d2kMath::base(v2);
  return r;
}

/// element multiplication (i.e. r(i) = v1(i)*v2(i))
template <int N, int M, int K>
basicVector<N> &vmult(basicVector<N> &r, const basicVector<M> &v1,
                      const basicVector<K> &v2) {
  r = v1.cwiseProduct(v2);
  return r;
}

/// element division (i.e. r(i) = v1(i)/v2(i))
template <int N, int M, int K>
basicVector<N> &vdiv(basicVector<N> &r, const basicVector<M> &v1,
                     const basicVector<K> &v2) {
  r = v1.cwiseQuotient(v2);
  return r;
}

//######################################################################
//
// functions and operators for quaternions
//
//######################################################################

inline triple::triple(const quaternion &q) : Base(q.vec()) {}

inline double abs(const quaternion &q) { return q.norm(); }

inline double sqr(const quaternion &q) { return q.squaredNorm(); }

inline quaternion operator+(const quaternion &q1, const quaternion &q2) {
  return Eigen::Quaterniond(q1.coeffs() + q2.coeffs());
}

inline quaternion operator-(const quaternion &q1, const quaternion &q2) {
  return Eigen::Quaterniond(q1.coeffs() - q2.coeffs());
}

inline quaternion operator*(const quaternion &q1, const quaternion &q2) {
  return d2kMath::base(q1) * d2kMath::base(q2);
}

/// product with the quaternion (0, t)
inline quaternion operator*(const quaternion &q, const triple &t) {
  return q * quaternion(0, t);
}

/// product with the quaternion (0, t)
inline quaternion operator*(const triple &t, const quaternion &q) {
  return quaternion(0, t) * q;
}

inline quaternion operator*(const quaternion &q, double d) {
  return Eigen::Quaterniond(q.coeffs() * d);
}

inline quaternion operator*(double d, const quaternion &q) { return q * d; }

inline quaternion operator/(const quaternion &q, double d) {
  return Eigen::Quaterniond(q.coeffs() / d);
}

inline quaternion normalize(const quaternion &q) { return q / abs(q); }

template <int R, int C>
quaternion::quaternion(const basicMatrix<R, C> &m) {
  if (m.nrows() != m.ncols() || (m.nrows() != 3 && m.nrows() != 4)) {
    logError("quaternion::quaternion(const matrix &m)");
    logPrintf("matrix must be 3x3 or 4x4\n");
    logPrintf("(size = %dx%d)\n", m.nrows(), m.ncols());
  }
  setRotation(m.template topLeftCorner<3, 3>());
}

inline quaternion::quaternion(const tmatrix &m) {
  setRotation(m.topLeftCorner<3, 3>());
}

//######################################################################
//
// functions and operators for matrices
//
//######################################################################

template <int R, int C>
int basicMatrix<R, C>::compose(double rx, double ry, double rz) {
  Base::operator=(tmatrix(rx, ry, rz, 0, 0, 0).topLeftCorner<3, 3>());
  return 1;
}

template <int R, int C>
int basicMatrix<R, C>::decompose(double &rx, double &ry, double &rz) const {
  if (nrows() != 3 || ncols() != 3) {
    logError("matrix::decompose");
    logPrintf("  matrix is %d x %d, but must be 3x3 for this function\n",
              nrows(), ncols());
    return 0;
  }
  triple t;
  tmatrix m;
  m = *this;
  m.decompose(rx, ry, rz, t(0), t(1), t(2));
  return 1;
}

template <int R, int C>
basicMatrix<R, C> &basicMatrix<R, C>::operator=(const tmatrix &src) {
  if (nrows() == 3 && ncols() == 3) {
    Base::operator=(src.template topLeftCorner<3, 3>());
  } else if constexpr (R == Eigen::Dynamic) {
    Base::operator=(d2kMath::base(src));
  }
  return *this;
}

/// puts the transpose of src into dest, and returns a reference to dest
template <int R, int C, int R2, int C2>
basicMatrix<R, C> &transpose(basicMatrix<R, C> &dest,
                             const basicMatrix<R2, C2> &src) {
  dest = d2kMath::base(src).transpose();
  return dest;
}

/// returns the transpose of src
template <int R, int C>
basicMatrix<C, R> transpose(const basicMatrix<R, C> &src) {
  return d2kMath::base(src).transpose();
}
inline tmatrix transpose(const tmatrix &src) {
  return static_cast<const tmatrix::Base &>(src).transpose();
}

template <int R, int C, int R2, int C2>
basicMatrix<R, C> operator+(const basicMatrix<R, C> &m1,
                            const basicMatrix<R2, C2> &m2) {
  return d2kMath::base(m1) + d2kMath::base(m2);
}

template <int R, int C, int R2, int C2>
basicMatrix<R, C> operator-(const basicMatrix<R, C> &m1,
                            const basicMatrix<R2, C2> &m2) {
  return d2kMath::base(m1) - d2kMath::base(m2);
}

template <int R, int C, D2K_FOR_SCALAR(S)>
basicMatrix<R, C> operator*(const basicMatrix<R, C> &m, S d) {
  return d2kMath::base(m) * double(d);
}

template <int R, int C, D2K_FOR_SCALAR(S)>
basicMatrix<R, C> operator*(S d, const basicMatrix<R, C> &m) {
  return d2kMath::base(m) * double(d);
}

template <int R, int C, int R2, int C2>
basicMatrix<R, C2> operator*(const basicMatrix<R, C> &m1,
                             const basicMatrix<R2, C2> &m2) {
  return d2kMath::base(m1) * d2kMath::base(m2);
}

template <int R, int C, int N>
basicVector<R> operator*(const basicMatrix<R, C> &m, const basicVector<N> &v) {
  return d2kMath::base(m) * d2kMath::base(v);
}

/// vector-matrix multiplication (i.e. transpose(v)*m)
template <int R, int C, int N>
basicVector<C> operator*(const basicVector<N> &v, const basicMatrix<R, C> &m) {
  return d2kMath::base(m).transpose() * d2kMath::base(v);
}

/// matrix-vector multiplication, assuming that m is 3x3
template <int R, int C>
triple operator*(const basicMatrix<R, C> &m, const triple &t) {
  return m.template topLeftCorner<3, 3>() * d2kMath::base(t);
}

/// vector-matrix multiplication, assuming that m is 3x3
template <int R, int C>
triple operator*(const triple &t, const basicMatrix<R, C> &m) {
  return m.template topLeftCorner<3, 3>().transpose() * d2kMath::base(t);
}

/// compares the elements, with a tolerance of MATRIX_TOL
template <int R, int C, int R2, int C2>
bool operator==(const basicMatrix<R, C> &a, const basicMatrix<R2, C2> &b) {
  return a.rows() == b.rows() && a.cols() == b.cols() &&
         ((a.array() - b.array()).abs() <= MATRIX_TOL).all();
}

template <int R, int C, int R2, int C2>
bool operator!=(const basicMatrix<R, C> &a, const basicMatrix<R2, C2> &b) {
  return !(a == b);
}

/// computes result = a*b.  result must not be a or b.
template <int R, int C, typename A, typename B>
int mmult(basicMatrix<R, C> &result, const Eigen::MatrixBase<A> &a,
          const Eigen::MatrixBase<B> &b) {
  result.noalias() = a * b;
  return 1;
}

/** computes result = a*b, except for the rows and columns of the result where
 * ignoredR or ignoredC is set.  result must not be a or b.
 */
int mmult(matrix &result, const matrix &a, const matrix &b, const int *ignoredR,
          const int *ignoredC);

/// computes result = A*transpose(B).  result must not be A or B.
template <int R, int C, typename Derived1, typename Derived2>
int mmultTranspose(basicMatrix<R, C> &result,
                   const Eigen::MatrixBase<Derived1> &A,
                   const Eigen::MatrixBase<Derived2> &B) {
  result.noalias() = A * B.transpose();
  return 1;
}

/// multiplies M by the diagonal matrix with the elements of D
template <int R, int C, int N>
int diagMatrixMult(basicMatrix<R, C> &M, const basicVector<N> &D) {
  M.array().rowwise() *= D.transpose().array();
  return 1;
}

/// vector outer product (i.e. result = v1*transpose(v2))
template <int R, int C, typename Derived1, typename Derived2>
int outerProduct(basicMatrix<R, C> &result,
                 const Eigen::MatrixBase<Derived1> &v1,
                 const Eigen::MatrixBase<Derived2> &v2) {
  result.noalias() = v1 * v2.transpose();
  return 1;
}

/** Copies src to dest without the rows and columns where unused is non-zero.
 * If numUnused is less than 0, then dest is resized and numUnused is set to
 * the number of these rows. */
int eliminateUnusedDims(matrix &dest, const matrix &src, const int *unused,
                        int &numUnused);

/** Copies src to the rows and columns of dest where unused is zero, and sets
 * the others to zero. */
int restoreUnusedDims(matrix &dest, const matrix &src, const int *unused);

/** Computes the inverse of m, without the rows and columns where unused is
 * non-zero; these are zero in the result.
 * @param verbose 0 if a singular matrix is not an error for the caller
 * @return 1, or 0 if a pivot is not greater than singTol
 */
int inverse(matrix &result, const matrix &m, const int *unused = NULL,
            double *det = NULL, double singTol = MATRIX_TOL, int verbose = 1);

/// like above, for matrices of a fixed size
template <int N>
int inverse(basicMatrix<N, N> &result, const basicMatrix<N, N> &m,
            double singTol = MATRIX_TOL) {
  const Eigen::PartialPivLU<typename basicMatrix<N, N>::Base> lu(m);
  if (!(lu.matrixLU().diagonal().cwiseAbs().minCoeff() > singTol)) {
    logError("inverse");
    logPrintf("  matrix is not invertible.\n");
    return 0;
  }
  result = lu.inverse();
  return 1;
}

/** homogeneous matrix multiplication.  t's w coordinate is assumed
 * to be 1. */
inline triple operator*(const tmatrix &m, const triple &t) {
  return m.topLeftCorner<3, 3>() * d2kMath::base(t) + m.topRightCorner<3, 1>();
}

inline tmatrix operator*(const tmatrix &m1, const tmatrix &m2) {
  return d2kMath::base(m1) * d2kMath::base(m2);
}

//@}
#endif /* INCmatrix_h */
