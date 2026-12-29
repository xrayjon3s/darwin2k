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
#ifdef D2K_INTERNAL
#include <log.h>
#include <systemIncs.h>
#else
#include <darwin2k/log.h>
#include <darwin2k/systemIncs.h>
#endif

// FINISH - doc++ bug somewhere

//######################################################################
/** @name matrix.h
 * @memo Matrix, vector, triple, and quaternion routines.
 * @doc This header file contains class declarations and inline functions
 * for matrix, vector, triple, and quaternion classes.
 * <br>
 * matrix::inverse
 * code was taken from Andrew Wilmott's (ajw@cs.cmu.edu)
 * SVL library.  See the
 * <a href="http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html">
 * SVL homepage</a> for more information.
 */
//######################################################################

//@{
class tmatrix;
class quaternion;
class vector;
class triple;
class matrix;

#define VECTOR_SPACE 6
#define MATRIX_TOL 1e-9
#define MATRIX_SPACE 16
#define USE_MATRIX_CHECKS 0

/** class for representing cartesian 3-space positions and directions.
 */
class triple {
 public:
  /// x, y, and z components
  double v[3];

  /// constructor
  triple(void);

  /// constructor for zero triples (e.g. [0, 0, 0]).  The argument must be 0.
  triple(int zero);

  /// constructor for zero triples (e.g. [0, 0, 0]).  The argument must be 0.
  triple(double zero);

  /// constructor
  triple(double x, double y, double z);

  /// constructor.  v must have 3 elements.
  triple(const vector &v);

  /// constructor.  q.r is ignored
  triple(const quaternion &q);

  /// normalizes the triple
  void normalize(void);

  /// negates the triple
  void negate(void);

  /// prints to a file
  void print(FILE *fp) const;

  /// @name member overloaded operators
  //@{

  /// returns the i'th element
  inline double &operator()(int i) { return v[i]; }

  /// returns the i'th element
  inline const double &operator()(int i) const { return v[i]; }

  /// assignment operator
  triple &operator=(const triple &v);

  /// assignment operator.  d must be 0.
  triple &operator=(double d);

  /// addition operator
  triple &operator+=(const triple &v);

  /// subtraction operator
  triple &operator-=(const triple &v);

  /// scalar multiplication
  triple &operator*=(double d);

  /// scalar division
  triple &operator/=(double d);

  //@}

  friend double abs(const triple &v);
  friend double sqr(const triple &v);
  friend triple normalize(const triple &v);
  friend double crossz(const triple &t1, const triple &t2);
  friend triple operator-(const triple &v);
  friend triple operator+(const triple &v1, const triple &v2);
  friend triple operator-(const triple &v1, const triple &v2);
  friend triple operator^(const triple &v1, const triple &v2);
  friend double operator*(const triple &v1, const triple &v2);
  friend triple operator*(const triple &v, double d);
  friend triple operator*(double d, const triple &v);
  friend triple operator/(const triple &v, double d);
  friend triple operator*(const matrix &m, const triple &t);
  friend triple operator*(const triple &t, const matrix &m);
  friend triple operator*(const tmatrix &m, const triple &t);
  friend triple &vadd(triple &r, const triple &v1, const triple &v2);
  friend triple &vsub(triple &r, const triple &v1, const triple &v2);
  friend triple &vcross(triple &r, const triple &v1, const triple &v2);
  friend int outerProduct(matrix &result, const triple &v1, const triple &v2);
  friend triple &vmult(triple &r, const triple &v1, const triple &v2);
  friend triple &vdiv(triple &r, const triple &v1, const triple &v2);
};

/** Class for arbitrary-length vectors.  Vectors have a small amount
 * of storage space (determined by the constant VECTOR_SPACE) so that
 * small vectors do not require dynamic memory.
 */
class vector {
  friend class matrix;
  friend class triple;

  double arr[VECTOR_SPACE];
  int n;
  int useArr;
  double *ptr;

 public:
  /// constructor for zero-length (uninitialized) vectors
  vector(void);

  /// constructor for a vector of length n
  vector(int n);

  /// consructor for a vector of length n, with elements given by data
  vector(int n, const double *data);

  /// constructor for a 3-vector with the given elements
  vector(const double f[3]);

  /// constructor for a 3-vector equal to t
  vector(const triple &t);

  /// constructor for a 6-vector representing a spatial vector
  vector(const triple &r, const triple &l);

  /// copy constructor
  vector(const vector &v);

  /// destructor
  ~vector(void);

  /// returns the size of the vector
  inline int size(void) const { return n; }

  /// resizes the vector, destroying existing contents
  void resize(int newsize);

  /// normalizes the vector so that it is unit-length
  void normalize(void);

  /// negates the vector
  void negate(void);

  /// sets the vector to the given spatial vector
  void setSV(const triple &r, const triple &l);

  /// gets the spatial vector transpose
  void getSVTranspose(vector &v);

  /// prints the vector to a file
  void print(FILE *fp) const;

  /// sets the vector's elements to the values pointed to by d
  inline void set(const double *d);

  /// sets v.n elements of the vector to v, starting at element n0
  inline void setSlice(const vector &v, int n0);

  /// sets len elements of the vector to v, starting at element n0
  inline void setSlice(const double *d, int n0, int len);

  /// copies v.n elements (starting at n0) into v
  inline void getSlice(int n0, vector &v);

  /// copies len elements (starting at n0) into d
  inline void getSlice(int n0, int len, double *d);

  /// returns a pointer to the vector's elements
  inline double *elem(void) { return ptr; }

  /// returns a pointer to the vector's elements
  inline const double *elem(void) const { return ptr; }

  /// returns a pointer to the vector's i'th element
  inline double *addr(int i) { return ptr + i; }

  /// returns a pointer to the vector's elements
  inline const double *addr(int i) const { return ptr + i; }

  /// returns a reference to the i'th element
  inline double &elem(int i) { return ptr[i]; }

  /// returns a reference to the i'th element
  inline const double &elem(int i) const { return ptr[i]; }

  /// @name member overloaded operators
  //@{

  /// returns a reference to the i'th element
  inline double &operator()(int i) { return ptr[i]; }

  /// returns a reference to the i'th element
  inline const double &operator()(int i) const { return ptr[i]; }

  /// assignment operator
  vector &operator=(const vector &v);

  /** assignment operator.  d must be 0, and all entries of the vector
   * are zeroed */
  vector &operator=(double d);

  /// addition operator
  vector &operator+=(const vector &v);

  /// subtraction operator
  vector &operator-=(const vector &v);

  /// multiplication operator
  vector &operator*=(double d);

  /// division operator
  vector &operator/=(double d);
  //@}

  /// @name Friend functions and overloaded operators
  //@{

  /// returns the magnitude of the vector
  friend double abs(const vector &v);

  /// returns the square of the vector's magnitude
  friend double sqr(const vector &v);

  /// returns v/abs(v)
  friend vector normalize(const vector &v);

  /// negation operator
  friend vector operator-(const vector &v);

  /// addition operator
  friend vector operator+(const vector &v1, const vector &v2);

  /// scalar division operator
  inline friend vector operator/(const vector &v, double d);

  /// subtraction operator
  friend vector operator-(const vector &v1, const vector &v2);

  /// vector cross product, assuming v1 and v2 are 3-vectors
  friend triple operator^(const vector &v1, const vector &v2);

  /// scalar multiplication
  friend vector operator*(const vector &v, double d);

  /// scalar multiplication
  friend vector operator*(double d, const vector &v);

  /// dot product
  friend double operator*(const vector &v1, const vector &v2);

  /** matrix-vector multiplication (i.e. m*v).  m must have number of columns
   * equal to the number of elements in v. */
  friend vector operator*(const matrix &m, const vector &v);

  /** vector-matrix multiplication (i.e. transpose(v)*m).  m must have
   * number of columns equal to the number of elements in v. */
  friend vector operator*(const vector &v, const matrix &m);

  /// vector addition
  friend vector &vadd(vector &r, const vector &v1, const vector &v2);

  /// vector subtraction
  friend vector &vsub(vector &r, const vector &v1, const vector &v2);

  /// cross-product, assuming v1 and v2 are of size 3
  friend triple &vcross(triple &r, const vector &v1, const vector &v2);

  /// element multiplication (i.e. r(i) = v1(i)*v2(i)
  friend vector &vmult(vector &r, const vector &v1, const vector &v2);

  /// element division (i.e. r(i) = v1(i)*v2(i)
  friend vector &vdiv(vector &r, const vector &v1, const vector &v2);

  /// vector outer product (i.e. result = v1*transpose(v2))
  friend int outerProduct(matrix &result, const vector &v1, const vector &v2);
  //@}
};

/** Quaternion class.  If you're not familiar with quaternions, their
 * key properties are: <ul>
 * <li> They're basically the 4-dimensional equivalent of complex
 * numbers
 * <li> They consist of a scalar component 'r' and three vector components
 * 'i', 'j', and 'k'.
 * <li> They're very handy for representing orientations (or, equivalently,
 * rotations)
 * <li> Quaternions should be normalized (i.e. r*r + i*i + j*j + k*k = 1)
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
class quaternion {
 public:
  /// scalar component
  double r;

  /// 1st vector component
  double i;

  /// 2nd vector component
  double j;

  /// 3rd vector component
  double k;

  /** constructs a quaternion equal to (1, 0, 0, 0), which represents
   * a zero rotation */
  inline quaternion(void) {
    r = 1;
    i = j = k = 0;
  }

  /** constructs a quaternion equal to (1, 0, 0, 0), which represents
   * a zero rotation */
  quaternion(int zero);

  /** constructs a quaternion corresponding to a rotation matrix.
   * NOTE: m must be 3x3 or 4x4 (in which case only the upper-left 3x3
   * block is used), and must represent a valid rotation.
   */
  quaternion(const matrix &m);
  /// constructs a quaternion corresponding to t's rotation component.
  quaternion(const tmatrix &m);

  /// constructs a quaternion
  inline quaternion(double d, const triple &t) {
    r = d;
    i = t(0);
    j = t(1);
    k = t(2);
  }

  /// constructs a quaternion with the supplied components
  inline quaternion(double R, double I, double J, double K) {
    r = R;
    i = I;
    j = J;
    k = K;
  }

  /// normalizes the quaternion
  void normalize(void);

  /// @name member overloaded operators
  //@{
  /// sets the quaternion to the zero rotation
  quaternion &operator=(int zero);

  /** sets q to the rotation represented by m.  m must be 3x3 or 4x4
   * (in which case only the upper 3x3 block is used) and must represent
   * a valid rotation. */
  quaternion &operator=(const matrix &m);

  /// sets q to the rotation component of m
  quaternion &operator=(const tmatrix &m);

  /// assignment operator
  quaternion &operator=(const quaternion &q);

  /// scalar multiplication
  quaternion &operator*=(double d);

  /// scalar division
  quaternion &operator/=(double d);

  /// returns the negatino of the quaternion
  quaternion operator-(void) const;

  /// returns the complement of the quaternion
  quaternion operator~(void) const;
  //@}

  friend quaternion normalize(const quaternion &q);
  friend quaternion operator+(const quaternion &q1, const quaternion &q2);
  friend quaternion operator-(const quaternion &q1, const quaternion &q2);
  friend quaternion operator*(const quaternion &q1, const quaternion &q2);
  friend quaternion operator*(const quaternion &q, const triple &t);
  friend quaternion operator*(const triple &t, const quaternion &q);
  friend quaternion operator*(const quaternion &q, double d);
  friend quaternion operator*(double d, const quaternion &q);
  friend quaternion operator/(const quaternion &q, double d);
  friend double abs(const quaternion &q);
  friend double sqr(const quaternion &q);
};

/** generic matrix class.  Matrix elements are stored in row-major form
 * (i.e. the first element in a matrix's array is for (row=0, col=0), the
 * second element in the array is for (row=0, col=1), and so on.  Each
 * matrix has a small amount of storage (determined by the constant
 * MATRIX_SPACE) so that small matrices do not require calls to new and
 * delete.  Larger matrices allocate and deallocate dynamic memory.
 */
class matrix {
  friend class tmatrix;
  friend class triple;
  friend class vector;
  friend class quaternion;

  double arr[MATRIX_SPACE];
  int nr, nc;
  int useArr;
  double *ptr;

 public:
  /// constructs an uninitialized matrix
  matrix(void);

  /// constructs an NxN matrix but does not initialize its elements
  matrix(int N);

  /// constructs an Nr x Nc matrix and sets the elements to 0 if clear is 1
  matrix(int Nr, int Nc, int clear = 1);

  /** constructs an Nr x Nc matrix and sets its elements to the values
   * pointed to by data.  Data must hold Nr x Nc elements in row-major
   * form.
   */
  matrix(int Nr, int Nc, const double *data);
  /// copy constructor
  matrix(const matrix &other);

  /// copy constructor
  matrix(const tmatrix &tm);

  /** constructor for a 3x3 matrix corresponding to the rotation represented
   * by q.
   */
  matrix(const quaternion &q);

  /// destructor
  ~matrix(void);

  /// returns an N x N identity matrix
  static matrix identity(int N);

  /// returns the number of rows in the matrix
  inline int nrows(void) const { return nr; }

  /// returns the number of columns in the matrix
  inline int ncols(void) const { return nc; }

  /// returns a reference to element (r, c)
  inline double &operator()(int r, int c) { return ptr[r * nc + c]; }

  /// returns a reference to element (r, c)
  inline double &elem(int r, int c) { return ptr[r * nc + c]; }

  /// returns a reference to i'th element
  inline double &elem(int i) { return ptr[i]; }

  /** returns a pointer to the matrix's storage space.  Note that this
   * space may either be part of the matrix's internal space, or may
   * be dynamically allocated. */
  inline double *elem(void) { return ptr; }

  /// returns a pointer to the element at (r, c)
  inline double *addr(int r, int c) { return ptr + r * nc + c; }

  /// returns a pointer to the first element in the indicated row
  inline double *rowAddr(int row) { return ptr + nc * row; }

  inline const double &operator()(int r, int c) const {
    return ptr[r * nc + c];
  }
  inline double elem(int r, int c) const { return ptr[r * nc + c]; }
  inline double elem(int i) const { return ptr[i]; }
  inline const double *elem(void) const { return ptr; }
  inline const double *addr(int r, int c) const { return ptr + r * nc + c; }
  inline const double *rowAddr(int row) const { return ptr + nc * row; }

  /// returns non-zero if the matrix is square, 0 if not
  inline int isSquare(void) const { return nr == nc; }

  /** resizes a matrix.  if the current size is not equal to the new
   * size, then the contents of the matrix will likely be lost.
   */
  void resize(int newRows, int newCols);

  /** sets the matrix to the identity matrix, maintaining current dimensions
   * and <em>assuming the matrix is square</em>
   */
  matrix &makeIdentity(void);

  /// prints the matrix to a file
  void print(FILE *fp) const;

  /// @name Row, column, and block operations
  //@{

  /// copies the r'th row into data
  inline void getRow(int r, double *data) const;

  /// copies the r'th row into v; assumes v has sufficient space
  inline void getRow(int r, vector &v) const;

  /// copies the c'th col into data
  inline void getCol(int c, double *data) const;

  /// copies the c'th col into v; assumes v has sufficient space
  inline void getCol(int c, vector &v) const;

  /// sets the r'th row to the elements pointed to by data
  inline void setRow(int r, const double *data);

  /// sets the r'th row to zero
  inline void clearRow(int r);

  /// sets the c'th column to zero
  inline void clearColumn(int c);

  /** Sets part of a row to the supplied values.  'size' entries starting
   * at column 'c0' in row 'r' are set to the values pointed to by 'data'.
   */
  inline void setSubRow(int r, int c0, int size, const double *data);

  /// sets the c'th column to the elements pointed to by data
  inline void setColumn(int c, const double *data);

  /** Sets part of a column to the supplied values.  'size' entries starting
   * at row 'r0' in column 'c' are set to the values pointed to by 'data'.
   */
  inline void setSubColumn(int c, int r0, int size, const double *data);

  /// sets the sub-block starting at (r, c) to subM
  void setBlock(const matrix &subM, int r, int c);

  /** copies the block ([mr0..mr1], [mc0..mc1]) into M starting at
   * (destr, destc).
   */
  void copyBlock(const matrix &M, int destr, int destc, int mr0, int mc0,
                 int mr1, int mc1);

  /// sets an nr by nc block (starting at (r, c)) to zero
  void clearBlock(int r, int c, int nr, int nc);
  //@}

  /** composes a 3x3 rotation matrix.  The matrix is equivalent to
   * the product of three rotation matrices: rotZ(rz)*rotX(rx)*rotY(ry)
   * where rotZ(rz) indicates a rotation about z by rz.
   */
  int compose(double rx, double ry, double rz);

  /** decomposes a 3x3 rotation matrix into the rotation angles
   * as specified by matrix::compose.  The matrix must be 3x3.
   */
  int decompose(double &rx, double &ry, double &rz);

  /** transposes the matrix.  Note that if the matrix is not square,
   * some dynamic is temporarily allocated to use as a workspace.
   * If you are concerned about performance, use the two-argument
   * friend function transpose().
   */
  void transpose(void);

  /// negates all elements in the matrix
  void negate(void);

  /** sets a matrix to either the zero matrix or the identity matrix.
   *  If zeroOrOne is 0, then the matrix will be zeroed; otherwise, it
   * will be set to the identity matrix <em>assuming the matrix is
   * square</em>.
   */
  matrix &operator=(int zeroOrOne);

  /// assignment operator
  matrix &operator=(const matrix &src);

  /** assignment operator.  Creates a 4x4 matrix with elements equal to those
   * of src
   */
  matrix &operator=(const tmatrix &src);
  /** assignment operator.  Creates a 3x3 matrix corresponding to the
   * rotation represented by q.
   */
  matrix &operator=(const quaternion &q);

  /// scalar multiplication operator
  matrix &operator*=(double d);

  /// scalar division operator
  matrix &operator/=(double d);

  /// matrix multiplication operator; computes (*this)*src
  matrix &operator*=(const matrix &src);

  /// addition operator
  matrix &operator+=(const matrix &src);

  /// subtraction operator
  matrix &operator-=(const matrix &src);

  /// @name Friend functions and operators
  //@{
  /// puts the transpose of src into dest, and returns a reference to dest
  friend matrix &transpose(matrix &dest, const matrix &src);

  /** returns the transpose of src.  Note that this may cause a lot of
   * dynamic and/or stack space to be allocated and deallocated; if you
   * are worried about performance, use the two-argument transpose()
   * function.
   */
  friend matrix transpose(const matrix &src);

  friend int eliminateUnusedDims(matrix &dest, const matrix &src,
                                 const int *unused, int &numUnused);

  friend int restoreUnusedDims(matrix &dest, const matrix &src,
                               const int *unused);

  /// addition operator
  friend matrix operator+(matrix &m1, matrix &m2);

  /// subtraction operator
  friend matrix operator-(matrix &m1, matrix &m2);

  /// scalar multiplication operator
  friend matrix operator*(const matrix &m, double d);

  /// scalar multiplication operator
  friend matrix operator*(double d, const matrix &m);

  /** matrix-vector multiplication (i.e. m*v).  m must have number of columns
   * equal to the number of elements in v. */
  friend vector operator*(const matrix &m, const vector &v);

  /** vector-matrix multiplication (i.e. transpose(v)*m).  m must have
   * number of columns equal to the number of elements in v. */
  friend vector operator*(const vector &v, const matrix &m);

  /// matrix-triple multiplication (i.e. m*t).  m must be 3x3.
  friend triple operator*(const matrix &m, const triple &t);

  /// triple-matrix multiplication (i.e. transpose(t)*m).  m must be 3x3.
  friend triple operator*(const triple &t, const matrix &m);

  /** equality operator.  Returns 1 if corresponding elements in a and b
   * differ by no more than MATRIX_TOL. */
  friend int operator==(const matrix &a, const matrix &b);

  /** inequality operator.  Returns 1 if corresponding elements in a and b
   * differ by more than MATRIX_TOL. */
  friend int operator!=(const matrix &a, const matrix &b) { return !(a == b); }

  /** matrix multiplication operator.  Note that this returns a temporary
   * matrix, so if you're worried about performance then you should use
   * mmult() instead. */
  friend matrix operator*(const matrix &m1, const matrix &m2);

  /// computes result = a*b
  friend int mmult(matrix &result, const matrix &a, const matrix &b);

  /** computes result = a*b, treating the rows of a and columns of b
   * indicated by ignoredRows and ignoredColumns, respectively, as 0.
   */
  friend int mmult(matrix &result, const matrix &a, const matrix &b,
                   int *ignoredR, int *ignoredC);

  /// computes result = A*transpose(B)
  friend int mmultTranspose(matrix &result, const matrix &A, const matrix &B);

  /// multiplies M by the diagonal matrix represented by D
  friend int diagMatrixMult(matrix &M, const vector &D);

  /// computes the outer product of v1 and v2 (i.e. v1*transpose(v2))
  friend int outerProduct(matrix &result, const vector &v1, const vector &v2);

  /// computes the outer product of v1 and v2 (i.e. v1*transpose(v2))
  friend int outerProduct(matrix &result, const triple &v1, const triple &v2);

  /** Computes the inverse of a matrix.
   * inverse() code adapted from Andrew Wilmott's (ajw@cs.cmu.edu)
   * SVL library
   * http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html#VL
   */
  friend int inverse(matrix &result, const matrix &m, const int *unused,
                     double *det, double singTol);
  //@}
};

matrix &transpose(matrix &dest, const matrix &src);
matrix transpose(const matrix &src);
int inverse(matrix &result, const matrix &m, const int *unused = NULL,
            double *det = NULL, double singTol = MATRIX_TOL);

/**
 * The tmatrix is a representation of a subset of 4x4 homogeneous
 * transformation matrices.  Currently, only rotation and translation
 * transformations are supported.  Scaling and skewing are not allowed
 * because of difficulties they pose to the operations of inversion and
 * decomposition.  It is also anticipated that they will not be of
 * tremendous utility in this application.  It is possible to construct
 * scaling and skewing matrices using the array constructors, but the
 * invert() and decompose() functions will not work properly.  This is
 * discouraged.
 */

class tmatrix {
 public:
  /// the tmatrix's elements, stored in row-major format
  double m[16];

  /// enumerated type used for indicating an axis
  enum axis { x, y, z };

  /// enumerated type used for indicating a transformation type
  enum transformation { translate, rpy };

  /// the identity tmatrix
  static tmatrix identity;

  /// constructor for an identity tmatrix
  tmatrix(void);

  /// constructor for a tmatrix with the supplied elements
  tmatrix(const double d[16]);

  /// constructor for a tmatrix with the supplied elements
  tmatrix(const float f[16]);

  /** constructor for a tmatrix representing a rotation of 'd' radians about
   * the indicated axis. */
  tmatrix(axis a, double d);

  /** constructor for a tmatrix corresponding to the rotation represented by
   * q
   */
  tmatrix(const quaternion &q);

  /** constructor for a tmatrix corresponding to the rotation represented by
   * 'q', followed by a translation of 't'
   */
  tmatrix(const quaternion &q, const triple &t);

  /** constructor for a tmatrix corresponding to either a rotation or
   * translation.  if 't' is tmatrix::rpy, a transformation tmatrix is
   * constructed equivalent to rot(z, d1)*rot(x, d2)*rot(y, d3) where
   * rot(u, v) specifies a rotation of v radians about the
   * axis u.  if mode is tmatrix::translate, then a translation tmatrix
   * with tx = d1, ty = d2, and tz = d3 is constructed.
   */
  tmatrix(transformation t, double x, double y, double z);

  /** constructor for a tmatrix equivalent to
   * tmatrix(tmatrix::rpy, roll, pitch, yaw) multiplied by
   * tmatrix(tmatrix::translate, xtrans, ytrans, ztrans). */
  tmatrix(double rx, double ry, double rz, double xtrans, double ytrans,
          double ztrans);

  /// sets the tmatrix's elements to the supplied values
  void set(double d[16]);

  /// sets the tmatrix's elements to the supplied values
  void set(float f[16]);

  /// returns a reference to the element at (r, c)
  inline double &operator()(int r, int c) { return m[(r << 2) + c]; }

  /// returns a pointer to the i'th row
  inline double *operator[](const int i) { return &m[i << 2]; }

  /// returns a pointer to the tmatrix's array
  inline operator double *(void) { return m; }

  inline const double *operator[](const int i) const { return &m[i << 2]; }
  inline operator const double *(void) const { return (const double *)m; }
  inline double operator()(int r, int c) const { return m[(r << 2) + c]; }

  /** computes the inverse of the tmatrix and stores it in m, <em>assuming
   * the tmatrix is composed purely of rotations and translations</em>
   */
  void getInverse(tmatrix &m);

  /** inverts the tmatrix, <em>assuming the tmatrix is composed purely of
   * rotations and translations</em>
   */
  void invert(void);

  /** decomposes a 3x3 rotation matrix into the rotation angles
   * as specified by matrix::compose.  The matrix must be 3x3.
   */
  void decompose(double &rx, double &ry, double &rz, double &xtrans,
                 double &ytrans, double &ztrans) const;

  /// decomposes the tmatrix into its rotation and translation components
  void decompose(matrix &r, triple &t);

  /// copies the matrix to the supplied storage
  void dump(double d[16]) const;

  /// copies the matrix elements to the supplied storage
  void dump(float f[16]) const;

  /// prints the matrix to a file in a human-readable format
  void print(FILE *fp) const;

  /** prints the matrix to a file in a format readable by read().  <em>NOTE:
   * some loss of precision may occur!</em> */
  void write(FILE *outfile) const;

  /** reads a matrix from a file in a format produced by write(). <em>NOTE:
   * some loss of precision may occur!</em> */
  int read(FILE *infile);

  /// returns the transpose of the tmatrix in d.
  void getTranspose(double d[16]);

  /// returns the transpose of the tmatrix in d
  void getTranspose(float f[16]);

  /// returns the inverse of m
  static tmatrix inverse(const tmatrix &m);

  /// returns the determinant of m
  static double determinant(const tmatrix &m);

  /// post-multiplies the current tmatrix by m2 (e.g. *this = (*this)*m2;)
  tmatrix &operator*=(const tmatrix &m2);

  /// assignment operator
  tmatrix &operator=(const tmatrix &tm);

  /** assignment operator.  if m is 3x3, then only the rotation portion
   * of the tmatrix is copied from m and the translation portion is set
   * to zero.  m is not checked to ensure that it represents
   * a valid rigid-body transformation.
   */
  tmatrix &operator=(const matrix &m);

  /** assignment operator.  sets the tmatrix's rotation component to the
   * rotation represented by q, and sets the translation component to 0.
   */
  tmatrix &operator=(const quaternion &q);

  friend tmatrix operator*(const tmatrix &m1, const tmatrix &m2);

  inline triple transformDirection(const triple &dir) const;
  inline void transformDirection(const triple &dir, triple &result) const;
};

//######################################################################
//
// triple inline functions
//
//######################################################################

// triple constructors
// input: none
// output: returns a triple instance with all coordinates equal to
//         zero.
inline triple::triple(void) {
  v[0] = 0.0;
  v[1] = 0.0;
  v[2] = 0.0;
}

inline triple::triple(int zero) {
  if (zero != 0) {
    logError("triple::triple(int zero)\n");
    logPrintf("non-zero constant.\n");
  }
  v[0] = 0.0;
  v[1] = 0.0;
  v[2] = 0.0;
}

inline triple::triple(double zero) {
  if (zero != 0) {
    logError("triple::triple(double zero)\n");
    logPrintf("non-zero constant.\n");
  }
  v[0] = 0.0;
  v[1] = 0.0;
  v[2] = 0.0;
}

// input: three doubles
// output: returns a triple with coordinates (xc, yc, zc)
inline triple::triple(double xc, double yc, double zc) {
  v[0] = xc;
  v[1] = yc;
  v[2] = zc;
}

inline triple::triple(const vector &V) {
#if USE_MATRIX_CHECKS
  if (V.n != 3 && V.n != 0) {
    logError("triple::triple(const vector &)");
    logPrintf("bad vector size %d (should be 3 or 0).\n", V.n);
  }
#endif
  if (V.n == 0)
    bzero(v, 3 * sizeof(double));
  else
    bcopy(V.ptr, v, 3 * sizeof(double));
}

inline triple::triple(const quaternion &q) {
  v[0] = q.i;
  v[1] = q.j;
  v[2] = q.k;
}

inline void triple::normalize(void) {
  double l = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  v[0] /= l;
  v[1] /= l;
  v[2] /= l;
}

// input: a triple
// output: a triple of the same direction but opposite magnitude
inline void triple::negate(void) {
  v[0] = -v[0];
  v[1] = -v[1];
  v[2] = -v[2];
}

// triple Member function overloaded operators
// input: a triple
// side effects: the input triple is added to *this, and this value
//               replaces *this
// output: returns *this
inline triple &triple::operator=(const triple &v2) {
  bcopy(v2.v, v, 3 * sizeof(double));
  return *this;
}

inline triple &triple::operator=(double d) {
  if (d != 0) {
    logError("triple::operator=(double d)");
    logPrintf("  non-zero constant.\n");
  }
  bzero(v, 3 * sizeof(double));
  return *this;
}

// triple Member function overloaded operators
// input: a triple
// side effects: the input triple is added to *this, and this value
//               replaces *this
// output: returns *this
inline triple &triple::operator+=(const triple &v2) {
  v[0] += v2(0);
  v[1] += v2(1);
  v[2] += v2(2);
  return *this;
}

// input: a triple
// side effects: the input triple is subtracted from *this, and this value
//               replaces *this
// output: returns *this
inline triple &triple::operator-=(const triple &v2) {
  v[0] -= v2(0);
  v[1] -= v2(1);
  v[2] -= v2(2);
  return *this;
}

// input: a double
// side effects: *this is multplied by the scalar value of d
// output: returns *this
inline triple &triple::operator*=(double d) {
  v[0] *= d;
  v[1] *= d;
  v[2] *= d;
  return *this;
}

// input: a scalar d
// side effects: the components of *this are divided by the input value
// output: returns *this
// assumptions: d must be nonzero
// on error: returns a zero triple
inline triple &triple::operator/=(double d) {
  v[0] /= d;
  v[1] /= d;
  v[2] /= d;
  return *this;
}

inline void triple::print(FILE *outfile) const {
  fprintf(outfile, "(%f %f %f)", v[0], v[1], v[2]);
}

/// @name triple friend functions
//@{

/// returns the length of a triple
inline double abs(const triple &v) {
  return sqrt(v(0) * v(0) + v(1) * v(1) + v(2) * v(2));
}

/// returns the square of the length of a triple
inline double sqr(const triple &v) {
  return v(0) * v(0) + v(1) * v(1) + v(2) * v(2);
}

/// vector addition
inline triple operator+(const triple &v1, const triple &v2) {
  return triple(v1(0) + v2(0), v1(1) + v2(1), v1(2) + v2(2));
}

/// vector subtraction
inline triple operator-(const triple &v1, const triple &v2) {
  return triple(v1(0) - v2(0), v1(1) - v2(1), v1(2) - v2(2));
}

/// negation operator for triples
inline triple operator-(const triple &v) { return triple(-v(0), -v(1), -v(2)); }

/// dot product
inline double operator*(const triple &v1, const triple &v2) {
  return v1(0) * v2(0) + v1(1) * v2(1) + v1(2) * v2(2);
}

/// cross product
inline triple operator^(const triple &v1, const triple &v2) {
  return triple(v1(1) * v2(2) - v2(1) * v1(2), v1(2) * v2(0) - v2(2) * v1(0),
                v1(0) * v2(1) - v2(0) * v1(1));
}

/// returns the z component of cross(t1, t2)
inline double crossz(const triple &v1, const triple &v2) {
  return v1(0) * v2(1) - v2(0) * v1(1);
}

/// vector addition
inline triple &vadd(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(0) + v2(0);
  res(1) = v1(1) + v2(1);
  res(2) = v1(2) + v2(2);
  return res;
}

/// vector subtraction
inline triple &vsub(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(0) - v2(0);
  res(1) = v1(1) - v2(1);
  res(2) = v1(2) - v2(2);
  return res;
}

/// cross-product
inline triple &vcross(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(1) * v2(2) - v2(1) * v1(2);
  res(1) = v1(2) * v2(0) - v2(2) * v1(0);
  res(2) = v1(0) * v2(1) - v2(0) * v1(1);
  return res;
}

/// element multiplication
inline triple &vmult(triple &r, const triple &v1, const triple &v2) {
  r(0) = v1(0) * v2(0);
  r(1) = v1(1) * v2(1);
  r(2) = v1(2) * v2(2);

  return r;
}

/// element division
inline triple &vdiv(triple &r, const triple &v1, const triple &v2) {
  r(0) = v1(0) / v2(0);
  r(1) = v1(1) / v2(1);
  r(2) = v1(2) / v2(2);

  return r;
}

/// scalar multiplication
inline triple operator*(const triple &v, double d) {
  return triple(v(0) * d, v(1) * d, v(2) * d);
}

/// scalar multiplication
inline triple operator*(double d, const triple &v) {
  return triple(v(0) * d, v(1) * d, v(2) * d);
}

/// scalar division
inline triple operator/(const triple &v, double d) {
  return triple(v(0) / d, v(1) / d, v(2) / d);
}

/// returns a v/abs(v)
inline triple normalize(const triple &v) {
  double l = abs(v);
  return v / l;
}

/// matrix multiplication, returning m*t.  m must be 3x3
triple operator*(const matrix &m, const triple &t);

/// matrix multiplication, returning transpose(t)*m.  m must be 3x3
triple operator*(const triple &t, const matrix &m);

/// outer product
int outerProduct(matrix &result, const triple &v1, const triple &v2);

//@}

//######################################################################
//
// vector inline functions
//
//######################################################################

// vector constructors
// input: none
// output: returns a vector instance with all coordinates equal to
//         zero.
inline vector::vector(void) {
  n = 0;
  ptr = arr;
  useArr = 1;
}

// input: triple
// output: returns a vector instance with all coordinates equal to
//         zero.
inline vector::vector(const triple &t) {
  n = 3;
  useArr = 1;
  ptr = arr;
  arr[0] = t.v[0];
  arr[1] = t.v[1];
  arr[2] = t.v[2];
}

inline vector::vector(const triple &r, const triple &l) {
  n = 6;
  useArr = 1;
  ptr = arr;
  arr[0] = r(0);
  arr[1] = r(1);
  arr[2] = r(2);
  arr[3] = l(0);
  arr[4] = l(1);
  arr[5] = l(2);
}

inline vector::vector(const vector &v) {
  n = v.n;
  if (n <= VECTOR_SPACE) {
    ptr = arr;
    useArr = 1;
  } else {
    ptr = new double[n];
    useArr = 0;
  }
  if (n) bcopy(v.ptr, ptr, n * sizeof(double));
}

// input: n - dimension of vector; data - entries (or NULL if 0)
// output: returns a vector with coordinates (xc, yc, zc)
inline vector::vector(int N, const double *data) {
  n = N;
  if (n <= VECTOR_SPACE) {
    ptr = arr;
    useArr = 1;
    if (data)
      bcopy(data, arr, n * sizeof(double));
    else
      bzero(arr, n * sizeof(double));
  } else {
    ptr = new double[n];
    useArr = 0;
    if (data)
      bcopy(data, ptr, n * sizeof(double));
    else
      bzero(ptr, n * sizeof(double));
  }
}

// input: int n
// output: a new vector of length n
inline vector::vector(int N) {
  n = N;
  if (n <= VECTOR_SPACE) {
    ptr = arr;
    useArr = 1;
  } else {
    ptr = new double[n];
    useArr = 0;
  }
}

// input: an array (f) of three doubles
// output: returns a vector with coordinates (f[0], f[1], f[2])
inline vector::vector(const double f[3]) {
  n = 3;
  useArr = 1;
  ptr = arr;
  bcopy(f, arr, 3 * sizeof(double));
}

inline vector::~vector(void) {
  if (!useArr && ptr) delete[] ptr;
}

inline void vector::set(const double *d) { bcopy(d, ptr, n * sizeof(double)); }

inline void vector::getSVTranspose(vector &result) {
  result.arr[0] = arr[3];
  result.arr[1] = arr[4];
  result.arr[2] = arr[5];
  result.arr[3] = arr[0];
  result.arr[4] = arr[1];
  result.arr[5] = arr[2];
}

inline void vector::setSV(const triple &r, const triple &l) {
  arr[0] = r(0);
  arr[1] = r(1);
  arr[2] = r(2);
  arr[3] = l(0);
  arr[4] = l(1);
  arr[5] = l(2);
}

inline void vector::setSlice(const double *d, int n0, int len) {
  bcopy(d, ptr + n0, len * sizeof(double));
}

inline void vector::setSlice(const vector &v, int n0) {
  bcopy(v.ptr, ptr + n0, v.n * sizeof(double));
}

inline void vector::getSlice(int n0, int len, double *d) {
  bcopy(ptr + n0, d, len * sizeof(double));
}

inline void vector::getSlice(int n0, vector &v) {
  bcopy(ptr + n0, v.ptr, v.n * sizeof(double));
}

// NOTE: this just zeros the vector, to allow vector v = 0;
inline vector &vector::operator=(double d) {
  if (d != 0) {
    logError("vector::operator=(double d)");
    logPrintf("  non-zero constant.\n");
  }
  bzero(ptr, n * sizeof(double));
  return *this;
}

inline void vector::normalize(void) {
  double l = abs(*this);
  for (int i = 0; i < n; i++) ptr[i] /= l;
}

inline void vector::negate(void) {
  for (int i = 0; i < n; i++) ptr[i] = -ptr[i];
}

// vector Member function overloaded operators */
// input: a vector
// side effects: the input vector is added to *this, and this value
//               replaces *this
// output: returns *this */
inline vector &vector::operator=(const vector &v2) {
  if (!n) resize(v2.n);
#if USE_MATRIX_CHECKS
  else if (v2.n != n) {
    logError("vector::operator=(vector &)");
    logPrintf("  mismatched sizes: %d vs %d\n", n, v2.n);
    return *this;
  }
#endif
  bcopy(v2.ptr, ptr, n * sizeof(double));
  return *this;
}

// input: a vector
// side effects: the input vector is added to *this, and this value
//               replaces *this
// output: returns *this
inline vector &vector::operator+=(const vector &v2) {
  if (!n) resize(v2.n);
#if USE_MATRIX_CHECKS
  if (v2.n != n) {
    logError("vector::operator+=(vector &)");
    logPrintf("  mismatched sizes: %d vs %d\n", n, v2.n);
    return *this;
  }
#endif
  for (int i = 0; i < n; i++) ptr[i] += v2.ptr[i];
  return *this;
}

// input: a vector
// side effects: the input vector is subtracted from *this, and this value
//               replaces *this
// output: returns *this
inline vector &vector::operator-=(const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v2.n != n) {
    logError("vector::operator-=(vector &)");
    logPrintf("  mismatched sizes: %d vs %d\n", n, v2.n);
    return *this;
  }
#endif
  for (int i = 0; i < n; i++) ptr[i] -= v2.ptr[i];
  return *this;
}

// input: a double
// side effects: *this is multplied by the scalar value of d
// output: returns *this
inline vector &vector::operator*=(double d) {
  for (int i = 0; i < n; i++) ptr[i] *= d;
  return *this;
}

// input: a scalar d
// side effects: the components of *this are divided by the input value
// output: returns *this
// assumptions: d must be nonzero
// on error: returns a zero vector
inline vector &vector::operator/=(double d) {
  for (int i = 0; i < n; i++) ptr[i] /= d;
  return *this;
}

inline void vector::print(FILE *outfile) const {
  fprintf(outfile, "(");
  for (int i = 0; i < n; i++) {
    fprintf(outfile, "%f ", ptr[i]);
  }
  fprintf(outfile, ")");
}

/// @name Vector friend functions
//@{

/// returns the magnitude of the vector
inline double abs(const vector &v) {
  double sum = 0;

  for (int i = 0; i < v.n; i++) sum += v.ptr[i] * v.ptr[i];
  return sqrt(sum);
}

/// returns the squared magnitude of the vector
inline double sqr(const vector &v) {
  double sum = 0;

  for (int i = 0; i < v.n; i++) sum += v.ptr[i] * v.ptr[i];
  return sum;
}

/// returns v/abs(v)
inline vector normalize(const vector &v) {
  double l = abs(v);
  return v / l;
}

/// vector addition
inline vector &vadd(vector &r, const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != v2.n || v1.n != r.n) {
    logError("vadd(vector, vector, vector)");
    logPrintf("  mismatched sizes %d = %d + %d\n", r.n, v1.n, v2.n);
  }
#endif

  for (int i = 0; i < r.n; i++) {
    r.ptr[i] = v1.ptr[i] + v2.ptr[i];
  }
  return r;
}

/// vector subtraction
inline vector &vsub(vector &r, const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != v2.n || v1.n != r.n) {
    logError("vsub(vector, vector, vector)");
    logPrintf("  mismatched sizes %d = %d + %d\n", r.n, v1.n, v2.n);
  }
#endif

  for (int i = 0; i < r.n; i++) {
    r.ptr[i] = v1.ptr[i] - v2.ptr[i];
  }
  return r;
}

/// element multiplication
inline vector &vmult(vector &r, const vector &v1, const vector &v2) {
  for (int i = 0; i < r.n; i++) {
    r(i) = v1(i) / v2(i);
  }

  return r;
}

/// element division
inline vector &vdiv(vector &r, const vector &v1, const vector &v2) {
  for (int i = 0; i < r.n; i++) {
    r(i) = v1(i) / v2(i);
  }

  return r;
}

/// vector addition
inline vector operator+(const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != v2.n) {
    logError("operator+(vector, vector)");
    logPrintf("  mismatched sizes (%d vs %d)\n", v1.n, v2.n);
  }
#endif
  vector result(v1.n);

  for (int i = 0; i < result.n; i++) {
    result.ptr[i] = v1.ptr[i] + v2.ptr[i];
  }
  return result;
}

/// vector subtraction
inline vector operator-(const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != v2.n) {
    logPrintf("operator-(vector, vector)");
    logPrintf("  mismatched sizes (%d vs %d)\n", v1.n, v2.n);
  }
#endif
  vector result(v1.n);

  for (int i = 0; i < result.n; i++) {
    result.ptr[i] = v1.ptr[i] - v2.ptr[i];
  }
  return result;
}

/// vector negation (reverses direction)
inline vector operator-(const vector &v) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) {
    v2.ptr[i] = -v.ptr[i];
  }
  return v2;
}

/// dot product
inline double operator*(const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != v2.n) {
    logPrintf("operator ^(vector, vector)");
    logPrintf("vectors are not equal size (%d vs %d\n", v1.n, v2.n);
  }
#endif
  double sum = 0.0;
  for (int i = 0; i < v1.n; i++) sum += v1.ptr[i] * v2.ptr[i];
  return sum;
}

/// cross-product
inline triple operator^(const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != 3 || v2.n != 3) {
    logPrintf("operator ^(vector, vector)");
    logPrintf("vectors are not length 3.\n");
    return triple(0);
  }
#endif
  return triple(v1(1) * v2(2) - v2(1) * v1(2), v1(2) * v2(0) - v2(2) * v1(0),
                v1(0) * v2(1) - v2(0) * v1(1));
}

/// cross product
inline triple &vcross(triple &res, const vector &v1, const vector &v2) {
#if USE_MATRIX_CHECKS
  if (v1.n != 3 || v2.n != 3) {
    logPrintf("vcross(vector, vector, vector)");
    logPrintf("vectors are not 3-vectors.\n");
    return (res = 0);
  }
#endif
  res(0) = v1(1) * v2(2) - v2(1) * v1(2);
  res(1) = v1(2) * v2(0) - v2(2) * v1(0);
  res(2) = v1(0) * v2(1) - v2(0) * v1(1);

  return res;
}

/// scalar multiplication
inline vector operator*(const vector &v, double d) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i] * d;
  return v2;
}

/// scalar multiplication
inline vector operator*(double d, const vector &v) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i] * d;
  return v2;
}

/// scalar division
inline vector operator/(const vector &v, double d) {
  vector v2(v.n);

  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i] / d;
  return v2;
}
//@}

//######################################################################
// quaternion foo
//######################################################################

inline quaternion::quaternion(int zero) {
  if (zero != 0) {
    logError("quaternion::quaternion(int zero)");
    logPrintf("constant must be zero (is %d)\n", zero);
  }
  r = 1;
  i = j = k = 0;
}

inline quaternion &quaternion::operator=(int zero) {
  if (zero != 0) {
    logError("quaternion::operator=(int zero)");
    logPrintf("constant must be zero (is %d)\n", zero);
  }
  r = 1.0;
  i = 0.0;
  j = 0.0;
  k = 0.0;
  return *this;
}

inline quaternion &quaternion::operator=(const quaternion &q) {
  r = q.r;
  i = q.i;
  j = q.j;
  k = q.k;
  return *this;
}

inline quaternion quaternion::operator-(void) const {
  return quaternion(-r, -i, -j, -k);
}

inline quaternion quaternion::operator~(void) const {
  double d = sqrt(r * r + i * i + j * j + k * k);
  return quaternion(r / d, -i / d, -j / d, -k / d);
}

inline void quaternion::normalize(void) {
  double d = sqrt(r * r + i * i + j * j + k * k);
  r /= d;
  i /= d;
  j /= d;
  k /= d;
}

inline quaternion &quaternion::operator*=(double d) {
  r *= d;
  i *= d;
  j *= d;
  k *= d;
  return *this;
}

inline quaternion &quaternion::operator/=(double d) {
  r /= d;
  i /= d;
  j /= d;
  k /= d;
  return *this;
}

/// @name Quaternion friend functions

//@{

/// returns the magnitude of the quatenrion
inline double abs(const quaternion &q) {
  return sqrt(q.r * q.r + q.i * q.i + q.j * q.j + q.k * q.k);
}

/// returns the square of the magnitude of the quaternion
inline double sqr(const quaternion &q) {
  return q.r * q.r + q.i * q.i + q.j * q.j + q.k * q.k;
}

/// scalar division operator
inline quaternion operator/(const quaternion &q, double d) {
  return quaternion(q.r / d, q.i / d, q.j / d, q.k / d);
}

/// returns a normalized copy of q
inline quaternion normalize(const quaternion &q) {
  return quaternion(q / abs(q));
}

/// addition operator
inline quaternion operator+(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r + q2.r, q1.i + q2.i, q1.j + q2.j, q1.k + q2.k);
}

/// subtraction operator
inline quaternion operator-(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r - q2.r, q1.i - q2.i, q1.j - q2.j, q1.k - q2.k);
}

/** multplies two quaternions in that funky quaternion way.  See the
 * source code if you're interested in the actual operations. */
inline quaternion operator*(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r * q2.r - q1.i * q2.i - q1.j * q2.j - q1.k * q2.k,
                    q1.r * q2.i + q1.i * q2.r + q1.j * q2.k - q1.k * q2.j,
                    q1.r * q2.j + q1.j * q2.r + q1.k * q2.i - q1.i * q2.k,
                    q1.r * q2.k + q1.k * q2.r + q1.i * q2.j - q1.j * q2.i);
}

/// adds the quaternion (0, t) to q
inline quaternion operator*(const quaternion &q, const triple &t) {
  return quaternion(-q.i * t(0) - q.j * t(1) - q.k * t(2),
                    q.r * t(0) + +q.j * t(2) - q.k * t(1),
                    q.r * t(1) + +q.k * t(0) - q.i * t(2),
                    q.r * t(2) + +q.i * t(1) - q.j * t(0));
}

/// multiplies the quaternion (0, t) by q
inline quaternion operator*(const triple &t, const quaternion &q) {
  return quaternion(-t(0) * q.i - t(1) * q.j - t(2) * q.k,
                    t(0) * q.r + t(1) * q.k - t(2) * q.j,
                    t(1) * q.r + t(2) * q.i - t(0) * q.k,
                    t(2) * q.r + t(0) * q.j - t(1) * q.i);
}

/// scalar multiplication operator
inline quaternion operator*(const quaternion &q, double d) {
  return quaternion(q.r * d, q.i * d, q.j * d, q.k * d);
}

/// scalar multiplication operator
inline quaternion operator*(double d, const quaternion &q) {
  return quaternion(q.r * d, q.i * d, q.j * d, q.k * d);
}
//@}

//######################################################################
// matrix foo
//######################################################################

inline matrix &matrix::operator*=(double d) {
  for (int i = nr * nc - 1; i >= 0; i--) {
    ptr[i] *= d;
  }

  return *this;
}

inline matrix &matrix::operator/=(double d) {
  for (int i = nr * nc - 1; i >= 0; i--) {
    ptr[i] /= d;
  }

  return *this;
}

inline matrix &matrix::operator+=(const matrix &src) {
  for (int i = nr * nc - 1; i >= 0; i--) {
    ptr[i] += src.ptr[i];
  }

  return *this;
}

inline matrix &matrix::operator-=(const matrix &src) {
  for (int i = nr * nc - 1; i >= 0; i--) {
    ptr[i] -= src.ptr[i];
  }

  return *this;
}

inline void matrix::negate(void) {
  for (int i = nr * nc - 1; i >= 0; i--) {
    ptr[i] = -ptr[i];
  }
}

inline void matrix::getRow(int r, double *d) const {
  bcopy(ptr + r * nc, d, nc * sizeof(double));
}

inline void matrix::getRow(int r, vector &d) const {
#if USE_MATRIX_CHECKS
  if (d.size() != nc) {
    logError("matrix::getRow");
    logPrintf("vector is wrong size: %d (should be %d)\n", d.size(), nc);
  }
#endif
  bcopy(ptr + r * nc, d.elem(), nc * sizeof(double));
}

inline void matrix::getCol(int c, double *d) const {
  for (int i = nr - 1; i >= 0; i--) {
    d[i] = (*this)(i, c);
  }
}

inline void matrix::getCol(int c, vector &d) const {
#if USE_MATRIX_CHECKS
  if (d.size() != nr) {
    logError("matrix::getCol");
    logPrintf("vector is wrong size: %d (should be %d)\n", d.size(), nr);
  }
#endif

  for (int i = nr - 1; i >= 0; i--) {
    d(i) = (*this)(i, c);
  }
}

inline void matrix::setRow(int r, const double *d) {
  bcopy(d, ptr + r * nc, nc * sizeof(double));
}

inline void matrix::clearRow(int r) {
  bzero(ptr + r * nc, nc * sizeof(double));
}

inline void matrix::clearColumn(int c) {
  double *p = ptr + c;
  for (c = 0; c < nr; c++, p += nc) p[c] = 0;
}

inline void matrix::setSubRow(int r, int c0, int size, const double *d) {
  bcopy(d, ptr + r * nc + size, size * sizeof(double));
}

inline void matrix::setColumn(int c, const double *d) {
  double *p = ptr + c;
  for (int i = 0; i < nr; i++, p += nc, d++) {
    *p = *d;
  }
}

inline void matrix::setSubColumn(int c, int r0, int size, const double *d) {
  double *p = ptr + r0 * nc + c;
  for (int i = r0; i < size; i++, p += nc, d++) {
    *p = *d;
  }
}

inline tmatrix &tmatrix::operator=(const tmatrix &other) {
  bcopy(other.m, m, 16 * sizeof(double));
  return *this;
}

/** homogeneous matrix multiplication.  t's w coordinate is assumed
 * to be 1. */
inline triple operator*(const tmatrix &m, const triple &t) {
  return triple(t.v[0] * m.m[0] + t.v[1] * m.m[1] + t.v[2] * m.m[2] + m.m[3],
                t.v[0] * m.m[4] + t.v[1] * m.m[5] + t.v[2] * m.m[6] + m.m[7],
                t.v[0] * m.m[8] + t.v[1] * m.m[9] + t.v[2] * m.m[10] + m.m[11]);
}

inline void tmatrix::transformDirection(const triple &t, triple &result) const {
  result.v[0] = t.v[0] * m[0] + t.v[1] * m[1] + t.v[2] * m[2];
  result.v[1] = t.v[0] * m[4] + t.v[1] * m[5] + t.v[2] * m[6];
  result.v[2] = t.v[0] * m[8] + t.v[1] * m[9] + t.v[2] * m[10];
}

inline triple tmatrix::transformDirection(const triple &dir) const {
  triple result;
  transformDirection(dir, result);
  return result;
}

//@}
#endif /* INCmatrix_h */
