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

#ifndef INCmatrix_h
#define INCmatrix_h

/*MAKEDOC++ */

//////////////////////////////////////////////////////////////////////
// matrix, vector, triple routines.
//
// inverse() code taken from Andrew Wilmott's (ajw@cs.cmu.edu)
// SVL library.  see 
// http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html
//////////////////////////////////////////////////////////////////////

class tmatrix;
class quaternion;
class vector;
class triple;
class matrix;

#define MATRIX_SPACE 16
#define VECTOR_SPACE 6
#define MATRIX_TOL 1e-9

#define USE_CHECKS 1

/// class for representing cartesian 3-space positions and directions 
class triple {
public:
  double v[3];

  triple(void);
  triple(int zero);
  triple(double zero);
  triple(double x, double y, double z);
  triple(const vector &v);
  triple(const quaternion &q);

  void normalize(void);
  void negate(void);

  void print(FILE *fp) const;
 
  double &operator()(int i) { return v[i]; }
  const double &operator()(int i) const { return v[i]; }
  triple &operator=(const triple &v);
  triple &operator=(double d);
  triple &operator+=(const triple &v);
  triple &operator-=(const triple &v);
  triple &operator*=(double d);
  triple &operator/=(double d);

  friend double abs(const triple &v);
  friend double sqr(const triple &v);
  friend triple normalize(const triple &v);
  friend double crossz(const triple &t1, const triple &t2);

  friend triple operator-(const triple &v);
  friend triple operator+(const triple &v1, const triple &v2);
  friend triple operator-(const triple &v1, const triple &v2);
  friend triple operator^(const triple &v1, const triple &v2); // cross
  friend double operator*(const triple &v1, const triple &v2); // dot
  friend triple operator*(const triple &v, double d);
  friend triple operator*(double d, const triple &v);
  friend triple operator/(const triple &v, double d);

  friend triple operator *(const matrix &m, const triple &t);
  friend triple operator *(const triple &t, const matrix &m);
  friend triple operator *(const tmatrix &m, const triple &t);

  friend triple &vadd(triple &r, const triple &v1, const triple &v2);
  friend triple &vsub(triple &r, const triple &v1, const triple &v2);
  friend triple &vcross(triple &r, const triple &v1, const triple &v2);
  friend int outerProduct(matrix &result, const triple &v1, const triple &v2);
  friend triple &vmult(triple &r, const triple &v1, const triple &v2);
  friend triple &vdiv(triple &r, const triple &v1, const triple &v2);
};

/// class for arbitrary-length vectors
class vector {
  friend matrix;
  friend triple;
  double arr[VECTOR_SPACE];
  int n;
  int useArr;
  double *ptr;
  
public:
  vector(void);
  vector(int n);
  vector(int n, const double *data);
  vector(const double f[3]);
  vector(const triple &t);
  vector(const vector &v);
  ~vector(void);

  int size(void) const { return n; }
  void resize(int newsize);
  void normalize(void);
  void negate(void);

  void print(FILE *fp) const;

  inline void set(const double *d);
  inline void setSlice(const vector &v, int n0);
  inline void setSlice(const double *d, int n0, int len);
 
  double *elem(void) { return ptr; }
  const double *elem(void) const { return ptr; }
  double &operator()(int i) { return ptr[i]; }

  double &elem(int i) { return ptr[i]; }
  const double &elem(int i) const { return ptr[i]; }
  const double &operator()(int i) const { return ptr[i]; }

  vector &operator=(const vector &v);
  vector &operator=(double d);
  vector &operator+=(const vector &v);
  vector &operator-=(const vector &v);
  vector &operator*=(double d);
  vector &operator/=(double d);

  friend double abs(const vector &v);
  friend double sqr(const vector &v);
  friend vector normalize(const vector &v);

  friend vector operator-(const vector &v);
  friend vector operator+(const vector &v1, 
			  const vector &v2);
  inline friend vector operator/(const vector &v, double d);
  friend vector operator-(const vector &v1,
			  const vector &v2);
  friend triple operator^(const vector &v1,
			  const vector &v2);
  friend vector operator*(const vector &v, double d);
  friend vector operator*(double d, const vector &v);
  friend double operator*(const vector &v1, const vector &v2);

  friend vector operator *(const matrix &m, const vector &t);
  friend vector operator *(const vector &t, const matrix &m);
  friend vector &vadd(vector &r, 
		      const vector &v1, 
		      const vector &v2);
  friend vector &vsub(vector &r, 
		      const vector &v1, 
		      const vector &v2);
  friend triple &vcross(triple &r, 
			const vector &v1, 
			const vector &v2);
  friend vector &vmult(vector &r, const vector &v1, const vector &v2);
  friend vector &vdiv(vector &r, const vector &v1, const vector &v2);
  friend int outerProduct(matrix &result, const vector &v1, const vector &v2);
};

/// class for using quaternions to represent rigid body orientations
class quaternion {
public:
  double r, i, j, k;

  quaternion(void) { r = 1; i = j = k = 0; }
  quaternion(int zero);
  quaternion(const matrix &m);
  quaternion(const tmatrix &m);
  //quaternion(const triple &t) { r = 0; i = t(0); j = t(1); k = t(2); }
  quaternion(double d, const triple &t) { 
    r = d; i = t(0); j = t(1); k = t(2); 
  }
  quaternion(double R, double I, double J, double K) {
    r = R; i = I; j = J; k = K;
  }
  
  void normalize(void);
  friend quaternion normalize(const quaternion &q);

  quaternion &operator=(int zero);
  quaternion &operator=(const quaternion &q) {
    bcopy(&q, this, sizeof(quaternion));
    return *this;
  }
  quaternion &operator=(const matrix &q);
  quaternion &operator=(const tmatrix &q);

  quaternion &operator*=(double d);
  quaternion &operator/=(double d);

  quaternion operator-(void) const;
  quaternion operator~(void) const;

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

/// generic matrix class
class matrix {
  friend tmatrix;
  friend triple;
  friend vector;
  friend quaternion;

  double arr[MATRIX_SPACE];
  int nr, nc;
  int useArr;
  double *ptr;

public:
  matrix(void);
  matrix(int N);
  matrix(int Nr, int Nc, int clear = 1);
  matrix(int Nr, int Nc, const double *data);
  matrix(const matrix &other);
  matrix(const tmatrix &tm);
  matrix(const quaternion &q);
  ~matrix(void);
  
  static matrix identity(int n);

  int nrows(void) const { return nr; }
  int ncols(void) const { return nc; }
  int isSquare(void) const { return nr == nc; }

  void setSize(int r, int c);
  void resize(int newRows, int newCols);
  matrix &makeIdentity(void);    // ASSUMES MATRIX IS SQUARE
  void print(FILE *fp) const;
  inline void getRow(int r, double *data) const;
  inline void getRow(int r, vector &v) const;
  inline void getCol(int r, double *data) const;
  inline void getCol(int r, vector &v) const;
  inline void setRow(int r, const double *data);
  inline void clearRow(int r);
  inline void setSubRow(int r, int c0, int size, const double *data);
  inline void setColumn(int c, const double *data);
  inline void setSubColumn(int c, int r0, int size, const double *data);
  void setBlock(const matrix &subM, int r, int c);
  void copyBlock(const matrix &M, int destr, int destc,
		 int mr0, int mc0, int mr1, int mc1);
  void clearBlock(int r, int c, int nr, int nc);

  int compose(double rx, double ry, double rz);
  int decompose(double &rx, double &ry, double &rz);

  void transpose(void); 
  void negate(void);
  friend matrix &transpose(matrix &dest, const matrix &src);
  friend matrix transpose(const matrix &src);

  friend int eliminateUnusedDims(matrix &dest, const matrix &src,
				 int *unused, int &numUnused);

  friend int restoreUnusedDims(matrix &dest, const matrix &src,
			       int *unused);

  double &operator()(int r, int c) { return ptr[r*nc+c]; }
  double &elem(int r, int c) { return ptr[r*nc+c]; }
  double *elem(void) { return ptr; }
  double *addr(int r, int c) { return ptr+r*nc+c; }
  double *rowAddr(int row) { return ptr+nc*row; }

  const double &operator()(int r, int c) const { return ptr[r*nc+c]; }
  double elem(int r, int c) const { return ptr[r*nc+c]; }
  const double *elem(void) const { return ptr; }
  const double *addr(int r, int c) const { return ptr+r*nc+c; }
  const double *rowAddr(int row) const { return ptr+nc*row; }

  matrix &operator=(int zeroOrOne);
  matrix &operator=(const matrix &src); 
  matrix &operator=(const tmatrix &src); 
  matrix &operator=(const quaternion &q); 
  matrix &operator*=(double d);
  matrix &operator*=(const matrix &src); 
  matrix &operator+=(const matrix &src); 
  matrix &operator-=(const matrix &src); 

  friend matrix operator+(matrix &m1, matrix &m2);
  friend matrix operator-(matrix &m1, matrix &m2);

  friend matrix operator*(const matrix &m, double d);
  friend matrix operator*(double d, const matrix &m);

  friend vector operator*(const matrix &m, const vector &t);
  friend vector operator*(const vector &t, const matrix &m);

  friend triple operator*(const matrix &m, const triple &t);
  friend triple operator*(const triple &t, const matrix &m);

  friend int operator==(const matrix &a, const matrix &b);
  friend matrix operator *(const matrix &m1, const matrix &m2);
  friend int mmult(matrix &result, const matrix &a, const matrix &b);
  friend int mmult(matrix &result, const matrix &a, const matrix &b,
		   int *ignoredR, int *ignoredC);
  // computes result = A*transpose(B)
  friend int mmultTranspose(matrix &result, const matrix &A, const matrix &B);
  // multiplies M by the diagonal matrix represented by D
  friend int diagMatrixMult(matrix &M, const vector &D);

  friend int outerProduct(matrix &result, const vector &v1, const vector &v2);
  friend int outerProduct(matrix &result, const triple &v1, const triple &v2);

  // inverse() code taken from Andrew Wilmott's (ajw@cs.cmu.edu)
  // SVL library 
  // http://www.cs.cmu.edu/afs/cs/user/ajw/www/software/index.html#VL
  friend int inverse(matrix &result, const matrix &m, int *unused = NULL,
		     double *det = NULL,
		     double singTol = MATRIX_TOL);  
};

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
  double m[16];

  enum axis {x, y, z};
  enum transformation {translate, rpy};

  static tmatrix identity;

  tmatrix(void);
  tmatrix(const double d[16]);
  tmatrix(const float f[16]);
  tmatrix(axis a, double d);
  tmatrix(const quaternion &q);
  tmatrix(const quaternion &q, const triple &t);
  tmatrix(transformation t, double x, double y, double z);
  tmatrix(double rx, double ry, double rz,
	  double xtrans, double ytrans, double ztrans);

  void set(double d[16]);
  void set(float f[16]);

  double &operator()(int r, int c) { return m[(r<<2)+c]; }
  double *operator[] (const int i) { return &m[i<<2]; }
  operator double *(void) { return m; }

  const double *operator[] (const int i) const { return &m[i<<2]; }
  operator const double *(void) const { return (const double *)m; }
  double operator()(int r, int c) const { return m[(r<<2)+c]; }

  void getInverse(tmatrix &m);
  void invert(void);
  void decompose(double &rx, double &ry, double &rz,
                double &xtrans, double &ytrans, double &ztrans) const;
  void decompose(matrix &r, triple &t);
  void dump(double d[16]) const;
  void dump(float f[16]) const;

  void print(FILE *fp) const;
  void write(FILE *outfile) const;
  int read(FILE *infile);
  
  void getTranspose(double d[16]);
  void getTranspose(float f[16]);
  static tmatrix inverse(const tmatrix &m);
  static double determinant(const tmatrix &m);

  tmatrix &operator*=(const tmatrix &m2);
  tmatrix &operator=(const tmatrix &tm);
  tmatrix &operator=(const matrix &m);
  tmatrix &operator=(const quaternion &q);

  friend tmatrix operator*(const tmatrix &m1, const tmatrix &m2);
};

//////////////////////////////////////////////////////////////////////
//
// triple inline functions
//
//////////////////////////////////////////////////////////////////////

// triple constructors */
// input: none
// output: returns a triple instance with all coordinates equal to
//         zero.
inline triple::triple(void) {
  v[0] = 0.0; v[1] = 0.0; v[2] = 0.0;
}

inline triple::triple(int zero) {
  if (zero != 0) {
    logError("triple::triple(int zero)\n");
    logPrintf("non-zero constant.\n");
  }
  v[0] = 0.0; v[1] = 0.0; v[2] = 0.0;
}

inline triple::triple(double zero) {
  if (zero != 0) {
    logError("triple::triple(double zero)\n");
    logPrintf("non-zero constant.\n");
  }
  v[0] = 0.0; v[1] = 0.0; v[2] = 0.0;
}

// input: three doubles
// output: returns a triple with coordinates (xc, yc, zc)
inline triple::triple(double xc, double yc, double zc) {
  v[0] = xc; v[1] = yc; v[2] = zc;
}

inline triple::triple(const vector &V) {
#if USE_CHECKS	
  if (V.n != 3 && V.n != 0) {
    logError("triple::triple(const vector &)");
    logPrintf("bad vector size %d (should be 3 or 0).\n", V.n);
  }
#endif
  if (V.n == 0) bzero(v, 3*sizeof(double));
  else bcopy(V.ptr, v, 3*sizeof(double));
}

inline triple::triple(const quaternion &q) {
  v[0] = q.i; v[1] = q.j; v[2] = q.k;
}

inline void triple::normalize(void) {
  double l = 1.0/sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
  v[0] *= l; v[1] *= l; v[2] *= l;
}

// output: the magnitude of the triple */
inline double abs(const triple &v) {
  return sqrt(v(0)*v(0) + v(1)*v(1) + v(2)*v(2));
}

// output: the squared magnitude of the triple */
inline double sqr(const triple &v) {
  return v(0)*v(0) + v(1)*v(1) + v(2)*v(2);
}

// input: two triples
// output: the triple sum of the two triples
inline triple operator+(const triple &v1, const triple &v2) {
  return triple(v1(0)+v2(0), v1(1)+v2(1), v1(2)+v2(2));
}

// input: two triples
// output: the triple resulting from v1-v2
inline triple operator-(const triple &v1, const triple &v2) {
  return triple(v1(0)-v2(0), v1(1)-v2(1), v1(2)-v2(2));
}

// input: a triple
// output: a triple of the same direction but opposite magnitude
inline triple operator-(const triple &v) {
  return triple(-v(0), -v(1), -v(2));
}

// input: a triple
// output: a triple of the same direction but opposite magnitude
inline void triple::negate(void) {
  v[0] = -v[0]; v[1] = -v[1]; v[2] = -v[2];
}

// input: two triples
// output: the dot product of the input triples
inline double operator*(const triple &v1, const triple &v2) {
  return v1(0)*v2(0) + v1(1)*v2(1) + v1(2)*v2(2);
}

// input: two triples
// output: the cross product of the input triples
inline triple operator^(const triple &v1, const triple &v2) {
  return triple(v1(1)*v2(2) - v2(1)*v1(2),
		v1(2)*v2(0) - v2(2)*v1(0),
		v1(0)*v2(1) - v2(0)*v1(1));
}

// input: two triples
// output: the z component of the cross product of the input triples
inline double crossz(const triple &v1, const triple &v2) {
  return v1(0)*v2(1) - v2(0)*v1(1);
}

// input: two triples
// output: the triple resulting from v1+v2
inline triple &vadd(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(0)+v2(0);
  res(1) = v1(1)+v2(1);
  res(2) = v1(2)+v2(2);
  return res;
}

// input: two triples
// output: the triple resulting from v1-v2
inline triple &vsub(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(0)-v2(0);
  res(1) = v1(1)-v2(1);
  res(2) = v1(2)-v2(2);
  return res;
}

inline triple &vcross(triple &res, const triple &v1, const triple &v2) {
  res(0) = v1(1)*v2(2) - v2(1)*v1(2);
  res(1) = v1(2)*v2(0) - v2(2)*v1(0);
  res(2) = v1(0)*v2(1) - v2(0)*v1(1);
  return res;
}

inline triple &vmult(triple &r, const triple &v1, const triple &v2) {
  r(0) = v1(0)*v2(0);
  r(1) = v1(1)*v2(1);
  r(2) = v1(2)*v2(2);

  return r;
}

inline triple &vdiv(triple &r, const triple &v1, const triple &v2) {
  r(0) = v1(0)/v2(0);
  r(1) = v1(1)/v2(1);
  r(2) = v1(2)/v2(2);

  return r;
}

// input: a triple and a double
// output: a triple equal to the input triple multiplied by the scalar
//         input value d
inline triple operator*(const triple &v, double d) {
  return triple(v(0)*d, v(1)*d, v(2)*d);
}

// input: a triple and a double
// output: a triple equal to the input triple multiplied by the scalar
//         input value d
inline triple operator*(double d, const triple &v) {
  return triple(v(0)*d, v(1)*d, v(2)*d);
}

// input: a triple and a double
// output: a triple equal to the input triple divided by the scalar
//         input value d
// assumptions: the double must not be equal to zero
// on error: returns a zero triple 
inline triple operator/(const triple &v, double d) {
  if (d != 0.0) d = 1.0/d;  /* ERRCHK */
  return triple(v(0)*d, v(1)*d, v(2)*d);
}

// input: an instance of a triple
// output: a triple of length 1 which points in the same direction as
//         the input triple
// assumptions: at least one coordinate of the input triple must be
//              nonzero
// on error: returns the zero triple
inline triple normalize(const triple &v) {
  register double l = abs(v);
  return v/l;
}

// triple Member function overloaded operators 
// input: a triple
// side effects: the input triple is added to *this, and this value
//               replaces *this
// output: returns *this 
inline triple &triple::operator=(const triple &v2) {
  bcopy(v2.v, v, 3*sizeof(double));
  return *this;
}

inline triple &triple::operator=(double d) {
  if (d != 0) {
    logError("triple::operator=(double d)");
    logPrintf("  non-zero constant.\n");
  }
  bzero(v, 3*sizeof(double));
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
  v[0] *= d; v[1] *= d; v[2] *= d;
  return *this;
}

// input: a scalar d
// side effects: the components of *this are divided by the input value
// output: returns *this
// assumptions: d must be nonzero
// on error: returns a zero triple 
inline triple &triple::operator/=(double d) {
  if (d != 0.0) {
    d = 1.0/d;
    v[0] *= d; v[1] *= d; v[2] *= d;
  }
  return *this; 
}

inline void triple::print(FILE *outfile) const {
  fprintf(outfile, "(%f %f %f)", v[0], v[1], v[2]);
}

//////////////////////////////////////////////////////////////////////
//
// vector inline functions
//
//////////////////////////////////////////////////////////////////////

// vector constructors 
// input: none
// output: returns a vector instance with all coordinates equal to
//         zero.
inline vector::vector(void) {
  n = 0; ptr = arr; useArr = 1;
}

// input: triple
// output: returns a vector instance with all coordinates equal to
//         zero.
inline vector::vector(const triple &t) {
  n = 3; useArr = 1; ptr = arr;
  bcopy(t.v, arr, 3*sizeof(double));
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
  if (n) bcopy(v.ptr, ptr, n*sizeof(double));
}

// input: n - dimension of vector; data - entries (or NULL if 0)
// output: returns a vector with coordinates (xc, yc, zc)
inline vector::vector(int N, const double *data) {
  n = N;
  if (n <= VECTOR_SPACE) {
    ptr = arr;
    useArr = 1;
    if (data) bcopy(data, arr, n*sizeof(double));
    else bzero(arr, n*sizeof(double));
  } else {
    ptr = new double[n];
    useArr = 0;
    if (data) bcopy(data, ptr, n*sizeof(double));
    else bzero(ptr, n*sizeof(double));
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
  n = 3; useArr = 1; ptr = arr;
  bcopy(f, arr, 3*sizeof(double));
}

inline vector::~vector(void) {
  if (!useArr && ptr) delete [] ptr;
}

inline void vector::set(const double *d) {
  bcopy(d, arr, n*sizeof(double));
}

inline void vector::setSlice(const double *d, int n0, int len) {
  bcopy(d, arr+n0, len*sizeof(double));
}

inline void vector::setSlice(const vector &v, int n0) {
  bcopy(v.arr, arr+n0, v.n*sizeof(double));
}

// NOTE: this just zeros the vector, to allow vector v = 0;
inline vector &vector::operator=(double d) {
  if (d != 0) {
    logError("vector::operator=(double d)");
    logPrintf("  non-zero constant.\n");
  }
  bzero(ptr, n*sizeof(double));
  return *this;
}

// output: the magnitude of the vector */
inline double abs(const vector &v) {
  double sum = 0;

  for (int i = 0; i < v.n; i++) sum += v.ptr[i]*v.ptr[i];
  return sqrt(sum);
}

// output: the squared magnitude of the vector */
inline double sqr(const vector &v) {
  double sum = 0;

  for (int i = 0; i < v.n; i++) sum += v.ptr[i]*v.ptr[i];
  return sum;
}

inline void vector::normalize(void) {
  double l = abs(*this);
  if (l != 0.0) {
    l = 1.0/l;
    for (int i = 0; i < n; i++) ptr[i] *= l;
  }
}

inline void vector::negate(void) {
  for (int i = 0; i < n; i++) ptr[i] = -ptr[i];
}

// input: an instance of a vector
// output: a vector of length 1 which points in the same direction as
//         the input vector
// assumptions: at least one coordinate of the input vector must be
//              nonzero
// on error: returns the zero vector
inline vector normalize(const vector &v) {
  register double l = abs(v);
  return v/l;
}

inline vector &vadd(vector &r, const vector &v1, const vector &v2) {
#if USE_CHECKS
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

inline vector &vsub(vector &r, const vector &v1, const vector &v2) {
#if USE_CHECKS
  if (v1.n != v2.n || v1.n != r.n) {
    logError("vadd(vector, vector, vector)");
    logPrintf("  mismatched sizes %d = %d + %d\n", r.n, v1.n, v2.n);
  }
#endif

  for (int i = 0; i < r.n; i++) {
    r.ptr[i] = v1.ptr[i] - v2.ptr[i];
  }
  return r;
}

inline vector &vmult(vector &r, const vector &v1, const vector &v2) {
  for (int i = 0; i < r.n; i++) {
    r(i) = v1(i)/v2(i);
  }

  return r;
}

inline vector &vdiv(vector &r, const vector &v1, const vector &v2) {
  for (int i = 0; i < r.n; i++) {
    r(i) = v1(i)/v2(i);
  }

  return r;
}

// input: two vectors
// output: the vector sum of the two vectors
inline vector operator+(const vector &v1, const vector &v2) {
#if USE_CHECKS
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

// input: two vectors
// output: the vector resulting from v1-v2
inline vector operator-(const vector &v1, const vector &v2) {
#if USE_CHECKS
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

// input: a vector
// output: a vector of the same direction but opposite magnitude
inline vector operator-(const vector &v) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) {
    v2.ptr[i] = -v.ptr[i];
  }
  return v2;
}

// input: two vectors
// output: the dot product of the input vectors
inline double operator*(const vector &v1, const vector &v2) {
#if USE_CHECKS
  if(v1.n != v2.n) {
    logPrintf("operator ^(vector, vector)");
    logPrintf("vectors are not equal size (%d vs %d\n", v1.n, v2.n);
  }
#endif
  double sum = 0.0;
  for (int i = 0; i < v1.n; i++) sum += v1.ptr[i]*v2.ptr[i];
  return sum;
}


// input: two vectors
// output: the vector cross product of the input vectors
inline triple operator^(const vector &v1, const vector &v2) {
#if USE_CHECKS
  if (v1.n != 3 || v2.n != 3) {
    logPrintf("operator ^(vector, vector)");
    logPrintf("vectors are not length 3.\n");
    return triple(0);
  }
#endif
  return triple(v1(1)*v2(2) - v2(1)*v1(2),
		v1(2)*v2(0) - v2(2)*v1(0),
		v1(0)*v2(1) - v2(0)*v1(1));
}

inline triple &vcross(triple &res, const vector &v1, const vector &v2) {
#if USE_CHECKS
  if (v1.n != 3 || v2.n != 3) {
    logPrintf("vcross(vector, vector, vector)");
    logPrintf("vectors are not 3-vectors.\n");
    return (res = 0);
  }
#endif
  res(0) = v1(1)*v2(2) - v2(1)*v1(2);
  res(1) = v1(2)*v2(0) - v2(2)*v1(0);
  res(2) = v1(0)*v2(1) - v2(0)*v1(1);

  return res;
}

// input: a vector and a double
// output: a vector equal to the input vector multiplied by the scalar
//         input value d
inline vector operator*(const vector &v, double d) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i]*d;
  return v2;
}

// input: a vector and a double
// output: a vector equal to the input vector multiplied by the scalar
//         input value d
inline vector operator*(double d, const vector &v) {
  vector v2(v.n);
  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i]*d;
  return v2;
}

// input: a vector and a double
// output: a vector equal to the input vector divided by the scalar
//         input value d
// assumptions: the double must not be equal to zero
// on error: returns a zero vector 
inline vector operator/(const vector &v, double d) {
  if (d != 0.0) d = 1.0/d;  /* ERRCHK */
  vector v2(v.n);

  for (int i = 0; i < v.n; i++) v2.ptr[i] = v.ptr[i]*d;
  return v2;
}

// vector Member function overloaded operators */
// input: a vector
// side effects: the input vector is added to *this, and this value
//               replaces *this
// output: returns *this */
inline vector &vector::operator=(const vector &v2) {
  if (!n) resize(v2.n);
#if USE_CHECKS	
  else if (v2.n != n) {
    logError("vector::operator=(vector &)");
    logPrintf("  mismatched sizes: %d vs %d\n", n, v2.n);
    return *this;
  }
#endif
  bcopy(v2.ptr, ptr, n*sizeof(double));
  return *this;
}

// input: a vector
// side effects: the input vector is added to *this, and this value
//               replaces *this
// output: returns *this 
inline vector &vector::operator+=(const vector &v2) {
  if (!n) resize(v2.n);
#if USE_CHECKS	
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
#if USE_CHECKS	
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
  if (d != 0.0) {
    d = 1.0/d;
    for (int i = 0; i < n; i++) ptr[i] *= d;
  }
  return *this; 
}

inline void vector::print(FILE *outfile) const {
  fprintf(outfile, "(");
  for (int i = 0; i < n; i++) {
    fprintf(outfile, "%f", ptr[i]);
  }
  fprintf(outfile, ")");
}

//////////////////////////////////////////////////////////////////////
// quaternion foo
//////////////////////////////////////////////////////////////////////

inline quaternion::quaternion(int zero) { 
  if (zero != 0) {
    logError("quaternion::quaternion(int zero)");
    logPrintf("constant must be zero (is %d)\n", zero);
  }
  r = 1; i = j = k = 0; 
}

inline quaternion &quaternion::operator=(int zero) {
  if (zero != 0) {
    logError("quaternion::operator=(int zero)");
    logPrintf("constant must be zero (is %d)\n", zero);
  }
  r = 1.0; i = 0.0; j = 0.0; k = 0.0;
  return *this;
}

inline quaternion quaternion::operator-(void) const {
  return quaternion(-r, -i, -j, -k);
}

inline quaternion quaternion::operator~(void) const {
  double d = 1.0/sqrt(r*r + i*i + j*j + k*k);
  return quaternion(r*d, -i*d, -j*d, -k*d);
}

inline void quaternion::normalize(void) {
  double d = 1.0/sqrt(r*r + i*i + j*j + k*k);
  r *= d; i *= d; j *= d; k *= d;
}

inline quaternion normalize(const quaternion &q) {
  return quaternion(q/abs(q));
}

inline quaternion &quaternion::operator*=(double d) {
  r *= d; i *= d; j *= d; k *= d;
  return *this;
}

inline quaternion &quaternion::operator/=(double d) {
  d = 1.0/d;
  r *= d; i *= d; j *= d; k *= d;
  return *this;
}

inline quaternion operator/(const quaternion &q, double d) {
  d = 1.0/d;
  return quaternion(q.r*d, q.i*d, q.j*d, q.k*d);
}

inline quaternion operator+(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r + q2.r, q1.i+q2.i, q1.j+q2.j, q1.k+q2.k); 
}

inline quaternion operator-(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r - q2.r, q1.i-q2.i, q1.j-q2.j, q1.k-q2.k); 
}

inline quaternion operator*(const quaternion &q1, const quaternion &q2) {
  return quaternion(q1.r*q2.r - q1.i*q2.i - q1.j*q2.j - q1.k*q2.k, 
		    q1.r*q2.i + q1.i*q2.r + q1.j*q2.k - q1.k*q2.j, 
		    q1.r*q2.j + q1.j*q2.r + q1.k*q2.i - q1.i*q2.k, 
		    q1.r*q2.k + q1.k*q2.r + q1.i*q2.j - q1.j*q2.i); 
}

inline quaternion operator*(const quaternion &q, const triple &t) {
  return quaternion(         - q.i*t(0) - q.j*t(1) - q.k*t(2), 
		    q.r*t(0) +          + q.j*t(2) - q.k*t(1), 
		    q.r*t(1) +          + q.k*t(0) - q.i*t(2), 
		    q.r*t(2) +          + q.i*t(1) - q.j*t(0)); 
}

inline quaternion operator*(const triple &t, const quaternion &q) {
  return quaternion(-t(0)*q.i - t(1)*q.j - t(2)*q.k, 
		     t(0)*q.r + t(1)*q.k - t(2)*q.j, 
		     t(1)*q.r + t(2)*q.i - t(0)*q.k, 
		     t(2)*q.r + t(0)*q.j - t(1)*q.i); 
}

inline quaternion operator*(const quaternion &q, double d) {
  return quaternion(q.r*d, q.i*d, q.j*d, q.k*d);
}

inline quaternion operator*(double d, const quaternion &q) {
  return quaternion(q.r*d, q.i*d, q.j*d, q.k*d);
}

inline double abs(const quaternion &q) {
  return sqrt(q.r*q.r + q.i*q.i + q.j*q.j + q.k*q.k);
}

inline double sqr(const quaternion &q) {
  return q.r*q.r + q.i*q.i + q.j*q.j + q.k*q.k;
}

//////////////////////////////////////////////////////////////////////
// matrix foo
//////////////////////////////////////////////////////////////////////

inline matrix &matrix::operator*=(double d) {
  for (int i = 0; i < nr*nc; i++) {
    ptr[i] *= d;
  }

  return *this;
} 

inline matrix &matrix::operator+=(const matrix &src) {
  for (int i = 0; i < nr*nc; i++) {
    ptr[i] += src.ptr[i];
  }

  return *this;
} 

inline matrix &matrix::operator-=(const matrix &src) { 
  for (int i = 0; i < nr*nc; i++) {
    ptr[i] -= src.ptr[i];
  }

  return *this;
}

inline void matrix::negate(void) {
  for (int i = 0; i < nr*nc; i++) {
    ptr[i] = -ptr[i];
  }
}

inline void matrix::getRow(int r, double *d) const {
  bcopy(ptr+r*nc, d, nc*sizeof(double));
}

inline void matrix::getRow(int r, vector &d) const {
#if USE_CHECKS
  if (d.size() != nc) {
    logError("matrix::getRow");
    logPrintf("vector is wrong size: %d (should be %d)\n", d.size(), nc);
  }
#endif
  bcopy(ptr+r*nc, d.elem(), nc*sizeof(double));
}

inline void matrix::getCol(int c, double *d) const {
  for (int i = 0; i < nr; i++) {
    d[i] = (*this)(i, c);
  }
}

inline void matrix::getCol(int c, vector &d) const {
#if USE_CHECKS
  if (d.size() != nr) {
    logError("matrix::getCol");
    logPrintf("vector is wrong size: %d (should be %d)\n", d.size(), nr);
  }
#endif

  for (int i = 0; i < nr; i++) {
    d(i) = (*this)(i, c);
  }
}

inline void matrix::setRow(int r, const double *d) {
  bcopy(d, ptr+r*nc, nc*sizeof(double));
}

inline void matrix::clearRow(int r) {
  bzero(ptr+r*nc, nc*sizeof(double));
}

inline void matrix::setSubRow(int r, int c0, int size, const double *d) {
  bcopy(d, ptr+r*nc+size, size*sizeof(double));
}

inline void matrix::setColumn(int c, const double *d) {
  double *p = ptr+c;
  for (int i = 0; i < nr; i++, p += nc, d++) { *p = *d; }
}

inline void matrix::setSubColumn(int c, int r0, int size, const double *d) {
  double *p = ptr + r0*nc + c;
  for (int i = r0; i < size; i++, p += nc, d++) { *p = *d; }
}

inline tmatrix &tmatrix::operator=(const tmatrix &other) {
  bcopy(other.m, m, 16*sizeof(double));
  return *this;
}

/* input: a tmatrix and a position
 * output: the position premultiplied by the tmatrix */
inline triple operator*(const tmatrix &m, const triple &t) {
  return triple(t.v[0]*m.m[0] + t.v[1]*m.m[1] + t.v[2]*m.m[2] + m.m[3],
		t.v[0]*m.m[4] + t.v[1]*m.m[5] + t.v[2]*m.m[6] + m.m[7],
		t.v[0]*m.m[8] + t.v[1]*m.m[9] + t.v[2]*m.m[10] + m.m[11]);
}

#endif /* INCmatrix_h */


