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

#ifndef INCtmatrix_h
#define INCtmatrix_h

#include <iostream.h>

/* The tvector class provides a representation of a direction and a
 * magnitude, or of the offset of one point relative to the other.
 * When multiplied by a transformation tmatrix, the translation portion
 * of the tmatrix is ignores since it has no effect on direction.
 */
class position;
class tmatrix;

class tvector {
  friend position;
  friend tmatrix;
  double x, y, z;
public:
  tvector(void);
  tvector(double x, double y, double z);
  tvector(const double d[3]);
  tvector(const float f[3]);
  tvector(const position &p);

  double getX(void) const;
  double getY(void) const;
  double getZ(void) const;
  void get(float f[3]) const;
  void get(double d[3]) const;

  void set(double xc, double yc, double zc);
  void set(double d[3]);
  void set(float f[3]);
  void setX(double xc);
  void setY(double yc);
  void setZ(double zc);

  double length(void) const;
  friend tvector normalize(const tvector &v);
  tvector &normalize(void);

  void debug(ostream &o) const;
  void debug(FILE *fp) const;
  void write(FILE *outfile) const;
  int read(FILE *infile);
 
  double &operator[](const int i);
  tvector &operator+=(const tvector v);
  tvector &operator-=(const tvector v);
  tvector &operator*=(const tmatrix &m);
  tvector &operator*=(double d);
  tvector &operator/=(double d);

  friend tvector operator-(const tvector &v);
  friend tvector operator+(const tvector &v1, 
				const tvector &v2);
  friend tvector operator/(const tvector &v, double d);
  friend tvector operator-(const tvector &v1,
				const tvector &v2);
  friend tvector operator*(const tvector &v1,
				const tvector &v2);
  friend tvector operator*(const tmatrix &m,
				const tvector &p);
  friend tvector operator*(const tvector &v, double d);
  friend tvector operator*(double d, const tvector &v);

  friend position operator-(const position &p,
				  const tvector &v);
  friend position operator+(const position &p, 
				  const tvector &v);
  friend position operator+(const tvector &v,
				  const position &p);
  friend double operator%(const tvector &v1,
			  const tvector &v2);

  friend ostream &operator<<(ostream &o, const tvector &p);
  friend istream &operator>>(istream &i, tvector &p);
};

/* The position class provides a representation of a three-dimensional
 * location in space.
 */
class position {
  friend tvector;
  friend tmatrix;
  double x, y, z; 
public:
  position(void);
  position(double xc, double yc, double zc);
  position(const double d[3]);
  position(const float f[3]);
  position(const tvector &v);

  double getX(void) const;
  double getY(void) const;
  double getZ(void) const;
  void get(float f[3]) const;
  void get(double d[3]) const;

  void set(double xc, double yc, double zc);
  void set(double d[3]);
  void set(float f[3]);
  void setX(double xc);
  void setY(double yc);
  void setZ(double zc);

  void debug(ostream &o) const;
  void debug(FILE *fp) const;
  void write(FILE *outfile) const;
  int read(FILE *infile);

  double &operator[](const int i);
  position &operator+=(const tvector &v);
  position &operator-=(const tvector &v);
  position &operator*=(const tmatrix &m);
  
  friend position operator*(const tmatrix &m, 
				  const position &p);
  friend position operator+(const position &p, 
				  const tvector &v);
  friend position operator+(const tvector &v,
				  const position &p);
  friend position operator-(const position &p,
				  const tvector &v);
  friend tvector operator-(const position &p1,
				const position &p2);
  
  friend ostream &operator<<(ostream &o, const position &p);
  friend istream &operator>>(istream &i, position &p);
};	

/* The tmatrix is a representation of a subset of 4x4 homogeneous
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
  friend tvector;
  friend position;
public:
  double m[16];

  enum axis {x, y, z};
  enum transformation {translate, rpy};

  static tmatrix identity;

  tmatrix(void);
  tmatrix(const double d[16]);
  tmatrix(const float f[16]);
  tmatrix(axis a, double d);
  tmatrix(transformation t, double x, double y, double z);
  tmatrix(double rx, double ry, double rz,
                double xtrans, double ytrans, double ztrans);

  void set(double d[16]);
  void set(float f[16]);

  void invert(void);
  void decompose(double &rx, double &ry, double &rz,
                double &xtrans, double &ytrans, double &ztrans) const;
  void dump(double d[16]) const;
  void dump(float f[16]) const;

  void debug(ostream &o) const;
  void debug(FILE *fp) const;
  void write(FILE *outfile) const;
  int read(FILE *infile);
  double *operator[] (const int i) { return &m[i<<2]; }
  const double *operator[] (const int i) const { return &m[i<<2]; }
  operator double *(void) { return m; }
  
  void getTranspose(double d[16]);
  void getTranspose(float f[16]);
  void getQuaternion(double q[4]);
  void setRotation(double q[4]);
  static tmatrix inverse(const tmatrix &m);
  static double determinant(const tmatrix &m);

  friend tmatrix operator*(const tmatrix &m1, 
				 const tmatrix &m2);
  friend position operator*(const tmatrix &m,
				  const position &p);
  friend position &position::operator*=(const tmatrix &m);
  friend tvector &tvector::operator*=(const tmatrix &m);
  friend tvector operator*(const tmatrix &m, const tvector &p);
  tmatrix &operator*=(const tmatrix &m2);

  friend ostream &operator<<(ostream &o, const tmatrix &m);
  friend istream &operator>>(istream &i, tmatrix &m);

};

/* tvector constructors */
/* input: none
 * output: returns a tvector instance with all coordinates equal to
 *         zero.
 */
inline tvector::tvector(void) {
  x = 0.0; y = 0.0; z = 0.0;
}

/* input: three doubles
 * output: returns a tvector with coordinates (xc, yc, zc)
 */
inline tvector::tvector(double xc, double yc, double zc) {
  x = xc; y = yc; z = zc;
}

/* input: an array (f) of three doubles
 * output: returns a tvector with coordinates (f[0], f[1], f[2])
 */
inline tvector::tvector(const double f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: an array (f) of three floats
 * output: returns a tvector with coordinates (f[0], f[1], f[2])
 */
inline tvector::tvector(const float f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: a position instance
 * output: returns a tvector whose coordinates are equal to the
 *         coordinates of the position
 */
inline tvector::tvector(const position &p) {
  x = p.x; y = p.y; z = p.z;
}

inline double tvector::getX(void) const {
  return x;
}

/* output: the y coordinate of the tvector */
inline double tvector::getY(void) const {
  return y;
}

/* output: the z coordinate of the tvector */
inline double tvector::getZ(void) const {
  return z;
}

inline void tvector::get(float f[3]) const {
  f[0] = x; f[1] = y; f[2] = z;
}

inline void tvector::get(double f[3]) const {
  f[0] = x; f[1] = y; f[2] = z;
}

inline void tvector::set(double xc, double yc, double zc) {
  x = xc; y = yc; z = zc;
}

inline void tvector::set(double f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

inline void tvector::set(float f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 *		 x coordinate of the tvector
 */
inline void tvector::setX(double xc) {
  x = xc;
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 *		 y coordinate of the tvector
 */
inline void tvector::setY(double yc) {
  y = yc;
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 *		 z coordinate of the tvector
 */
inline void tvector::setZ(double zc) {
  z = zc;
}

/* output: the magnitude of the tvector */
inline double tvector::length(void) const {
  return sqrt(x*x + y*y + z*z);
}

inline tvector &tvector::normalize(void) {
  double l = sqrt(x*x + y*y + z*z);
  if (l != 0.0) {
    l = 1.0/l;
    x *= l; y *= l; z *= l;
  }
  return *this;
}

/* tvector friend function overloaded operators */

/* input: an instance of a tvector
 * output: a tvector of length 1 which points in the same direction as
 *         the input tvector
 * assumptions: at least one coordinate of the input tvector must be
 *              nonzero
 * on error: returns the zero tvector
 */
inline tvector normalize(const tvector &v) {
  register double l = sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
  if (l != 0.0) {
    l = 1.0/l;
    return tvector(v.x*l, v.y*l, v.z*l);
  } else return tvector(); /* ERRCHK */
}

/* input: two tvectors
 * output: the tvector sum of the two tvectors
 */
inline tvector operator+(const tvector &v1, const tvector &v2) {
  return tvector(v1.x+v2.x, v1.y+v2.y, v1.z+v2.z);
}

/* input: two tvectors
 * output: the tvector resulting from v1-v2
 */
inline tvector operator-(const tvector &v1, const tvector &v2) {
  return tvector(v1.x-v2.x, v1.y-v2.y, v1.z-v2.z);
}

/* input: a tvector
 * output: a tvector of the same direction but opposite magnitude
 */
inline tvector operator-(const tvector &v) {
  return tvector(-v.x, -v.y, -v.z);
}

/* input: two tvectors
 * output: the dot product of the input tvectors
 */
inline double operator%(const tvector &v1, const tvector &v2) {
  return v1.x*v2.x + v1.y*v2.y + v1.z*v2.z;
}

/* input: two tvectors
 * output: the tvector cross product of the input tvectors
 */
inline tvector operator*(const tvector &v1, const tvector &v2) {
  return tvector(v1.y*v2.z - v2.y*v1.z,
		      v1.z*v2.x - v2.z*v1.x,
                      v1.x*v2.y - v2.x*v1.y);
}

/* input: a tvector and a double
 * output: a tvector equal to the input tvector multiplied by the scalar
 *         input value d
 */
inline tvector operator*(const tvector &v, double d) {
  return tvector(v.x*d, v.y*d, v.z*d);
}

/* input: a tvector and a double
 * output: a tvector equal to the input tvector multiplied by the scalar
 *         input value d
 */
inline tvector operator*(double d, const tvector &v) {
  return tvector(v.x*d, v.y*d, v.z*d);
}

/* input: a tvector and a double
 * output: a tvector equal to the input tvector divided by the scalar
 *         input value d
 * assumptions: the double must not be equal to zero
 * on error: returns a zero tvector */
inline tvector operator/(const tvector &v, double d) {
  if (d != 0.0) d = 1.0/d;  /* ERRCHK */
  return tvector(v.x*d, v.y*d, v.z*d);
}

/* tvector Member function overloaded operators */
/* input: a tvector
 * side effects: the input tvector is added to *this, and this value
 *               replaces *this
 * output: returns *this */
inline tvector &tvector::operator+=(const tvector v) {
  x += v.x;
  y += v.y;
  z += v.z;
  return *this;
}

/* input: a tvector
 * side effects: the input tvector is subtracted from *this, and this value
 *               replaces *this
 * output: returns *this */
inline tvector &tvector::operator-=(const tvector v) {
  x -= v.x;
  y -= v.y;
  z -= v.z;
  return *this;
}

/* input: a double
 * side effects: *this is multplied by the scalar value of d
 * output: returns *this */
inline tvector &tvector::operator*=(double d) {
  x *= d; y *= d; z *= d;
  return *this;
}

/* input: a tmatrix and a tvector
 * output: returns the product of the tmatrix postmultiplied by the tvector
 * note: the translation portion of the tmatrix is ignored */
inline tvector operator*(const tmatrix &m, const tvector &v) {
  return tvector(v.x*m.m[0] + v.y*m.m[1] + v.z*m.m[2],
		      v.x*m.m[4] + v.y*m.m[5] + v.z*m.m[6],
                      v.x*m.m[8] + v.y*m.m[9] + v.z*m.m[10]);
}

/* input: a tmatrix
 * side effects: *this is premultiplied by the input tmatrix
 * output: returns *this
 * note: the translation portion of the tmatrix is ignored */
inline tvector &tvector::operator*=(const tmatrix &m) {
  double tx = x*m.m[0] + y*m.m[1] + z*m.m[2],
  ty = x*m.m[4] + y*m.m[5] + z*m.m[6],
  tz = x*m.m[8] + y*m.m[9] + z*m.m[10];
  x = tx;
  y = ty;
  z = tz;
  return *this;
}

/* input: a scalar d
 * side effects: the components of *this are divided by the input value
 * output: returns *this
 * assumptions: d must be nonzero
 * on error: returns a zero tvector */
inline tvector &tvector::operator/=(double d) {
  if (d != 0.0) {
    d = 1.0/d;
    x *= d; y *= d; z *= d;
  }
  return *this; 
}

/* input: an ostream and a tvector
 * side effects: sends the components of the tvector to the ostream
 * output: returns the ostream */
inline ostream &operator<<(ostream &o, const tvector &p) {
  o << p.x << " " << p.y << " " << p.z;
  return o;
}

/* input: in istream and a tvector
 * side effects: the coordinates of the tvector are read from the istream
 * output: returns the istream
 * assumptions: the istream must provide three reals
 * on error: undefined */
inline istream &operator>>(istream &i, tvector &p) {
  i >> p.x >> p.y >> p.z;
  return i;
}

/* input: a file pointer
 * side effects: the coordinates of the tvector are printed to the file */
inline void tvector::debug(FILE *fp) const {
  fprintf(fp, "<%lf, %lf, %lf> ", x, y, z);
}

inline int tvector::read(FILE *infile) {
  return (fscanf(infile, "%lf %lf %lf", &x, &y, &z) == 3);
}

inline void tvector::write(FILE *outfile) const {
  fprintf(outfile, "%lf %lf %lf", x, y, z);
}

/* input: an ostream reference
 * side effects: the coordinates of the tvector are printed to the ostream */
inline void tvector::debug(ostream &o) const {
  o << "<" << x << ", " << y << ", " << z << ">";
}

/* position constructors */
/* input: none
 * output: returns a position instance with all coordinates equal to
 *         zero. */
inline position::position(void) {
  x = 0.0; y = 0.0; z = 0.0;
}

/* input: three doubles
 * output: returns a position with coordinates (xc, yc, zc) */
inline position::position(double xc, double yc, double zc) {
  x = xc; y = yc; z = zc;
}

/* input: an array (f) of three doubles
 * output: returns a position with coordinates (f[0], f[1], f[2]) */
inline position::position(const double f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: an array (f) of three doubles
 * output: returns a position with coordinates (f[0], f[1], f[2]) */
inline position::position(const float f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: a tvector instance
 * output: returns a position whose coordinates are equal to the
 *         coordinates of the position */
inline position::position(const tvector &v) {
  x = v.x; y = v.y; z = v.z;
}

/* output: the x coordinate of the postion */
inline double position::getX(void) const {
  return x;
}

/* output: the y coordinate of the postion */
inline double position::getY(void) const {
  return y;
}

/* output: the z coordinate of the postion */
inline double position::getZ(void) const {
  return z;
}

inline void position::get(float f[3]) const {
  f[0] = x; f[1] = y; f[2] = z;
}

inline void position::get(double f[3]) const {
  f[0] = x; f[1] = y; f[2] = z;
}

inline void position::set(double xc, double yc, double zc) {
  x = xc; y = yc; z = zc;
}

inline void position::set(double f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

inline void position::set(float f[3]) {
  x = f[0]; y = f[1]; z = f[2];
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 *		 x coordinate of the position */
inline void position::setX(double xc) {
  x = xc;
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 * 		 y coordinate of the position */
inline void position::setY(double yc) {
  y = yc;
}

/* input: a double
 * side effects: the value of the parameter is assigned to the
 * 		 z coordinate of the position */
inline void position::setZ(double zc) {
  z = zc;
}

/* Overloaded friend operators */
/* input: a tvector and a postion
 * output: a position whose x, y, and z coordinates are the sums of
 *         the respective coordinates of the input tvector and position */
inline position operator+(const position &p,
				const tvector &v) {
  return position(p.x+v.x, p.y+v.y, p.z+v.z);
}

/* input: a tvector and a postion
 * output: a position whose x, y, and z coordinates are the sums of
 *         the respective coordinates of the input tvector and position */
inline position operator+(const tvector &v,
				const position &p) {
  return position(p.x+v.x, p.y+v.y, p.z+v.z);
}

/* input: a tvector and a postion
 * output: a position whose x, y, and z coordinates are equal to
 *         the x, y, and z coordinates of the input position minus the
 *         the respective coordinates of the input tvector */
inline position operator-(const position &p,
				const tvector &v) {
  return position(p.x-v.x, p.y-v.y, p.z-v.z);
}

/* input: two positions
 * output: the tvector resulting from subtracting the second postion from
 *         the first */
inline tvector operator-(const position &p1,
			      const position &p2) {
  return tvector(p1.x-p2.x, p1.y-p2.y, p1.z-p2.z);
}

/* input: a tmatrix and a position
 * output: the position premultiplied by the tmatrix */
inline position operator*(const tmatrix &m,
				const position &p) {
  return position(p.x*m.m[0] + p.y*m.m[1] + p.z*m.m[2] + m.m[3],
			p.x*m.m[4] + p.y*m.m[5] + p.z*m.m[6] + m.m[7],
                        p.x*m.m[8] + p.y*m.m[9] + p.z*m.m[10] + m.m[11]);
}

/* Overloaded member operators */
/* input: a tvector
 * side effects: the input tvector is added to *this
 * output: returns the new value of *this */
inline position &position::operator+=(const tvector &v) {
  x += v.x; y += v.y; z += v.z;
  return *this;
}

/* input: a tvector
 * side effects: the input tvector is subtracted from *this
 * output: returns the new value of *this */
inline position &position::operator-=(const tvector &v) {
  x -= v.x; y -= v.y; z -= v.z;
  return *this;
}

/* input: a tmatrix
 * side effect: *this is premultiplied by the input tmatrix
 * output: returns the new value of *this */
inline position &position::operator*=(const tmatrix &m) {
  register double tx = x*m.m[0] + y*m.m[1] + z*m.m[2] + m.m[3],
  ty = x*m.m[4] + y*m.m[5] + z*m.m[6] + m.m[7],
  tz = x*m.m[8] + y*m.m[9] + z*m.m[10] + m.m[11];
  x = tx;
  y = ty;
  z = tz;
  return *this;
}

/* input: an ostream and a position
 * side effects: sends the components of the position to the ostream
 * output: returns the ostream */
inline ostream &operator<<(ostream &o, const position &p) {
  o << p.x << " " << p.y << " " << p.z ;
  return o;
}

/* input: in istream and a position
 * side effects: the coordinates of the position are read from the istream
 * output: returns the istream
 * assumptions: the istream must provide three reals
 * on error: undefined */
inline istream &operator>>(istream &i, position &p) {
  i >> p.x >> p.y >> p.z;
  return i;
}

/* input: a file pointer
 * side effects: the coordinates of the position are printed to the file */
inline void position::debug(FILE *fp) const {
  fprintf(fp, "(%lf, %lf, %lf) ", x, y, z);
}

inline int position::read(FILE *infile) {
  return (fscanf(infile, "%lf %lf %lf", &x, &y, &z) == 3);
}

inline void position::write(FILE *outfile) const {
  fprintf(outfile, "%lf %lf %lf", x, y, z);
}

/* input: an ostream reference
 * side effects: the coordinates of the position are printed to the ostream */
inline void position::debug(ostream &o) const {
  o << "(" << x << "," << y << "," << z << ")";
}

#define PRINT_TMATRIX(m) printf("%s: \n", #m); m.debug(stdout); printf("\n");

#endif /* INCtmatrix_h */
