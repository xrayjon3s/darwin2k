#ifndef INCsvector_h
#define INCsvector_h

#define CHECK_SVECTOR 1

/**
 * class for spatial vectors, used for Featherstone's algorithm
 */
class svector {
 public:
  triple r;
  triple l;

  svector(void) : r(0), l(0) {}
  svector(const triple &R, const triple &L) : r(R), l(L) {}

  void rotate(const quaternion &q) {
    r = q*r*~q;  l = q*l*~q;
  }
  void rotate(const tmatrix &m) {
    r = m.transformDirection(r);
    l = m.transformDirection(l);
  }
  void rotate(const matrix &m) {
#if CHECK_SVECTOR	
    if (m.nrows() != 3 || m.ncols() != 3) {
      logError("svector::rotate");
      logPrintf("  matrix is %d by %d, but must be 3x3\n", m.nrows(), 
		m.ncols());
    }
#endif
    r = m*r;  l = m*l;
  }
  void translate(const triple &t) {
    l += r ^ t;
  }

  void transform(const tmatrix &m) {
    r = m.transformDirection(r);
    l = m.transformDirection(l) + (r ^ triple(m[3], m[7], m[10]));
  }

  void transform(const quaternion &q, const triple &t) {
    r = q*r*~q;
    l = 
  }

  svector operator *(const svector &v1, const svector &v2) {
    return (v1.l * v2.r) + (v2.l * v1.r);
  }

  /// transpose
  svector operation~(const svector &v) {
    return svector(l, r);
  }

  /// returns v rotated by q
  svector rotate(const svector &v, const quaternion &q) {
    return svector(q*v.r*~q, q*v.l*~q);
  }

  /// returns v rotated by m
  svector rotate(const svector &v, const matrix &m) {
#if CHECK_SVECTOR	
    if (m.nrows() != 3 || m.ncols() != 3) {
      logError("rotate(svector &, matrix &");
      logPrintf("  matrix is %d by %d, but must be 3x3\n", m.nrows(), 
		m.ncols());
    }
#endif
    return svector(m*v.r, m*v.l);
  }

  /// returns v rotated by the rotation portion of m
  svector rotate(const svector &v, const tmatrix &m) {
    return svector(m.transformDirection(v.r),
		   m.transformDirection(v.l));
  }

  /// returns v translated by t
  svector translate(const svector &v, const triple &t) {
    return svector(v.r, v.l + (v.r ^ t));
  }

  /// returns v transformed by m
  svector operator *(const tmatrix &m, const svector &v) {
    triple newr = m.transformDirection(v.r);
    return svector(newr, 
		   m.transformDirection(v.l) + 
		   (newr ^ triple(m[3], m[7], m[10])));
  }
};


#endif /* INCsvector_h */
