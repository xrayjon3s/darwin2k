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

#ifndef INCdynoSvOps_h
#define INCdynoSvOps_h

inline void svScalar::set(double d) {
  bzero(v+1, (n-1)*sizeof(double)); 
  bzero(flags, n*sizeof(char));
  v[0] = d;
  flags[0] = 1;
  vars[0] = 0;
  vars[1] = -1;
}

inline void svScalar::clear(void) {
  bzero(v, n*sizeof(double)); 
  bzero(flags, n*sizeof(char));
  vars[0] = -1;
}

inline svScalar &operator+(svScalar &a, double &b) {
  return *new svScalarAddition(&a, &b, 1);
}

inline svScalar &operator+(double &b, svScalar &a) {
  return *new svScalarAddition(&a, &b, 1);
}

inline svScalar &operator-(double &b, svScalar &a) {
  return *new svScalarAddition(&a, &b, 0);
}

inline svScalar &operator*(svScalar &a, double &b) {
  return *new svScalarMultiplication(&a, &b);
}

inline svScalar &operator*(double &b, svScalar &a) {
  return *new svScalarMultiplication(&a, &b);
}

inline svTriple &operator+(svTriple &a, triple &b) {
  return *new svTripleAdd(&a, &b);
}

inline svTriple &operator+(triple &b, svTriple &a) {
  return *new svTripleAdd(&a, &b);
}

inline svScalar &operator+(svScalar &a, svScalar &b) {
#ifdef USE_CHECKS	
  if (a.n != b.n) {
    logError("mismatched dimensions in operator+(svScalar, svScalar)\n");
  }
#endif

  return *new svScalarAddition2(&a, &b);
}


inline svTriple &operator+(svTriple &a, svTriple &b) {
#ifdef USE_CHECKS	
  if (a.n != b.n) {
    logError("mismatched dimensions in operator+(svTriple, svTriple)\n");
  }
#endif

  return *new svTripleBinOp2(SV_ADD, &a, &b);
}


inline svTriple &operator-(svTriple &a, svTriple &b) {
#ifdef USE_CHECKS	
  if (a.n != b.n) {
    logError("mismatched dimensions in operator-(svTriple, svTriple)\n");
  }
#endif

  return *new svTripleBinOp2(SV_SUB, &a, &b);
}


inline svTriple &operator-(svTriple &a, triple &b) {
  return *new svTripleSub(&a, &b);
}


inline svTriple &operator-(triple &a, svTriple &b) {
  return *new svTripleRevSub(&b, &a);
}


inline svTriple &operator^(svTriple &a, triple &b) {
  return *new svTripleCP(&a, &b);
}


inline svTriple &operator^(triple &a, svTriple &b) {
  return *new svTripleRevCP(&b, &a);
}


inline svScalar &operator*(svTriple &a, triple &b) {
  return *new svDotProduct(&a, &b);
}

inline svScalar &operator*(triple &b, svTriple &a) {
  return *new svDotProduct(&a, &b);
}


// NOTE: reference to double
inline svTriple &operator*(svTriple &a, double &b) {
  return *new svMultOp1(&a, &b);
}


inline svTriple &operator*(double &b, svTriple &a) {
  return *new svMultOp1(&a, &b);
}

inline svTriple &operator*(double *b, svTriple &a) {
  return *new svMultOp1(&a, b);
}


inline svTriple &operator*(triple &a, svScalar &b) {
  return *new svMultOp2(&a, &b);
}


inline svTriple &operator*(svScalar &b, triple &a) {
  return *new svMultOp2(&a, &b);
}


// NOTE: reference to double
inline svTriple &operator/(svTriple &t, double &d) {
  return *new svDivOp(&t, &d);
}


inline svTriple &operator*(matrix &m, svTriple &t) {
  return *new svTripleMatrixMult(&m, &t);
}

inline svTriple &operator*(matrix *m, svTriple &t) {
  return *new svTripleMatrixMult(m, &t);
}


#endif /* INCdynoSvOps_h */
