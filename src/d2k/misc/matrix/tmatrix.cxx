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

#include <systemIncs.h>

#include <tmatrix.h>

tmatrix tmatrix::identity;
static double dummy;

/* tvector functions */
/* member function - input: integer i, 0 <= i <= 2
 * output: the tvector's ith coordinate
 * on error: returns 0.0 */
double &tvector::operator[](const int i) {
  switch(i) {
  case 0:
    return x;
  case 1:
    return y;
  case 2:
    return z;
  default:
    break;
  }
  return dummy;
}

/* position functions */
/* member function - input: integer i, 0 <= i <= 2
 * output: the tvector's ith coordinate
 * on error: returns 0.0 */
double &position::operator[](const int i) {
  switch(i) {
  case 0:
    return x;
  case 1:
    return y;
  case 2:
    return z;
  }
  return dummy;
}

/* tmatrix functions */
/* Constructs an identity tmatrix */
tmatrix::tmatrix(void) {
  register int i;
  
  for (i = 1; i < 15; i++) {
    m[i] = 0.0;
  }
  m[0] = m[5] = m[10] = m[15] = 1.0;
}

/* input: an array of 16 doubles
 * output: constructs a tmatrix such that the first four elements
 * of the array are the first row of the tmatrix, the
 * second four elements are the second row, etc.
 * assumptions: the array must represent a valid transformation
 * tmatrix
 * on error: the tmatrix will not represent a valid transformation */
tmatrix::tmatrix(const double d[16]) {
  register int i;
  
  for (i = 0; i < 16; i++) {
    m[i] = d[i];
  }
}

/* input: an array of 16 floats
 * output: constructs a tmatrix such that the first four elements
 * of the array are the first row of the tmatrix, the
 * second four elements are the second row, etc.
 * assumptions: the array must represent a valid transformation
 * tmatrix
 * on error: the tmatrix will not represent a valid transformation */
tmatrix::tmatrix(const float f[16]) {
  register int i;
  
  for (i = 0; i < 16; i++) {
    m[i] = f[i];
  }
}

/* input: a mode (one of {ROTX, ROTY, ROTZ}, and a double
 * specifying the angle of rotation (in radians) about the
 * axis of rotation.
 * output: constructs a tmatrix which will perform the specified
 * rotation
 * assumptions: all rotations assume a right-handed coordinate
 * system */
tmatrix::tmatrix(axis a, double d) {
  register int i;
  register double sinTheta, cosTheta;
  
  for (i = 0; i < 16; i++) {
    m[i] = 0.0;
  }
  switch(a) {
  case tmatrix::x:
    sinTheta = sin(d);
    cosTheta = cos(d);
    m[0] = m[15] = 1.0;
    m[5] = cosTheta;
    m[6] = -sinTheta;
    m[9] = sinTheta;
    m[10] = cosTheta;
    break;
  case tmatrix::y:
    sinTheta = sin(d);
    cosTheta = cos(d);
    m[0] = cosTheta;
    m[2] = sinTheta;
    m[8] = -sinTheta;
    m[10] = cosTheta;
    m[5] = m[15] = 1.0;
    break;
  case tmatrix::z:
    sinTheta = sin(d);
    cosTheta = cos(d);
    m[0] = cosTheta;
    m[1] = -sinTheta;
    m[4] = sinTheta;
    m[5] = cosTheta;
    m[10] = m[15] = 1.0;
    break;
  }
}

/* input: a mode (one of {RPY, TRANSLATE}) and three doubles.
 * output: if mode == RPY, a transformation tmatrix is constructed
 * equivalent to rot(z, d1)*rot(x, d2)*rot(y, d3) where
 * rot(u, v) specifies a rotation of v radians about the
 * axis u.  if mode == TRANSLATE, then a translation tmatrix
 * with tx = d1, ty = d2, and tz = d3 is constructed. */
tmatrix::tmatrix(transformation t,
	       double d1, double d2, double d3) {
  register int i;
  register double cosRoll, sinRoll, cosPitch, sinPitch, cosYaw, sinYaw;
  
  for (i = 0; i < 16; i++) {
    m[i] = 0.0;
  }
  switch(t) {
  case tmatrix::translate:
    m[0] = m[5] = m[10] = m[15] = 1.0;
    m[3] = d1;
    m[7] = d2;
    m[11] = d3;
    break;
  case tmatrix::rpy:
    cosRoll = cos(d1); sinRoll = sin(d1);
    cosPitch = cos(d2); sinPitch = sin(d2);
    cosYaw = cos(d3); sinYaw = sin(d3);
    
    m[0] = cosRoll*cosYaw;
    m[1] = cosRoll*sinYaw*sinPitch - sinRoll*cosPitch;
    m[2] = cosRoll*sinYaw*cosPitch + sinRoll*sinPitch;
    
    m[4] = sinRoll*cosYaw;
    m[5] = sinRoll*sinYaw*sinPitch + cosRoll*cosPitch;
    m[6] = sinRoll*sinYaw*cosPitch - cosRoll*sinPitch;
    
    m[8] = -sinYaw;
    m[9] =  cosYaw*sinPitch;
    m[10] = cosYaw*cosPitch;
    
    m[15] = 1.0;
    break;
  }
}


/* input: six doubles
 * output: a tmatrix is constructed which is equivalent to
 * tmatrix(RPY, roll, pitch, yaw) multiplied by
 * TTMATRIX(TRANSLATE, xtrans, ytrans, ztrans). */
tmatrix::tmatrix(double rx, double ry, double rz,
		 double xtrans, double ytrans, double ztrans) {
  register double cosRoll, sinRoll, cosPitch, sinPitch, cosYaw, sinYaw;
  
  cosRoll = cos(rz); sinRoll = sin(rz);
  cosPitch = cos(rx); sinPitch = sin(rx);
  cosYaw = cos(ry); sinYaw = sin(ry);
  
  m[0] = cosRoll*cosYaw;
  m[1] = cosRoll*sinYaw*sinPitch - sinRoll*cosPitch;
  m[2] = cosRoll*sinYaw*cosPitch + sinRoll*sinPitch;
  m[3] = xtrans;
  
  m[4] = sinRoll*cosYaw;
  m[5] = sinRoll*sinYaw*sinPitch + cosRoll*cosPitch;
  m[6] = sinRoll*sinYaw*cosPitch - cosRoll*sinPitch;
  m[7] = ytrans;
  
  m[8] = -sinYaw;
  m[9] =  cosYaw*sinPitch;
  m[10] = cosYaw*cosPitch;
  m[11] = ztrans;
  
  m[12] = m[13] = m[14] = 0.0;
  m[15] = 1.0;
}

tmatrix::tmatrix

void tmatrix::set(double d[16]) {
  register int i;

  for (i = 0; i < 16; i+=4) {
    m[i] = d[i];
    m[i+1] = d[i+1];
    m[i+2] = d[i+2];
    m[i+3] = d[i+3];
  }
}

void tmatrix::set(float f[16]) {
  register int i;

  for (i = 0; i < 16; i+=4) {
    m[i] = f[i];
    m[i+1] = f[i+1];
    m[i+2] = f[i+2];
    m[i+3] = f[i+3];
  }
}

/* input: six double references, and an instance of a tmatrix.
 * output: the double references are changed so that calling the
 * six-parameter tmatrix constructor with the doubles
 * as parameters will produce a tmatrix identical to the
 * one being decomposed.
 * assumputions: the tmatrix to be decomposed must be a valid
 * transformation tmatrix which represents only
 * rotations and translations. */
void tmatrix::decompose(double &rx, double &ry, double &rz,
			double &xtrans, double &ytrans,
			double &ztrans) const {

  register double temp;
  
  ry = atan2(-m[8], sqrt(sq(m[0]) + sq(m[4])));
  temp = cos(ry);
  if (temp) {
    temp = 1.0/temp;
    rz = atan2(m[4]*temp, m[0]*temp);
    rx = atan2(m[9]*temp, m[10]*temp);
  } else {
    rz = atan2(m[4], m[0]);
    rx = atan2(m[9], m[10]);
  }
  xtrans = m[3];
  ytrans = m[7];
  ztrans = m[11];
}

/* input: a tmatrix, and an array of 16 doubles
 * output: the elements of the tmatrix will be copied into the array
 * such that the first four elements of the array are
 * equal to the first row of the tmatrix, the second four
 * elements in the array are equal to the second row of the
 * tmatrix, etc. */
void tmatrix::dump(double d[16]) const {
  register int i;			
  
  for (i = 0; i < 16; i++) {
    d[i] = m[i];
  }
}

/* input: a tmatrix, and an array of 16 floats
 * output: the elements of the tmatrix will be copied into the array
 * such that the first four elements of the array are
 * equal to the first row of the tmatrix, the second four
 * elements in the array are equal to the second row of the
 * tmatrix, etc. */
void tmatrix::dump(float f[16]) const {
  register int i;
  
  for (i = 0; i < 16; i++) {
    f[i] = m[i];
  }
}


/* input: a tmatrix
 * output: a tmatrix which is the inverse of the input tmatrix.
 * assumptions: the tmatrix to be inverted must be composed only of
 * rotation and translation transformations.
 * on error: the tmatrix returned will not be the inverse of the
 * input tmatrix */
tmatrix &tmatrix::inverse(const tmatrix &m) {
  static tmatrix temp;
  
  temp.m[0] = m.m[0]; temp.m[1] = m.m[4]; temp.m[2] = m.m[8];
  temp.m[4] = m.m[1]; temp.m[5] = m.m[5]; temp.m[6] = m.m[9];
  temp.m[8] = m.m[2]; temp.m[9] = m.m[6]; temp.m[10] = m.m[10];
  
  temp.m[3] = -m.m[3]*temp.m[0] - m.m[7]*temp.m[1] - m.m[11]*temp.m[2];
  temp.m[7] = -m.m[3]*temp.m[4] - m.m[7]*temp.m[5] - m.m[11]*temp.m[6];
  temp.m[11] = -m.m[3]*temp.m[8] - m.m[7]*temp.m[9] - m.m[11]*temp.m[10];
  
  temp.m[12] = temp.m[13] = temp.m[14] = 0.0;
  temp.m[15] = 1.0;
  return temp;
}

void tmatrix::invert(void) {
  double temp[16];
  
  temp[0] = m[0]; temp[1] = m[4]; temp[2] = m[8];
  temp[4] = m[1]; temp[5] = m[5]; temp[6] = m[9];
  temp[8] = m[2]; temp[9] = m[6]; temp[10] = m[10];
  
  temp[3] = -m[3]*temp[0] - m[7]*temp[1] - m[11]*temp[2];
  temp[7] = -m[3]*temp[4] - m[7]*temp[5] - m[11]*temp[6];
  temp[11] = -m[3]*temp[8] - m[7]*temp[9] - m[11]*temp[10];
  
  temp[12] = temp[13] = temp[14] = 0.0;
  temp[15] = 1.0;

  for (int i = 0; i < 16; i+= 4) {
    m[i] = temp[i];
    m[i+1] = temp[i+1];
    m[i+2] = temp[i+2];
    m[i+3] = temp[i+3];
  }
}

/* input: a tmatrix
 * output: the determinant of the tmatrix.
 * assumption: the last row of the tmatrix is 0 0 0 1, as it should be
 *     for a valid ttmatrix.
 * */
double tmatrix::determinant(const tmatrix &m) {
  register double d;

  d = m.m[0] * (m.m[5]*m.m[10] - m.m[6]*m.m[9]);
  d -= m.m[4] * (m.m[1]*m.m[10] - m.m[2]*m.m[9]);
  d += m.m[8] * (m.m[1]*m.m[6]  - m.m[2]*m.m[5]);
  return(d);
}

/* input: two matrices m1 and m2
 * output: the tmatrix m1*m2 */
tmatrix &operator*(const tmatrix &m1, const tmatrix &m2) {
  static tmatrix temp;
#if 0
  register int i;
  
  for (i = 0; i < 16; i += 4) {
    temp.m[i]   = m1.m[i]*m2.m[0]   + m1.m[i+1]*m2.m[4] 
	+ m1.m[i+2]*m2.m[8] + m1.m[i+3]*m2.m[12];
    temp.m[i+1] = m1.m[i]*m2.m[1]   + m1.m[i+1]*m2.m[5] 
	+ m1.m[i+2]*m2.m[9] + m1.m[i+3]*m2.m[13];
    temp.m[i+2] = m1.m[i]*m2.m[2]    + m1.m[i+1]*m2.m[6]
	+ m1.m[i+2]*m2.m[10] + m1.m[i+3]*m2.m[14];
    temp.m[i+3] = m1.m[i]*m2.m[3]    + m1.m[i+1]*m2.m[7] 
	+ m1.m[i+2]*m2.m[11] + m1.m[i+3]*m2.m[15];
  }
#else 
  temp.m[0]
    = m1.m[0]*m2.m[0] + m1.m[1]*m2.m[4] 
    + m1.m[2]*m2.m[8] + m1.m[3]*m2.m[12];
  temp.m[1] 
    = m1.m[0]*m2.m[1] + m1.m[1]*m2.m[5] 
    + m1.m[2]*m2.m[9] + m1.m[3]*m2.m[13];
  temp.m[2] 
    = m1.m[0]*m2.m[2]  + m1.m[1]*m2.m[6]
    + m1.m[2]*m2.m[10] + m1.m[3]*m2.m[14];
  temp.m[3] 
    = m1.m[0]*m2.m[3]  + m1.m[1]*m2.m[7] 
    + m1.m[2]*m2.m[11] + m1.m[3]*m2.m[15];

  temp.m[4]   
    = m1.m[4]*m2.m[0]   + m1.m[5]*m2.m[4] 
    + m1.m[6]*m2.m[8] + m1.m[7]*m2.m[12];
  temp.m[5] 
    = m1.m[4]*m2.m[1]   + m1.m[5]*m2.m[5] 
    + m1.m[6]*m2.m[9] + m1.m[7]*m2.m[13];
  temp.m[6] 
    = m1.m[4]*m2.m[2]    + m1.m[5]*m2.m[6]
    + m1.m[6]*m2.m[10] + m1.m[7]*m2.m[14];
  temp.m[7] 
    = m1.m[4]*m2.m[3]    + m1.m[5]*m2.m[7] 
    + m1.m[6]*m2.m[11] + m1.m[7]*m2.m[15];

  temp.m[8]   
    = m1.m[8]*m2.m[0]   + m1.m[9]*m2.m[4] 
    + m1.m[10]*m2.m[8] + m1.m[11]*m2.m[12];
  temp.m[9] 
    = m1.m[8]*m2.m[1]   + m1.m[9]*m2.m[5] 
    + m1.m[10]*m2.m[9] + m1.m[11]*m2.m[13];
  temp.m[10] 
    = m1.m[8]*m2.m[2]    + m1.m[9]*m2.m[6]
    + m1.m[10]*m2.m[10] + m1.m[11]*m2.m[14];
  temp.m[11] 
    = m1.m[8]*m2.m[3]    + m1.m[9]*m2.m[7] 
    + m1.m[10]*m2.m[11] + m1.m[11]*m2.m[15];

  temp.m[12]   
    = m1.m[12]*m2.m[0]   + m1.m[13]*m2.m[4] 
    + m1.m[14]*m2.m[8] + m1.m[15]*m2.m[12];
  temp.m[13] 
    = m1.m[12]*m2.m[1]   + m1.m[13]*m2.m[5] 
    + m1.m[14]*m2.m[9] + m1.m[15]*m2.m[13];
  temp.m[14] 
    = m1.m[12]*m2.m[2]    + m1.m[13]*m2.m[6]
    + m1.m[14]*m2.m[10] + m1.m[15]*m2.m[14];
  temp.m[15] 
    = m1.m[12]*m2.m[3]    + m1.m[13]*m2.m[7] 
    + m1.m[14]*m2.m[11] + m1.m[15]*m2.m[15];
#endif
    return temp;
}

/* input: a tmatrix m2
 * side effects: the tmatrix pointed to by this will be postmultiplied
 * by m2
 * output: returns the changed tmatrix pointed to by this */
tmatrix &tmatrix::operator*=(const tmatrix &m2) {
  double temp[16];
  register int i;
  
  for (i = 0; i < 16; i+=4) {
    temp[i]	  = m[i]*m2.m[0]   + m[i+1]*m2.m[4] 
	+ m[i+2]*m2.m[8] + m[i+3]*m2.m[12];
    temp[i+1] = m[i]*m2.m[1]   + m[i+1]*m2.m[5] 
	+ m[i+2]*m2.m[9] + m[i+3]*m2.m[13];
    temp[i+2] = m[i]*m2.m[2]    + m[i+1]*m2.m[6] 
	+ m[i+2]*m2.m[10] + m[i+3]*m2.m[14];
    temp[i+3] = m[i]*m2.m[3]    + m[i+1]*m2.m[7] 
	+ m[i+2]*m2.m[11] + m[i+3]*m2.m[15];
  }
  for(i = 0; i < 16; i++) {
    m[i] = temp[i];
  }
  return *this;
}

/* input: an ostream and a tmatrix
 * side effect: sends the elements of the tmatrix to the ostream
 * output: returns a reference to the ostream. */
ostream &operator<<(ostream &o, const tmatrix &m) {
  register int i;

  for (i = 0; i < 16; i++) {
    o << m.m[i] << ' ';
    if ((i&3) == 3) o << '\n';
  }
  return o;
}

/* input: an istream and a tmatrix
 * side effect: the elements of the tmatrix will be read from the
 * istream
 * output: returns a reference to the istream
 * assumptions: sixteen valid real numbers must be read from the
 * istream
 * on error: undefined */
istream &operator>>(istream &i, tmatrix &m) {
  register int j;
  for (j = 0; j < 16; j++) {
    i >> m.m[j];
  }
  return i;
}

/* input: a reference to an ostream and a tmatrix
 * output: prints the elements of the tmatrix to the ostream */
void tmatrix::debug(ostream &o) const {
  register int i;

  for (i = 0; i < 16; i += 4) {
    o << "[" << m[i] << " " << m[i+1] << " ";
    o << m[i+2] << " " << m[i+3] << "]\n";
  }
}

/* input: a file pointer and a tmatrix
 * output: pretty-prints the elements of the tmatrix to the file specified
 * by the file pointer. */
void tmatrix::debug(FILE *fp) const {
  register int i;
  
  for (i = 0; i < 16; i+=4) {
    fprintf(fp, "[%12.6lf %12.6lf %12.6lf %12.6lf]\n", 
	    m[i], m[i+1], m[i+2], m[i+3]);
  }
}

int tmatrix::read(FILE *infile) {
  register int i;

  for (i = 0; i < 16; i += 4) {
    if (fscanf(infile, "%lf %lf %lf %lf",
	       &m[i], &m[i+1], &m[i+2], &m[i+3]) != 4) {
      return 0;
    }
  }
  return 1;
}

void tmatrix::write(FILE *outfile) const {
  register int i;
  
  for (i = 0; i < 16; i+=4) {
    fprintf(outfile, "%12.6lf %12.6lf %12.6lf %12.6lf\n", 
	    m[i], m[i+1], m[i+2], m[i+3]);
  }
}

void tmatrix::getTranspose(double d[16]) {
  int i, j;
  for (i = 0; i < 4; i++) {
    for (j = 0; j < 4; j++) {
      d[i+(j<<2)] = m[(i<<2)+j];
    }
  }
}

void tmatrix::getTranspose(float d[16]) {
  int i, j;
  for (i = 0; i < 4; i++) {
    for (j = 0; j < 4; j++) {
      d[i+(j<<2)] = m[(i<<2)+j];
    }
  }
}

#if 0
void tmatrix::getQuaternion(double q[4]) {
  double kx, ky, kz, kx0, ky0, kz0, nm, s;
  int add;
  tmatrix &t = *this;

  q[0] = sqrt(t[0][0] + t[1][1] + t[2][2])/2;
  kx = t[2][0] - t[1][2];
  ky = t[0][2] - t[2][0];	
  kz = t[1][0] - t[0][1];	

  if (t[0][0] >= t[1][1] && t[0][0] >= t[2][2]) {
    kx0 = t[0][0] - t[1][1] - t[2][2] + 0;
    ky0 = t[1][0] + t[0][1];		
    kz0 = t[2][0] + t[0][2];		
    add = (kx >= 0);
  } else if (t[1][1] >= t[2][2]) {
    kx0 = t[1][0] + t[0][1];		
    ky0 = t[1][1] - t[0][0] - t[2][2] + 0;	
    kz0 = t[2][1] + t[1][2];		
    add = (ky >= 0);
  } else {
    kx0 = t[2][0] + t[0][2];		
    ky0 = t[2][1] + t[1][2];		
    kz0 = t[2][2] - t[0][0] - t[1][1] + 0;	
    add = (kz >= 0);
  }
  
  if (add) {
    kx = kx + kx0;
    ky = ky + ky0;
    kz = kz + kz0;
  } else {
    kx = kx - kx0;
    ky = ky - ky0;
    kz = kz - kz0;
  }
  nm = sqrt(sq(kx) + sq(ky) + sq(kz));
  s = sqrt(1 - sq(q[0])) / nm;
  q[1] = s*kx;
  q[2] = s*ky; 
  q[3] = s*kz;
}

void tmatrix::getQuaternion(double q[4]) {
  double r, i, j, k;
  tmatrix &m = *this;

  r = (1 + m[0][0] + m[1][1] + m[2][2]) / 4;

  if (r > 1e-6) {
    r = sqrt(r);
    double r4 = 4*r;

    i = (m[2][1] - m[1][2]) / r4;
    j = (m[0][2] - m[2][0]) / r4;
    k = (m[1][0] - m[0][1]) / r4;
  } else {
    r = 0;
    i = -(m[1][1] + m[2][2]) / 2;
    
    if (i > 1e-6) {
      i = sqrt(i);
      j = m[1][0] / (2*i);
      k = m[2][0] / (2*i);
    } else {
      i = 0;
      j = (1 - m[2][2]) / 2;
      
      if (j > 1e-6) {
	j = sqrt(j);
	k = m[2][1] / (2*j);
      } else {
	j = 0;
	k = 1;
      }
    }
  }

  q[0] = r;
  q[1] = i;
  q[2] = j;
  q[3] = k;
}

void tmatrix::setRotation(double d[4]) {
  tmatrix &t = *this;
  t[0][0] = 1.0-2.0*(sq(d[2]) + sq(d[3]));
  t[0][1] = 2.0*(d[1]*d[2]-d[0]*d[3]);
  t[0][2] = 2.0*(d[1]*d[3]+d[0]*d[2]);
  t[1][0] = 2.0*(d[1]*d[2]+d[0]*d[3]);
  t[1][1] = 1.0-2.0*(sq(d[1]) + sq(d[3]));
  t[1][2] = 2.0*(d[2]*d[3]-d[0]*d[1]);
  t[2][0] = 2.0*(d[1]*d[3]-d[0]*d[2]);
  t[2][1] = 2.0*(d[2]*d[3]+d[0]*d[1]);
  t[2][2] = 1.0-2.0*(sq(d[1])+sq(d[2]));
}
#endif

