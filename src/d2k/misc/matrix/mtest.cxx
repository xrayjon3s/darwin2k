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
#include <peisupport/matrix.h>
#include <peisupport/quaternion.h>
#include <matrix.h>
#include <matrixAux.h>

#define QTEST 1
#define CHECK_MULT 0
#define DUMBASS 0
#define CHECK_VM 0


double checkDiff(matrix &m, smatrix &sm) {
  double sum = 0;
  int max = m.nrows() * m.ncols();
  double *p1, *p2;

  p1 = m.elem();
  p2 = sm.elem();

  for (int i = 0; i < max; i++, p1++, p2++) {
    sum += fabs(*p1 - *p2);
  }

  return sum;
}

double checkDiff(triple &t, striple &st) {
  double sum = 0;

  for (int i = 0; i < 3; i++) {
    sum += fabs(t(i) - st(i));
  }
  return sum;
}

double checkDiff(vector &mv, vector &v) {
  double sum = 0;

  for (int i = 0; i < v.size(); i++) {
    sum += fabs(v(i) - mv(i));
  }
  return sum;
}

double checkDiff(smatrix &m, smatrix &sm) {
  double sum = 0;
  int max = m.nrows() * m.ncols();
  double *p1, *p2;

  p1 = m.elem();
  p2 = sm.elem();

  for (int i = 0; i < max; i++, p1++, p2++) {
    sum += fabs(*p1 - *p2);
  }

  return sum;
}

void randomizeArr(double *p, int n, double max = 5) {
  for (int i = 0; i < n; i++) {
    p[i] = drand48()*max*2 - max;
  }
}

inline void randomizeMatrix(matrix &m) {
  randomizeArr(m.elem(), m.nrows()*m.ncols());
}

void copyMatrix(smatrix &sm, matrix m) {
  bcopy(m.elem(), sm.elem(), m.nrows()*m.ncols()*sizeof(double)); 
}

void copyTriple(striple &st, triple &t) {
  st(0) = t(0); st(1) = t(1); st(2) = t(2);
}

void copyVector(vector &v, vector &mv) {
  bcopy(&mv(0), v.elem(), v.size()*sizeof(double));
}

const int sz = 10;

double d1[4] = {1, 2, 3, 4};
double d2[4] = {5, 6, 7, 8};

void main(void) {
  double diff;

#if CHECK_MULT
  tmatrix tm(M_PI/5, -M_PI*0.6, M_PI*1.5,
	     -1.2, 2.4, -30);
  smatrix sm(tm), sm1(sz, sz), sm2(sz, sz), sm3(sz, sz), smi(sz, sz);
  matrix m(4, 4), m1(sz, sz), m2(sz, sz), m3(sz, sz);
    
  srand48(42);

  smi.makeIdentity();

  for (int i = 0; i < 1000; i++) {
    randomizeMatrix(m1);
    copyMatrix(sm1, m1); 
    if (checkDiff(m1, sm1) > 1e-9) printf("error1\n");

    randomizeMatrix(m2);
    copyMatrix(sm2, m2); 
    if (checkDiff(m2, sm2) > 1e-9) printf("error1\n");

    m3 = m1*m2;
    sm3 = sm1*sm2;

    diff = checkDiff(m3, sm3);
    if (fabs(diff) > 1e-9) {
      printf("diff1: %g\n", diff);
      PRINT_MATRIX(m3);
      printf("sm3:\n");
      sm3.print(stdout);
    }

    sm3 = sm1;
    sm3 *= sm2;

    diff = checkDiff(m3, sm3);
    if (fabs(diff) > 1e-9) {
      printf("diff2: %g\n", diff);
      PRINT_MATRIX(m3);
      printf("sm3:\n");
      sm3.print(stdout);
    }

    // +=
    sm3 += sm2;
    m3 += m2;
    diff = checkDiff(m3, sm3);
    if (fabs(diff) > 1e-9) {
      printf("diff +: %g\n", diff);
      PRINT_MATRIX(m3);
      printf("sm3:\n");
      sm3.print(stdout);
    }

    // -=
    sm3 -= sm1;
    m3 -= m1;
    diff = checkDiff(m3, sm3);
    if (fabs(diff) > 1e-9) {
      printf("diff -: %g\n", diff);
      PRINT_MATRIX(m3);
      printf("sm3:\n");
      sm3.print(stdout);
    }

    if (inverse(sm1, sm3, NULL, 1e-9)) {
      sm2 = sm1*sm3;
      diff = checkDiff(sm2, smi);
      if (diff > 1e-9) printf("idiff: %g\n", diff);
    } else printf("singular\n");
    
  }
#endif

#if CHECK_VM 
  smatrix sm(3, 3);
  matrix m(3, 3);
  triple t;
  striple st;
  vector mv(3);
  vector v(3);
 
  for (int i = 0; i < 1000; i++) {
    randomizeMatrix(m);
    copyMatrix(sm, m); 
    randomizeArr(&mv(0), 3);

    // copy mv into v, t, and st
    copyVector(v, mv);
    st = v;
    t = mv;

    triple tr = m*t;
    striple str = sm*st;
    diff = checkDiff(tr, str);
    if (diff > 1e-9) printf("diff1: %g\n", diff);

    vector vr = sm*v;
    vector mvr = m*mv;
    diff = checkDiff(mvr, vr);
    if (diff > 1e-9) printf("diff2: %g\n", diff);

    double d2 = vr*v;       
    double md2 = mvr*mv;
    if (fabs(d2-md2) > 1e-9) printf("diff3\n");

    vector v2 = vr^v;       
    vector mv2 = mvr^mv;
    if (checkDiff(mv2, v2)) printf("diff4\n");
    vcross(st, vr, v);
    if (checkDiff(mv2, v2)) printf("diff4-1\n");

    v2 = vr+v;       
    mv2 = mvr+mv;
    if (checkDiff(mv2, v2)) printf("diff4\n");
    vadd(v2, vr, v);
    if (checkDiff(mv2, v2)) printf("diff4-1\n");

    v2 = vr-v;       
    mv2 = mvr-mv;
    if (checkDiff(mv2, v2)) printf("diff5\n");
    vsub(v2, vr, v);
    if (checkDiff(mv2, v2)) printf("diff5-1\n");

    vr += v;
    mvr += mv;
    if (checkDiff(mvr, vr)) printf("diff6\n");

    vr *= 0.5;
    mvr *= 0.5;
    if (checkDiff(mvr, vr)) printf("diff7\n");

    vr /= abs(vr);
    mvr /= abs(mvr);
    if (checkDiff(mvr, vr)) printf("diff8\n");

    vr -= v;
    mvr -= mv;
    if (checkDiff(mvr, vr)) printf("diff9\n");
  }
  printf("i: %d\n", i);

#endif

#if QTEST
  for (int i = 0; i < 10000; i++) {
    quaternion q(drand48(), drand48(), drand48(), drand48());
    q /= abs(q);
    squaternion q2(q.r, q.i, q.j, q.k);
    triple t(drand48(), drand48(), drand48());
    striple st(t(0), t(1), t(2));

    triple t2 = q*t*(q^-1);
    striple st2 = q2*st*~q2;

    if (checkDiff(t2, st2) > 1e-9) printf("diff1\n");
    smatrix sm(q2);
    striple st3 = sm*st;
    if (abs(st3-st2) > 1e-9) printf("diff2\n");

    if (abs(squaternion(sm)-q2) > 1e-9) printf("diff3\n");

    st3 = (~q2)*st2*q2;
    if (abs(st3-st) > 1e-9) printf("diff4\n");
  }
  printf("qtest i: %d\n", i);
  
  
#endif
}
