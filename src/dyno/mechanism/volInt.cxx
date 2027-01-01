

	/*******************************************************
        *                                                      *
	*  volInt.c                                            *
	*                                                      *
	*  This code computes volume integrals needed for      *
	*  determining mass properties of polyhedral bodies.   *
	*                                                      *
	*  For more information, see the accompanying README   *
	*  file, and the paper                                 *
	*                                                      *
	*  Brian Mirtich, "Fast and Accurate Computation of    *
	*  Polyhedral Mass Properties," journal of graphics    *
	*  tools, volume 1, number 1, 1996.                    *
	*                                                      *
	*  This source code is public domain, and may be used  *
	*  in any way, shape or form, free of charge.          *
	*                                                      *
	*  Copyright 1995 by Brian Mirtich                     *
	*                                                      *
	*  mirtich@cs.berkeley.edu                             *
	*  http://www.cs.berkeley.edu/~mirtich                 *
        *                                                      *
	*******************************************************/

/*
	Revision history

	26 Jan 1996	Program creation.

	 3 Aug 1996	Corrected bug arising when polyhedron density
			is not 1.0.  Changes confined to function main().
			Thanks to Zoran Popovic for catching this one.

	27 May 1997     Corrected sign error in translation of inertia
	                product terms to center of mass frame.  Changes 
			confined to function main().  Thanks to 
			Chris Hecker.

         8 March 2001   Converted to dyno data structures by Chris Leger
*/



#include <stdio.h>
#include <string.h>
#include <math.h>
#include "dynoLocal.h"

/*
   ============================================================================
   constants
   ============================================================================
*/

#define X 0
#define Y 1
#define Z 2

/*
   ============================================================================
   macros
   ============================================================================
*/

#define SQR(x) ((x)*(x))
#define CUBE(x) ((x)*(x)*(x))

/*
   ============================================================================
   globals
   ============================================================================
*/

static thread_local int A;   /* alpha */
static thread_local int B;   /* beta */
static thread_local int C;   /* gamma */

/* projection integrals */
static thread_local double P1, Pa, Pb, Paa, Pab, Pbb, Paaa, Paab, Pabb, Pbbb;

/* face integrals */
static thread_local double Fa, Fb, Fc, Faa, Fbb, Fcc, Faaa, Fbbb, Fccc, Faab, Fbbc, Fcca;

/* volume integrals */
static thread_local double T0, T1[3], T2[3], TP[3];


/*
   ============================================================================
   compute mass properties
   ============================================================================
*/


/* compute various integrations over projection of face */
void compProjectionIntegrals(polyhedronFace *f) {
  double a0, a1, da;
  double b0, b1, db;
  double a0_2, a0_3, a0_4, b0_2, b0_3, b0_4;
  double a1_2, a1_3, b1_2, b1_3;
  double C1, Ca, Caa, Caaa, Cb, Cbb, Cbbb;
  double Cab, Kab, Caab, Kaab, Cabb, Kabb;
  int i;

  P1 = Pa = Pb = Paa = Pab = Pbb = Paaa = Paab = Pabb = Pbbb = 0.0;

  for (i = 0; i < isize(f->indices); i++) {
    a0 = f->mp->pts[f->indices[i]](A);
    b0 = f->mp->pts[f->indices[i]](B);
    a1 = f->mp->pts[f->indices[(i+1) % isize(f->indices)]](A);
    b1 = f->mp->pts[f->indices[(i+1) % isize(f->indices)]](B);
    da = a1 - a0;
    db = b1 - b0;
    a0_2 = a0 * a0; a0_3 = a0_2 * a0; a0_4 = a0_3 * a0;
    b0_2 = b0 * b0; b0_3 = b0_2 * b0; b0_4 = b0_3 * b0;
    a1_2 = a1 * a1; a1_3 = a1_2 * a1; 
    b1_2 = b1 * b1; b1_3 = b1_2 * b1;

    C1 = a1 + a0;
    Ca = a1*C1 + a0_2; Caa = a1*Ca + a0_3; Caaa = a1*Caa + a0_4;
    Cb = b1*(b1 + b0) + b0_2; Cbb = b1*Cb + b0_3; Cbbb = b1*Cbb + b0_4;
    Cab = 3*a1_2 + 2*a1*a0 + a0_2; Kab = a1_2 + 2*a1*a0 + 3*a0_2;
    Caab = a0*Cab + 4*a1_3; Kaab = a1*Kab + 4*a0_3;
    Cabb = 4*b1_3 + 3*b1_2*b0 + 2*b1*b0_2 + b0_3;
    Kabb = b1_3 + 2*b1_2*b0 + 3*b1*b0_2 + 4*b0_3;

    P1 += db*C1;
    Pa += db*Ca;
    Paa += db*Caa;
    Paaa += db*Caaa;
    Pb += da*Cb;
    Pbb += da*Cbb;
    Pbbb += da*Cbbb;
    Pab += db*(b1*Cab + b0*Kab);
    Paab += db*(b1*Caab + b0*Kaab);
    Pabb += da*(a1*Cabb + a0*Kabb);
  }

  P1 /= 2.0;
  Pa /= 6.0;
  Paa /= 12.0;
  Paaa /= 20.0;
  Pb /= -6.0;
  Pbb /= -12.0;
  Pbbb /= -20.0;
  Pab /= 24.0;
  Paab /= 60.0;
  Pabb /= -60.0;
}

void compFaceIntegrals(polyhedronFace *f) {
  double *n, w;
  double k1, k2, k3, k4;

  compProjectionIntegrals(f);

  w = -f->d;
  n = f->n.data();
  k1 = 1 / n[C]; k2 = k1 * k1; k3 = k2 * k1; k4 = k3 * k1;

  Fa = k1 * Pa;
  Fb = k1 * Pb;
  Fc = -k2 * (n[A]*Pa + n[B]*Pb + w*P1);

  Faa = k1 * Paa;
  Fbb = k1 * Pbb;
  Fcc = k3 * (SQR(n[A])*Paa + 2*n[A]*n[B]*Pab + SQR(n[B])*Pbb
	 + w*(2*(n[A]*Pa + n[B]*Pb) + w*P1));

  Faaa = k1 * Paaa;
  Fbbb = k1 * Pbbb;
  Fccc = -k4 * (CUBE(n[A])*Paaa + 3*SQR(n[A])*n[B]*Paab 
	   + 3*n[A]*SQR(n[B])*Pabb + CUBE(n[B])*Pbbb
	   + 3*w*(SQR(n[A])*Paa + 2*n[A]*n[B]*Pab + SQR(n[B])*Pbb)
	   + w*w*(3*(n[A]*Pa + n[B]*Pb) + w*P1));

  Faab = k1 * Paab;
  Fbbc = -k2 * (n[A]*Pabb + n[B]*Pbbb + w*Pbb);
  Fcca = k3 * (SQR(n[A])*Paaa + 2*n[A]*n[B]*Paab + SQR(n[B])*Pabb
	 + w*(2*(n[A]*Paa + n[B]*Pab) + w*Pa));
}

thread_local int volIntCnt = 0;
thread_local int bkpt = -1;

void compVolumeIntegrals(mpoly *p) {
  polyhedronFace *f;
  double nx, ny, nz;
  int i;

  T0 = T1[X] = T1[Y] = T1[Z] 
     = T2[X] = T2[Y] = T2[Z] 
     = TP[X] = TP[Y] = TP[Z] = 0;

  for (i = 0; i < isize(p->faces); i++) {
    volIntCnt++;
    if (volIntCnt > bkpt && bkpt > 0) {
      logPrintf("at breakpoint\n");
    }


    f = &p->faces[i];
    if (abs(f->n) < 1e-6) continue;

    nx = fabs(f->n(X));
    ny = fabs(f->n(Y));
    nz = fabs(f->n(Z));
    if (nx > ny && nx > nz) C = X;
    else C = (ny > nz) ? Y : Z;
    A = (C + 1) % 3;
    B = (A + 1) % 3;

    compFaceIntegrals(f);

    T0 += f->n(X) * ((A == X) ? Fa : ((B == X) ? Fb : Fc));

    T1[A] += f->n(A) * Faa;
    T1[B] += f->n(B) * Fbb;
    T1[C] += f->n(C) * Fcc;
    T2[A] += f->n(A) * Faaa;
    T2[B] += f->n(B) * Fbbb;
    T2[C] += f->n(C) * Fccc;
    TP[A] += f->n(A) * Faab;
    TP[B] += f->n(B) * Fbbc;
    TP[C] += f->n(C) * Fcca;
  }

  T1[X] /= 2; T1[Y] /= 2; T1[Z] /= 2;
  T2[X] /= 3; T2[Y] /= 3; T2[Z] /= 3;
  TP[X] /= 2; TP[Y] /= 2; TP[Z] /= 2;
}


/*
   ============================================================================
   main
   ============================================================================
*/


int computeInertialsVolInt(mpoly *mp, double &mass, 
			   triple &com, matrix3 &Ibody,
			   int translateToCom) {
  compVolumeIntegrals(mp);

#if 0
  printf("computeInertialsVolInt");
  printf("\nT1 =   %+20.6f\n\n", T0);

  printf("Tx =   %+20.6f\n", T1[X]);
  printf("Ty =   %+20.6f\n", T1[Y]);
  printf("Tz =   %+20.6f\n\n", T1[Z]);
  
  printf("Txx =  %+20.6f\n", T2[X]);
  printf("Tyy =  %+20.6f\n", T2[Y]);
  printf("Tzz =  %+20.6f\n\n", T2[Z]);

  printf("Txy =  %+20.6f\n", TP[X]);
  printf("Tyz =  %+20.6f\n", TP[Y]);
  printf("Tzx =  %+20.6f\n\n", TP[Z]);
#endif
  mass = mp->density * T0;

  /* compute center of mass */
  com(X) = T1[X] / T0;
  com(Y) = T1[Y] / T0;
  com(Z) = T1[Z] / T0;

  /* compute inertia tensor */
  Ibody(X, X) = mp->density * (T2[Y] + T2[Z]);
  Ibody(Y, Y) = mp->density * (T2[Z] + T2[X]);
  Ibody(Z, Z) = mp->density * (T2[X] + T2[Y]);
  Ibody(X, Y) = Ibody(Y, X) = - mp->density * TP[X];
  Ibody(Y, Z) = Ibody(Z, Y) = - mp->density * TP[Y];
  Ibody(Z, X) = Ibody(X, Z) = - mp->density * TP[Z];

  if (translateToCom) {
    /* translate inertia tensor to center of mass */
    Ibody(X, X) -= mass * (com(Y)*com(Y) + com(Z)*com(Z));
    Ibody(Y, Y) -= mass * (com(Z)*com(Z) + com(X)*com(X));
    Ibody(Z, Z) -= mass * (com(X)*com(X) + com(Y)*com(Y));
    Ibody(X, Y) = Ibody(Y, X) += mass * com(X) * com(Y); 
    Ibody(Y, Z) = Ibody(Z, Y) += mass * com(Y) * com(Z); 
    Ibody(Z, X) = Ibody(X, Z) += mass * com(Z) * com(X); 
  }

#if 0
  logPrintf("mass: %f\n", mass);
  PRINT_TRIPLE(com);
  PRINT_MATRIX(Ibody);
#endif

  return 1;
}
