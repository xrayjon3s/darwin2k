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

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <peisupport/matrix.h>
#include <linkForce.h>

triple ptArr[1000];
int indexArr[1000];
int np = 0;
int nindex = 0;

void addSegment(const triple &pt1, const triple &pt2) {
  ptArr[np++] = pt1;
  ptArr[np++] = pt2;
  indexArr[nindex++] = 2;
}

void writeIvFile(const char *fname) {
  FILE *fp;
  int i;
  fp = fopen(fname, "w");

  if (fp) {
    printf("writing file %s\n", fname);
  } else {
    printf("couldn't open file %s\n", fname);
    return;
  }
  
  /*
   * write header stuff
   */
  fprintf(fp, "#Inventor V2.0 ascii\n");
  fprintf(fp, "Separator {\n");
  fprintf(fp, "\tShapeHints {\n");
  fprintf(fp, "\t\tvertexOrdering COUNTERCLOCKWISE\n");
  fprintf(fp, "\t\tshapeType UNKNOWN_SHAPE_TYPE\n");
  fprintf(fp, "\t\tfaceType CONVEX\n");
  fprintf(fp, "\t}\n");
  
  fprintf(fp, "\tMaterialBinding {\n");
  fprintf(fp, "\t\tvalue OVERALL\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tDrawStyle {\n");
  fprintf(fp, "\t\tstyle LINES\n");
  fprintf(fp, "\t\tpointSize 2\n");
  fprintf(fp, "\t}\n");


  

  fprintf(fp, "\tSeparator {\n");
  fprintf(fp, "\t\tMaterial {\n");
  fprintf(fp, "\t\t\tambientColor 1.0 1.0 1.0\n");
  fprintf(fp, "\t\t\tdiffuseColor 1.0 1.0 1.0\n");
  fprintf(fp, "\t\t}\n");

  fprintf(fp, "\t\tCoordinate3 {\n");
  fprintf(fp, "\t\t\tpoint [\n");
  for (i = 0; i < np; i++) {
    fprintf(fp, "\t\t\t\t%.4f %.4f %.4f,\n", 
	    ptArr[i](0), ptArr[i](1), ptArr[i](2));
  }
  fprintf(fp, "\t\t\t]\n");
  fprintf(fp, "\t\t}\n");

  fprintf(fp, "\t\tLineSet {\n");
  fprintf(fp, "\t\t\tstartIndex 0\n");
  fprintf(fp, "\t\t\tnumVertices [\n");
  for (i = 0; i < nindex-1; i++) {
    fprintf(fp, "%d, ", indexArr[i]);
  }
  fprintf(fp, "%d\n", indexArr[i]);
  fprintf(fp, "\t\t\t]\n");

  fprintf(fp, "\t\t}\n");
  fprintf(fp, "\t}\n");

  // draw axes

  fprintf(fp, "\tMaterial {\n");
  fprintf(fp, "\t\tambientColor 0.0 0.0 1.0\n");
  fprintf(fp, "\t\tdiffuseColor 0.0 0.0 1.0\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tDrawStyle {\n");
  fprintf(fp, "\t\tstyle LINES\n");
  fprintf(fp, "\t\tlineWidth 3.0\n");
  fprintf(fp, "\t}\n");

  fprintf(fp, "\tCoordinate3 {\n");
  fprintf(fp, "\t\tpoint [\n");
  fprintf(fp, "\t\t\t0 0 0,\n");
  fprintf(fp, "\t\t\t1 0 0,\n");
  fprintf(fp, "\t\t\t0 0 0,\n");
  fprintf(fp, "\t\t\t0 0.75 0,\n");
  fprintf(fp, "\t\t\t0 0 0,\n");
  fprintf(fp, "\t\t\t0 0 0.5\n");
  fprintf(fp, "\t\t]\n");
  fprintf(fp, "\t}\n");
  fprintf(fp, "\tLineSet {}\n");

  fprintf(fp, "}\n");
  fclose(fp);

  nindex = np = 0;
}


void gtest(void) {
  triple p1(0.1, 0.1, 0.1);
  triple p2(2.1, 0.1, 0.1);
  triple F2(0, 0, 0);
  triple N2(100, 0, 0);
  triple vDot(0, 1, 0);
  triple omega(0, 0, 0);
  triple omegaDot(0, 0, 0);
  matrix I = matrix::unity(3);
  triple pc(1.0, 0.0, 0.0);
  double m = 10.0, d;
  triple f, n;
  triple temp;
  int i;

  pc += p1;
  I(0, 0) = I(1, 1) = I(2, 2) = 0.0;

  linkForceContext lf(NULL, NULL, NULL, 
		      p1, p2, pc, F2, N2, vDot, omega, omegaDot, m, I);

  triple def;
  quaternion q;
 
  double od = 0.1, id = 0.09;
  double Iy = M_PI*(pow(od, 4) - pow(id, 4))/64;
  double J = M_PI*pow(od, 4)*(1-pow(id/od, 4));
  double A = M_PI*(od*od - id*id);
  double E = 71e9;
  double G = 26e9;

  printf("Iy: %g\nJ: %g\nA: %g\n", Iy, J, A);

  lf.computeDeflection(0, 2, triple(1, 0, 0), triple(0, 1, 0),
		       triple(0, 0, 1), Iy, Iy, J, A, E, G,
		       def, q);
  

  clock_t start, end;
  double elapsed;

#if 0
  //////////////////////////////////////////////////////////////////////

  start = clock();
  d = 0.5;

  for (i = 0; i < 5000; i++) {
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
    lf.computeForce(d, &f);
  }

  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("computeForce: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);

  //////////////////////////////////////////////////////////////////////

  start = clock();
  d = 0.5;

  for (i = 0; i < 5000; i++) {
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
    lf.computeForce(d, &f, &temp);
  }

  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("computeForce: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);

  //////////////////////////////////////////////////////////////////////

  start = clock();
  d = 0.5;

  for (i = 0; i < 5000; i++) {
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
    lf.computeMoment(d, &f);
  }

  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("computeMoment: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);


  //////////////////////////////////////////////////////////////////////

  start = clock();
  d = 0.5;

  for (i = 0; i < 5000; i++) {
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
    lf.computeMoment(d, &f, &temp);
  }

  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("computeMoment: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);

  for (d = 0; d <= lf.l; d += 0.1) {
    triple xp = lf.p1 + d*lf.x;
    lf.computeForce(d, &f);
    lf.computeMoment(d, &n);
    addSegment(xp, xp+triple(f(0)/5, 0, 0));
    addSegment(xp, xp+triple(0, f(1)/5, 0));
    addSegment(xp, xp+triple(0, 0, f(2)/5));

    xp += triple(0, 5, 0);
    addSegment(xp, xp+triple(n(0)/5, 0, 0));
    addSegment(xp, xp+triple(0, n(1)/5, 0));
    addSegment(xp, xp+triple(0, 0, n(2)/5));
  }

  triple xp;
  triple max;
  double dmax;
  triple dir1(0, 0, 1);
  triple dir2(0, 1, 0);
  triple dir3(0, 0, 1);


  /////////////////////////////////////////////////////////////////////	

  start = clock();
  for (i = 0; i < 5000; i++) {
    d = lf.findMaxForce(0, lf.l, dir1, dmax);
    d = lf.findMaxForce(0, lf.l, dir2, dmax);
    d = lf.findMaxForce(0, lf.l, dir3, dmax);
    d = lf.findMaxForce(0, lf.l, dir1, dmax);
    d = lf.findMaxForce(0, lf.l, dir2, dmax);
    d = lf.findMaxForce(0, lf.l, dir3, dmax);
    d = lf.findMaxForce(0, lf.l, dir1, dmax);
    d = lf.findMaxForce(0, lf.l, dir2, dmax);
    d = lf.findMaxForce(0, lf.l, dir3, dmax);
    d = lf.findMaxForce(0, lf.l, dir1, dmax);
  }
  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("findMaxForce: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);


  /////////////////////////////////////////////////////////////////////	

  start = clock();
  for (i = 0; i < 5000; i++) {
    d = lf.findMaxMoment(0, lf.l, dir1, dmax);
    d = lf.findMaxMoment(0, lf.l, dir2, dmax);
    d = lf.findMaxMoment(0, lf.l, dir3, dmax);
    d = lf.findMaxMoment(0, lf.l, dir1, dmax);
    d = lf.findMaxMoment(0, lf.l, dir2, dmax);
    d = lf.findMaxMoment(0, lf.l, dir3, dmax);
    d = lf.findMaxMoment(0, lf.l, dir1, dmax);
    d = lf.findMaxMoment(0, lf.l, dir2, dmax);
    d = lf.findMaxMoment(0, lf.l, dir3, dmax);
    d = lf.findMaxMoment(0, lf.l, dir1, dmax);
  }
  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("findMaxMoment: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);


  //////////////////////////////////////////////////////////////////////       

  start = clock();
  for (i = 0; i < 5000; i++) {
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
    d = lf.findMaxShearForce(0, lf.l, max);
  }
  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("findMaxShearForce: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);


  //////////////////////////////////////////////////////////////////////       

  start = clock();
  for (i = 0; i < 5000; i++) {
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
    d = lf.findMaxBendingMoment(0, lf.l, max);
  }
  end = clock();
  elapsed = (end-start)/(double)CLOCKS_PER_SEC;

  printf("findMaxBendingMoment: %g ms/call, %g calls/sec\n",
	 elapsed/50, 50000/elapsed);
#endif

#if 0
  d = lf.findMaxMoment(0, lf.l, dir, dmax);
  xp = lf.p1 + d*lf.x + triple(0, 5, 0);

  addSegment(xp, xp+dmax*dir/4);
  printf("bending: d = %g max = (%g %g %g)\n", d, max(0), max(1), max(2));

  writeIvFile("force.iv");

  for (d = 0; d <= lf.l; d += 0.1) {
    triple xp = lf.p1 + d*lf.x;
    lf.computeForce(d, &f);
    lf.computeMoment(d, &n);

    addSegment(xp, xp+f/5);

    xp += triple(0, 5, 0);
    addSegment(xp, xp+n/5);
  }

  writeIvFile("rforce.iv");
#endif
}

double eval(double a[4], double x) {
  int i;
  double y = 0;

  for (i = 0; i < 4; i++) {
    y *= x;
    y += a[i];
  }

  return y;
}

double deriv(double a[4], double x) {
  return 3*a[0]*x*x + 2*a[1]*x + a[2];
}

void main(int argc, char *argv[]) {
  int i;
  double a[4] = {0, 0, 0, 0};
  double d1 = 1; 
  double d2 = 3;

  if (argc != 5) {
    gtest();
    exit(-1);
  }

  for (i = 0; i < 4; i++) {
    a[i] = atof(argv[i+1]);
  }

  printf("%gx^3 + %gx^2 + %gx + %g\n", a[0], a[1], a[2], a[3]);
  
  double f1 = eval(a, d1);
  double f2 = eval(a, d2);
  double df1 = deriv(a, d1);
  double df2 = deriv(a, d2);

  printf("at %g: f = %g, f' = %g\n", d1, f1, df1);
  printf("at %g: f = %g, f' = %g\n", d2, f2, df2);
  
  double max;
  double dmax = findCubicMax(d1, d2, f1, f2, df1, df2, max);

  printf("max: %g   (at d = %g)\n", max, dmax);

  FILE *fp = fopen("poly.dat", "w");
  for (double d = d1; d <= d2; d += 0.01) {
    fprintf(fp, "%g %g\n", d, eval(a, d));
  }
  fclose(fp);
}
