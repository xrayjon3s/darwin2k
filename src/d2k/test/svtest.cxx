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

#include <globals.h>
#include <ptrList.h>
#include <peisupport/matrix.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>

void main(void) {
  double d = 0.5;
  triple t1(1, 1, 1);
  svTriple *s1 = new svTriple(2);
  svTriple *s2 = new svTriple(2);
  svScalar *sc1 = new svScalar(2);

  s1->name = "s1";
  s2->name = "s2";
  sc1->name = "sc1";

  s1->set(triple(0, 0, 1));
  s2->set(triple(0, 1, 1));
  s1->v[0][1] = 2;
  
  sc1->set(3);
  sc1->v[1] = -1;

  printf("s1 = ");
  s1->printVal();

  printf("\ns2 = ");
  s2->printVal();

  printf("\nsc1 = ");
  sc1->printVal();

  matrix m(3, 3);

  m(0, 0) = 1; m(0, 1) = 2; m(0, 2) = 3;
  m(1, 0) = 0; m(1, 1) = 1; m(1, 2) = 0;
  m(2, 0) = 2; m(2, 1) = 0; m(2, 2) = 1;

  svTripleResult *sum = new svTripleResult(2);
  sum->name = "sum";
  sum->ref();
  *sum = *s1 + *s2;
  printf("\n\nsum: \n");
  sum->printExpr();
  sum->eval();
  sum->printVal();
  
  svTripleResult *sum2 = new svTripleResult(2);
  sum2->name = "sum2";
  sum2->ref();
  *sum2 = t1 + *s1;
  printf("\n\nsum2: \n");
  sum2->printExpr();
  sum2->eval();
  sum2->printVal();
  
  svTripleResult *sum3 = new svTripleResult(2);
  sum3->name = "sum3";
  sum3->ref();
  *sum3 = *s1 + t1;
  printf("\n\nsum3: \n");
  sum3->printExpr();
  sum3->eval();
  sum3->printVal();
  
  svTripleResult *diff1 = new svTripleResult(2);
  diff1->name = "diff1";
  diff1->ref();
  *diff1 = *s1 - *s2;
  printf("\n\ndiff1: \n");
  diff1->printExpr();
  diff1->eval();
  diff1->printVal();

  svTripleResult *diff2 = new svTripleResult(2);
  diff2->name = "diff2";
  diff2->ref();
  *diff2 = t1 - *s1;
  printf("\n\ndiff2: \n");
  diff2->printExpr();
  diff2->eval();
  diff2->printVal();

  svTripleResult *diff3 = new svTripleResult(2);
  diff3->name = "diff3";
  diff3->ref();
  *diff3 = *s1 - t1;
  printf("\n\ndiff3: \n");
  diff3->printExpr();
  diff3->eval();
  diff3->printVal();

  svTripleResult *cp = new svTripleResult(2);
  cp->name = "cp";
  cp->ref();
  *cp = *s1 ^ t1;
  printf("\n\ncp: \n");
  cp->printExpr();
  cp->eval();
  cp->printVal();

  svTripleResult *rcp = new svTripleResult(2);
  rcp->name = "rcp";
  rcp->ref();
  *rcp = t1 ^ *s1;
  printf("\n\nrcp: \n");
  rcp->printExpr();
  rcp->eval();
  rcp->printVal();

  svScalarResult *dot = new svScalarResult(2);
  dot->name = "dot";
  dot->ref();
  *dot = t1 * *s1;
  printf("\n\ndot: \n");
  dot->printExpr();
  dot->eval();
  dot->printVal();

  svScalarResult *dot2 = new svScalarResult(2); 
  dot2->name = "dot2";
  dot2->ref();
  *dot2 = *s1 * t1;
  printf("\n\ndot2: \n");
  dot2->printExpr();
  dot2->eval();
  dot2->printVal();

  svTripleResult *mult1 = new svTripleResult(2);
  mult1->name = "mult1";
  mult1->ref();
  *mult1 = *sc1 * t1;
  printf("\n\nmult1: \n");
  mult1->printExpr();
  mult1->eval();
  mult1->printVal();
  
  svTripleResult *mult2 = new svTripleResult(2);
  mult2->ref();
  mult2->name = "mult2";
  *mult2 = d * *s1;
  printf("\n\nmult2: \n");
  mult2->printExpr();
  mult2->eval();
  mult2->printVal();
  
  svTripleResult *mult3 = new svTripleResult(2);
  mult3->name = "mult3";
  mult3->ref();
  *mult3 = t1 * (*sc1);
  printf("\n\nmult3: \n");
  mult3->printExpr();
  mult3->eval();
  mult3->printVal();

  svTripleResult *mult4 = new svTripleResult(2);
  mult4->name = "mult4";
  mult4->ref();
  *mult4 = *s1 * d;
  printf("\n\nmult4: \n");
  mult4->printExpr();
  mult4->eval();
  mult4->printVal();

  svTripleResult *div = new svTripleResult(2);
  div->ref();
  div->name = "div";
  *div = *s1 / d;
  printf("\n\ndiv: \n");
  div->printExpr();
  div->eval();
  div->printVal();

  svTripleResult *mm = new svTripleResult(2);
  mm->ref();
  mm->name = "mm";
  *mm = m * *s1;
  printf("\n\nmm: \n");
  mm->printExpr();
  mm->eval();
  mm->printVal();

  svTripleResult *res = new svTripleResult(2);
  res->ref();
  res->name = "res";
  *res = (*mm + *div) ^ t1;
  *res += *s2 - (*mult2 * d);
  *res += *s1;
  printf("\n\nres: \n");
  res->printExpr();
  res->eval();
  res->printVal();

  printf("mm->refs: %d\n", mm->numRefs());


  sum->unref(); 
  sum2->unref();
  sum3->unref();
  diff1->unref();
  diff2->unref();
  diff3->unref();
  cp->unref();
  rcp->unref();
  dot->unref();
  dot2->unref();
  mult1->unref();
  mult2->unref();
  mult3->unref();
  mult4->unref();
  div->unref();

  printf("---------------------------------------------\n");
  printf("\n[1] mm->refs: %d\n", mm->numRefs());
  mm->unref();
  printf("\n[2]mm->refs: %d\n", mm->numRefs());
  res->unref(); 
}   

