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
#include <mathClasses.h>
#include <svd.h>

#define SIZE 20

void main(void) {
  matrix A(SIZE, SIZE);
  vector x(SIZE), b(SIZE);
  int rank;
  double omega;
  int i, j, n;

  srand48(12345);
  for (n = 0; n < 500; n++) {
  for (i = 0; i < SIZE; i++) {
    b(i) = drand48();
    for (j = 0; j < SIZE; j++) {
      A(i, j) = drand48()*10.0;
    }
  }

  doSVD(A, x, b, &rank, &omega, NULL, NULL, NULL);

  //LPRINT_VECTOR(x);
  //LPRINT_VECTOR(b);
  //  printf("rank: %d omega: %f\n", rank, omega);
  }
}




