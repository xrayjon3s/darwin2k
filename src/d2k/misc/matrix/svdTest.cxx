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




