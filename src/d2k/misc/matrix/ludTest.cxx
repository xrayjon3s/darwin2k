#include <systemIncs.h>
#include <mathClasses.h>
#include <svd.h>

void main(void) {
  matrix A(10, 10);
  vector x(10), b(10);
  int rank;
  double omega;
  int i, j, n;

  srand48(12345);
  for (n = 0; n < 100; n++) {
  for (i = 0; i < 10; i++) {
    b(i) = drand48();
    for (j = 0; j < 10; j++) {
      A(i, j) = drand48()*10.0;
    }
  }

  doLUD(A, x, b, NULL);

  LPRINT_VECTOR(x);
  LPRINT_VECTOR(b);
  }
}
