#include <systemIncs.h>

#include <mathClasses.h>
#include <svdSupport.h>

void main(void) {
  int i, j, newRows, m, n;
  matrix A(12, 21);
  double **A2, **V, *W;
  vector dx(12);

  for (i = 0; i < A.nrows(); i++) {
    for (j = 0; j < A.ncols(); j++) {
      if (i == j) A(i, j) = (i+1)*(j+1);
      else A(i, j) = (i+1)/(double)(j+1);
    }
  }

  for (i = 0; i < dx.size(); i++) {
    dx(i) = i;
  }

  matrix At = ~A;
  matrix AAt = A*At;
  double det = AAt.det();
  
  matrix temp = A*At + 0.1*matrix::unity(A.nrows());
  matrix Astar = At*(temp.inverse());
  vector dq = Astar*dx;
  

  m = A.nrows();
  n = A.ncols();

  newRows = makeSVDMatrices(m, n, A2, V, W); 
  matrixToNrcMatrix(A, A2);
  svdcmp(A2, newRows, n, W, V);
}
