#ifndef INCsvd-local_h
#define INCsvd-local_h

void solveSVD(const vector &b, const matrix &U, const matrix &W, 
	      const matrix &V, vector &w, int &rank, double &omega, 
	      vector &x);
void printNrcVector(double *v, int nc);
void printNrcMatrix(double **M, int nr, int nc);
void nrcMatrixToMatrix(double **M, matrix &m);
void nrcMatrixToMatrix(double **M, matrix &m, const int *unusedRows,
		       const int *unusedCols);
int nrcVectorToDiagMatrix(const double *M, matrix &m);
void nrcMatrixSetRow(double **m, int row, int numCols, double *vals);
void matrixToNrcMatrix(const matrix &m1, double **m2);
void matrixToNrcMatrix(const matrix &m1, double **m2, const int *used);
void matricesToNrcMatrix(const matrix &M11, const matrix &M12,
			 const matrix &M2, double **m2);
void matricesToNrcMatrix(const matrix &M11, const matrix &M12,
			 const matrix &M2, double **m2, 
			 const int *unused);
#endif /* INCsvd-local_h */
