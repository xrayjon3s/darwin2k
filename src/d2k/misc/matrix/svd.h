#ifndef INCsvdSupport_h
#define INCsvdSupport_h

extern int ludVerboseLevel;
extern int nullspaceVerboseLevel;

void setMinSV(double s);
int doSVD(const matrix &A, vector &x, 
	  const vector &b, int *rank = NULL, double *omega = NULL,
	  matrix *nullSpace = NULL, const int *unusedRows = NULL, 
	  const int *unusedCols = NULL);
int doSVD2(const matrix &A11, const matrix &A12, const matrix &A2,
	   vector &x, const vector &b1, const vector &b2,
	   const int *unused);
int pseudoInverse(const matrix &A, matrix &inv);
int findNullspace(const matrix &A, matrix &NS,
		  int *unusedRows = NULL, int *unusedCols = NULL);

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
void freeSVDList(void);
void freeLUDList(void);

int doLUD(const matrix &A, vector &x, const vector &b, 
	  const int *unused = NULL);

#endif /* INCsvdSupport_h */
