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

int doLUD(const matrix &A, vector &x, const vector &b, 
	  const int *unused = NULL);

void freeSVDList(void);
void freeLUDList(void);


#endif /* INCsvdSupport_h */
