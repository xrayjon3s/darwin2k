#ifndef INCsri_h
#define INCsri_h

vector computeSRIJointDiffs(matrix *J, vector &dx,
			     double &lastOmega, double mu, 
			     double lambda0, int &singular, 
			     int &hasNullspace, matrix *nullSpace,
			     const int *locked = NULL,
			     const int *unusedOutput = NULL);

#endif /* INCsri_h */

