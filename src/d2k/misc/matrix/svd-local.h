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
