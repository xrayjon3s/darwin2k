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
// CVS ID:
//   $Id: svd-core.h,v 1.2 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: svd-core.h,v $
//   Revision 1.2  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCsvdcmp_h
#define INCsvdcmp_h

double *dvector(int nl, int nh);
double **dmatrix(int nrl, int nrh, int ncl, int nch);
void free_dvector(double *v, int nl, int nh);
void free_dmatrix(double **m, int nrl, int nrh, int ncl,int nch);
void nrerror(char *);

void clear_dmatrix(double **m, int nrl, int nrh, int ncl, int nch);

int  svdcore(double **a, int m, int n, double *w, double **v, double *rv1);
/*int  svdnew(double **a, int m, int n, double *w, double **v, double *rv1);*/
void lubSolve(double **a, int n, int *indx, double b[]);
int ludNew(double **a, int n, int *indx, double *d, double *vv);
void lubksb(double **a, int n, int *indx, double b[]);
int ludcmp(double **a, int n, int *indx, double *d, double *vv);

#endif /* INCsvdcmp_h */
