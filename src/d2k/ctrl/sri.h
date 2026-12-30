//######################################################################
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
//   $Id: sri.h,v 1.5 2003/02/12 19:15:27 xrayjones Exp $
//
// Change history:
//   $Log: sri.h,v $
//   Revision 1.5  2003/02/12 19:15:27  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCsri_h
#define INCsri_h

#ifdef D2K_INTERNAL
#include <matrix.h>
#else
#include <darwin2k/matrix.h>
#endif

vector computeSRIJointDiffs(matrix *J, vector &dx, double &lastOmega, double mu,
                            double lambda0, int &singular, int &hasNullspace,
                            matrix *nullSpace, const int *locked = 0,
                            const int *unusedOutput = 0);

#endif /* INCsri_h */
