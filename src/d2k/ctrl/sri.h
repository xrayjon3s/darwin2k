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
//######################################################################

#ifndef INCsri_h
#define INCsri_h

vector computeSRIJointDiffs(matrix *J, vector &dx,
			     double &lastOmega, double mu, 
			     double lambda0, int &singular, 
			     int &hasNullspace, matrix *nullSpace,
			     const int *locked = NULL,
			     const int *unusedOutput = NULL);

#endif /* INCsri_h */

