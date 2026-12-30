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

/** Computes the joint velocities for the velocity dx of the end points, with
 * the singularity robust inverse of J: (J'(J J' + lambda I)^-1) dx.
 *
 * lambda is zero unless the robot is close to a singularity.  That is so if
 * the manipulability omega drops below mu * lastOmega, or if
 * smallestSingularValue() is less than minSingularValue.  In both cases,
 * lambda grows to lambda0 as these go to zero.
 *
 * If nullSpace is not NULL and J has a null space, stores an orthonormal
 * basis for it there and sets hasNullspace to 1.  Otherwise, or if there is
 * none, hasNullspace is 0. */
vector computeSRIJointDiffs(matrix *J, vector &dx, double &lastOmega, double mu,
                            double lambda0, int &singular, int &hasNullspace,
                            matrix *nullSpace, const int *locked = 0,
                            const int *unusedOutput = 0,
                            double minSingularValue = 0);

/** Returns the smallest singular value of J, without its unused outputs and
 * locked joints.  Its inverse is the largest joint speed needed for an end
 * point speed of 1, over all directions.  Zero if there are fewer joints than
 * outputs. */
double smallestSingularValue(const matrix &J, const int *unusedOutput = 0,
                             const int *locked = 0);

#endif /* INCsri_h */
