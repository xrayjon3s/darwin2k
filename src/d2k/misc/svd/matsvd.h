/**************************************************/
/*     matsvd.hpp header for SVD functions        */
/**************************************************/


/**************************************************/
/*            MatClass Source File                */
/*       Copyright of C. R. Birchenhall           */
/*       University of Manchester, UK.            */
/*   MatClass is freeware. This file should be    */
/* made freely available to users of any software */
/* whose creation is wholly or partly dependent   */
/*                on this file.                   */
/*                                                */
/* Modified by Chris Leger for use in Darwin2k    */
/**************************************************/

#ifndef MATSVD_H
#define MATSVD_H

int SVDecomp(matrix &a, vector &w, matrix &v, vector &rv);

#endif

