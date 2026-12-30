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
//   $Id: slices.h,v 1.9 2003/03/01 18:09:56 xrayjones Exp $
//
// Change history:
//   $Log: slices.h,v $
//   Revision 1.9  2003/03/01 18:09:56  xrayjones
//   New release
//
//   Revision 1.8  2003/02/12 01:44:07  xrayjones
//   Added dependent include files
//
//   Revision 1.7  2003/01/16 21:22:17  xrayjones
//   Fixed bugs in Solaris version
//
//   Revision 1.6  2002/03/17 05:12:15  xrayjones
//   Fixed bugs
//
//   Revision 1.5  2002/03/04 15:44:21  xrayjones
//   Featherstone stuff
//
//   Revision 1.4  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.3  2002/02/23 23:16:19  xrayjones
//   Got matrix slice stuff working
//
//   Revision 1.2  2002/02/21 17:02:24  xrayjones
//   Adding stuff for featherston+constraints
//
//   Revision 1.1  2002/02/21 05:33:59  xrayjones
//   Added
//
//
//######################################################################

#ifndef INCslices_h
#define INCslices_h

#include <memory>

#ifdef D2K_INTERNAL
#include <matrix.h>
#include <containers.h>
#else
#include <darwin2k/matrix.h>
#include <darwin2k/containers.h>
#endif

#include <vector>

class matrixSlice {
  std::unique_ptr<matrix> ownMatrix;

 public:
  int c0;
  matrix *m;
  matrixSlice *next;
  matrixSlice *prev;

  /// makes a slice that refers to M, which must outlive it
  matrixSlice(matrix *M, int C0 = 0) : c0(C0), m(M), next(NULL), prev(NULL) {}

  /// makes a slice with a 6 x ncols matrix of its own
  matrixSlice(int ncols, int C0 = 0)
      : ownMatrix(new matrix(6, ncols)),
        c0(C0),
        m(ownMatrix.get()),
        next(NULL),
        prev(NULL) {}
};

// invariants: list is sorted; blocks are non-overlapping
//
class sparseColMatrix {
 public:
  int ncols;
  matrixSlice *head;
  matrixSlice *tail;

  sparseColMatrix(void) {
    ncols = 0;
    head = tail = NULL;
  }
  ~sparseColMatrix(void);

  /** returns 1 if caller can delete slice; otherwise, 0 is returned
   * and the sparseColMatrix will retain a pointer to slice, and free
   * it later
   */
  int addSlice(matrixSlice *slice);
  void removeSlice(matrixSlice *slice);
  void clear(void);
  sparseColMatrix &operator+=(sparseColMatrix &other);
  sparseColMatrix &operator=(sparseColMatrix &other);

  void print(int numDigits = 3);
  void expand(matrix &m, int maxCol = -1);
};

void mmult(sparseColMatrix &result, matrix &m, sparseColMatrix &sm);
void mmultAccum(sparseColMatrix &result, matrix &m, sparseColMatrix &other,
                int skipMissing = 0);
void mvMult(vector &result, const sparseColMatrix &sm, const vector &v);
inline void mAccumC6(matrix &result, matrix &m);
inline void mmultAccumC6(matrix &result, matrix &m1, matrix &m2);

#define PRINT_SMATRIX(m)     \
  {                          \
    logPrintf("%s: \n", #m); \
    m.print();               \
    logPrintf("\n");         \
  }
#define LPRINT_SMATRIX(m)    \
  {                          \
    logPrintf("%s: \n", #m); \
    m.print(9);              \
    logPrintf("\n");         \
  }

#endif /* INCslices_h */
