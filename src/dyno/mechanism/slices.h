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

#ifdef D2K_INTERNAL
#include <matrix.h>
#else
#include <darwin2k/matrix.h>
#endif

#include <Eigen/Dense>
#include <vector>

/** Matrix with 6 rows, and a column for each dimension of a constraint. A
 * constraint has at most 6, so the elements need no memory of their own. */
typedef Eigen::Matrix<double, 6, Eigen::Dynamic, Eigen::RowMajor, 6, 6>
    matrix6X;

/// Matrix with a row for each dimension of a constraint, and 6 columns
typedef Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor, 6, 6>
    matrixX6;

/** A matrix with 6 rows, of which only blocks of columns are stored. The
 * others are zero. The blocks do not overlap, and are sorted by column. */
class sparseColMatrix {
 public:
  struct block {
    int c0;  // first column
    matrix6X m;
  };

  /// Returns the end of the last block, or 0 if there are none
  int ncols(void) const {
    return blocks.empty() ? 0 : blocks.back().c0 + int(blocks.back().m.cols());
  }
  const std::vector<block> &getBlocks(void) const { return blocks; }

  /** Adds m to the columns starting at c0. If there is a block at c0 already,
   * it must have the same size. */
  void addBlock(int c0, const matrix6X &m);
  /// Removes all blocks, but keeps their memory for later use
  void clear(void) { blocks.clear(); }
  sparseColMatrix &operator+=(const sparseColMatrix &other);

  void print(int numDigits = 3) const;
  /// Copies the matrix to m, with maxCol columns (or as many as necessary)
  void expand(matrix &m, int maxCol = -1) const;

 private:
  std::vector<block> blocks;

  block &findOrInsert(size_t &pos, int c0, int size);
  friend void mmult(sparseColMatrix &result, const matrix6 &m,
                    const sparseColMatrix &sm);
  friend void mmultAccum(sparseColMatrix &result, const matrix6 &m,
                         const sparseColMatrix &other);
};

/// result = m * sm
void mmult(sparseColMatrix &result, const matrix6 &m,
           const sparseColMatrix &sm);
/// result += m * other
void mmultAccum(sparseColMatrix &result, const matrix6 &m,
                const sparseColMatrix &other);
/// result = sm * v
void mvMult(vector6 &result, const sparseColMatrix &sm, const vector &v);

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
