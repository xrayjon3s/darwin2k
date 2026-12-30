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
//   $Id: slices.cxx,v 1.8 2002/03/17 05:12:15 xrayjones Exp $
//
// Change history:
//   $Log: slices.cxx,v $
//   Revision 1.8  2002/03/17 05:12:15  xrayjones
//   Fixed bugs
//
//   Revision 1.7  2002/03/08 03:17:15  xrayjones
//   Featherstone stuff
//
//   Revision 1.6  2002/02/28 00:02:32  xrayjones
//   Fixed bug in slice operators
//
//   Revision 1.5  2002/02/27 23:49:36  xrayjones
//   Fixing bugs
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
//
//######################################################################

#define D2K_INTERNAL
#include <dynoLocal.h>
#include <slices.h>

//////////////////////////////////////////////////////////////////////
//
// sparseColMatrix stuff
//
//////////////////////////////////////////////////////////////////////

// Returns the block at column c0, after adding a zero block if there is none.
// Starts to search at pos, and sets it to the block's position, so that looking
// for the blocks of another matrix in order takes a single pass.
sparseColMatrix::block &sparseColMatrix::findOrInsert(size_t &pos, int c0,
                                                      int size) {
  while (pos < blocks.size() && blocks[pos].c0 < c0) pos++;
  if (pos == blocks.size() || blocks[pos].c0 != c0) {
    blocks.insert(blocks.begin() + pos, block{c0, matrix6X::Zero(6, size)});
  }
  return blocks[pos];
}

void sparseColMatrix::addBlock(int c0, const matrix6X &m) {
  size_t pos = 0;
  findOrInsert(pos, c0, int(m.cols())).m += m;
}

sparseColMatrix &sparseColMatrix::operator+=(const sparseColMatrix &other) {
  size_t pos = 0;
  for (const block &b : other.blocks) {
    findOrInsert(pos, b.c0, int(b.m.cols())).m += b.m;
  }
  return *this;
}

void mmult(sparseColMatrix &result, const matrix6 &m,
           const sparseColMatrix &sm) {
  result.blocks.resize(sm.blocks.size());
  for (size_t i = 0; i < sm.blocks.size(); i++) {
    result.blocks[i].c0 = sm.blocks[i].c0;
    result.blocks[i].m.noalias() = m.lazyProduct(sm.blocks[i].m);
  }
}

void mmultAccum(sparseColMatrix &result, const matrix6 &m,
                const sparseColMatrix &other) {
  size_t pos = 0;
  for (const sparseColMatrix::block &b : other.blocks) {
    result.findOrInsert(pos, b.c0, int(b.m.cols())).m.noalias() +=
        m.lazyProduct(b.m);
  }
}

void sparseColMatrix::print(int numDigits) const {
  printf("ncols: %d\n", ncols());
  for (const block &b : blocks) {
    printf("columns %d - %d\n", b.c0, b.c0 + int(b.m.cols()) - 1);
    printMatrix(b.m, numDigits);
    printf("\n");
  }
}

void sparseColMatrix::expand(matrix &m, int maxCol) const {
  m.resize(6, maxCol >= 0 ? maxCol : ncols());
  m = 0;
  for (const block &b : blocks) m.setBlock(b.m, 0, b.c0);
}

void mvMult(vector6 &result, const sparseColMatrix &sm, const vector &v) {
  result = 0;
  for (const sparseColMatrix::block &b : sm.getBlocks()) {
    result.noalias() += b.m.lazyProduct(v.segment(b.c0, b.m.cols()));
  }
}
