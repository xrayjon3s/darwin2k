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

#define SPARSE_DEBUG 0

//////////////////////////////////////////////////////////////////////
//
// sparseColMatrix stuff
//
//////////////////////////////////////////////////////////////////////

sparseColMatrix::~sparseColMatrix(void) { clear(); }

// adds m to result.
static void mAccumC6(matrix &result, const matrix &m) {
  result.noalias() += d2kMath::base(m);
}

// multiplies a 6x6 matrix by a 6xn matrix.  assumes result has been resized
static void mmultC6(matrix &result, const matrix6 &m1, const matrix &m2) {
  result.noalias() = d2kMath::base(m1) * d2kMath::base(m2);
}

// adds the product to result.
static void mmultAccumC6(matrix &result, const matrix6 &m1, const matrix &m2) {
  result.noalias() += d2kMath::base(m1) * d2kMath::base(m2);
}

int sparseColMatrix::addSlice(matrixSlice *slice) {
  if (!tail) {
    head = tail = slice;
    ncols = slice->c0 + slice->m->ncols();
    return 0;
  }

  if (slice->c0 >= ncols) {
    // just tack it onto the end
    tail->next = slice;
    slice->prev = tail;
    tail = slice;
    ncols = slice->c0 + slice->m->ncols();
    return 0;
  }

  matrixSlice *s;
  for (s = tail; s; s = s->prev) {
    if (s->c0 == slice->c0) {
      // found the right block
#if SPARSE_DEBUG
      if (s->m->ncols() != slice->m->ncols()) {
        logError("sparseColMatrix::addSlice");
        logPrintf("  mismatches block sizes: %d vs %d\n", s->m->ncols(),
                  slice->m->ncols());
        return 0;
      }
#endif
      mAccumC6(*s->m, *slice->m);
      return 1;
    } else if (s->c0 < slice->c0) {
      // too far; slice comes right after s
      slice->next = s->next;
      slice->prev = s;
      if (slice->next) {
        slice->next->prev = slice;
      }
      s->next = slice;
      return 0;
    }
  }

  // fell through; this must be the new head
  slice->next = head;
  head->prev = slice;
  head = slice;

  return 0;
}

void sparseColMatrix::removeSlice(matrixSlice *slice) {
  if (slice->prev) {
    slice->prev->next = slice->next;
  } else {
    head = slice->next;
  }

  if (slice->next) {
    slice->next->prev = slice->prev;
  } else {
    tail = slice->prev;
  }
  slice->next = slice->prev = NULL;
}

void sparseColMatrix::clear(void) {
  for (tail = head; head; head = tail) {
    tail = head->next;
    delete head;
  }
  head = tail = 0;
  ncols = 0;
}

sparseColMatrix &sparseColMatrix::operator+=(sparseColMatrix &other) {
  matrixSlice *p1;
  matrixSlice *o1;

  // p1, p2 point to slices in this
  p1 = head;

  // loop over other's blocks
  for (o1 = other.head; o1 && p1;) {
    if (o1->c0 == p1->c0) {
      // found matching block
#if SPARSE_DEBUG
      if (o1->m->ncols() != p1->m->ncols()) {
        logError("sparseColMatrix::operator+=");
        logPrinf("  mismatched blocks: %d->%d, %d->%d\n", o1->c0,
                 o1->c0 + o1->m->ncols() - 1, p1->c0,
                 p1->c0 + p1->m->ncols() - 1);
        return;
      }
#endif
      mAccumC6(*p1->m, *o1->m);
      p1 = p1->next;
      o1 = o1->next;
    } else if (o1->c0 < p1->c0) {
      // we haven't hit p1's block yet, so we need to add a new one
      matrixSlice *newSlice = new matrixSlice(o1->m->ncols(), o1->c0);
      newSlice->next = p1;
      newSlice->prev = p1->prev;
      p1->prev = newSlice;
      if (newSlice->prev) {
        newSlice->prev->next = newSlice;
      } else {
        head = newSlice;
      }
      *newSlice->m = *o1->m;
      o1 = o1->next;
    } else {
      // p1 comes before o1; don't need to do anything w/ this block, so
      // advance p1
      p1 = p1->next;
    }
  }

  if (o1) {
    // still have blocks of o1 left, but done w/ p1
    matrixSlice *newSlice;

    for (; o1; o1 = o1->next) {
      newSlice = new matrixSlice(o1->m->ncols(), o1->c0);
      if (!head) head = newSlice;
      newSlice->prev = tail;
      if (tail) {
        tail->next = newSlice;
      }
      *newSlice->m = *o1->m;
      tail = newSlice;
    }
  }

  if (tail) ncols = tail->c0 + tail->m->ncols() - 1;

  return *this;
}

void mmult(sparseColMatrix &result, const matrix6 &m, sparseColMatrix &sm) {
  result.clear();
  matrixSlice *p1;

  for (p1 = sm.head; p1; p1 = p1->next) {
    matrixSlice *newSlice = new matrixSlice(p1->m->ncols(), p1->c0);
    result.addSlice(newSlice);
    mmultC6(*newSlice->m, m, *p1->m);
  }
}

// adds m*other to result.  If skipMissing is true, then blocks that are
// present in other but not in result will be ignored. (i.e. no new blocks
// will be added to result)
void mmultAccum(sparseColMatrix &result, const matrix6 &m,
                sparseColMatrix &other, int skipMissing) {
  matrixSlice *p1;
  matrixSlice *o1;

  // p1 points to slices in result
  p1 = result.head;

  // loop over other's blocks
  for (o1 = other.head; o1 && p1;) {
    if (o1->c0 == p1->c0) {
      // found matching block
#if SPARSE_DEBUG
      if (o1->m->ncols() != p1->m->ncols()) {
        logError("sparseColMatrix::operator+=");
        logPrinf("  mismatched blocks: %d->%d, %d->%d\n", o1->c0,
                 o1->c0 + o1->m->ncols() - 1, p1->c0,
                 p1->c0 + p1->m->ncols() - 1);
        return;
      }
#endif
      mmultAccumC6(*p1->m, m, *o1->m);
      p1 = p1->next;
      o1 = o1->next;
    } else if (o1->c0 < p1->c0) {
      if (!skipMissing) {
        // we haven't hit p1's block yet, so we need to add a new one
        matrixSlice *newSlice = new matrixSlice(o1->m->ncols(), o1->c0);
        mmultC6(*newSlice->m, m, *o1->m);
        newSlice->next = p1;
        newSlice->prev = p1->prev;
        p1->prev = newSlice;
        if (newSlice->prev) {
          newSlice->prev->next = newSlice;
        } else {
          result.head = newSlice;
        }
      }
      o1 = o1->next;
    } else {
      // p1 comes before o1; don't need to do anything w/ this block, so
      // advance p1
      p1 = p1->next;
    }
  }

  if (skipMissing) return;

  if (o1) {
    // still have blocks of o1 left, but done w/ p1
    matrixSlice *newSlice;

    for (; o1; o1 = o1->next) {
      newSlice = new matrixSlice(o1->m->ncols(), o1->c0);
      mmultC6(*newSlice->m, m, *o1->m);
      newSlice->prev = result.tail;
      if (result.tail) {
        result.tail->next = newSlice;
      } else {
        result.head = newSlice;
      }
      result.tail = newSlice;
    }
  }
  if (result.tail) result.ncols = result.tail->c0 + result.tail->m->ncols();
}

void sparseColMatrix::print(int numDigits) {
  matrixSlice *slice;

  printf("ncols: %d\n", ncols);
  for (slice = head; slice; slice = slice->next) {
    printf("columns %d - %d\n", slice->c0, slice->c0 + slice->m->ncols() - 1);
    printMatrix(*slice->m, numDigits);
    printf("\n");
  }
}

void sparseColMatrix::expand(matrix &m, int maxCol) {
  matrixSlice *slice;

  m.resize(6, maxCol >= 0 ? maxCol : ncols);
  m = 0;

  for (slice = head; slice; slice = slice->next) {
    m.setBlock(*slice->m, 0, slice->c0);
  }
}

void mvMult(vector6 &result, const sparseColMatrix &sm, const vector &v) {
  int i;
  const matrixSlice *slice;
  const double *mptr0, *mptr1, *mptr2, *mptr3, *mptr4, *mptr5;
  const double *vptr;

  result = 0;

  for (slice = sm.head; slice; slice = slice->next) {
    vptr = v.addr(slice->c0);

    mptr0 = slice->m->elem();
    mptr1 = mptr0 + slice->m->ncols();
    mptr2 = mptr1 + slice->m->ncols();
    mptr3 = mptr2 + slice->m->ncols();
    mptr4 = mptr3 + slice->m->ncols();
    mptr5 = mptr4 + slice->m->ncols();

    for (i = 0; i < slice->m->ncols(); i++) {
      result(0) += *mptr0 * vptr[i];
      result(1) += *mptr1 * vptr[i];
      result(2) += *mptr2 * vptr[i];
      result(3) += *mptr3 * vptr[i];
      result(4) += *mptr4 * vptr[i];
      result(5) += *mptr5 * vptr[i];
      mptr0++;
      mptr1++;
      mptr2++;
      mptr3++;
      mptr4++;
      mptr5++;
    }
  }
}
