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
//   $Id: ptrList.cxx,v 1.5 2001/12/13 21:45:26 xrayjones Exp $
//
// Change history:
//   $Log: ptrList.cxx,v $
//   Revision 1.5  2001/12/13 21:45:26  xrayjones
//   Fixing bugs found by Insure
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <ptrList.h>
#include <stdlib.h>

ptrList::ptrList(int Max) {
  max = Max;
  if (max > 0) {
    list = new void *[max];
  } else {
    max = 0;
    list = 0;
  }
  n = 0;
}

ptrList::ptrList(const ptrList &other) {
  register int i;

  n = other.n;
  max = n;
  if (n) {
    list = new void *[max];
    for (i = 0; i < n; i++) {
      list[i] = other.list[i];
    }
  } else {
    list = 0;
  }
}

ptrList::~ptrList(void) {
  if (list) delete [] list;
}

ptrList &ptrList::operator =(const ptrList &other) {
  register int i;

  if (other.n > max || 2*other.n < max) {
    delete [] list;
    max = other.n;
    if (max) list = new void *[max];
    else list = 0;
  }
  n = other.n;

  for (i = 0; i < n; i++) {
    list[i] = other.list[i];
  }

  return *this;
}

int ptrList::addPtr(void *p) {
  if (n >= max) {
    if (max) max *= 2;
    else max = 1;

    void **temp = new void *[max];

    for (int i = 0; i < n; i++) {
      temp[i] = list[i];
    }
    if (list) delete [] list;
    list = temp;
  }

  list[n] = p;
  n++;
  return n-1;
}

int ptrList::removePtr(const void *p) {
  register int i;

  for (i = 0; i < n; i++) {
    if (list[i] == p) {
      list[i] = list[n-1];
      n--;
      return i;
    }
  }
  return -1;
}

int ptrList::removePtr(int index) {
  if (index >= 0 && index < n) {
    list[index] = list[n-1];
    n--;
    return index;
  } 
  return -1;
}

int ptrList::getIndex(const void *p) const {
  register int i;

  for (i = 0; i < n; i++) {
    if (list[i] == p) return i;
  }
  return -1;
}

int ptrList::isPresent(const void *p) const {
  register int i;

  for (i = 0; i < n; i++) {
    if (list[i] == p) return 1;
  }
  return 0;
}

void ptrList::merge(const ptrList *other) {
  register int i, j, oldmax;

  oldmax = n;
  for (i = 0; i < other->n; i++) {
    for (j = 0; j < oldmax; j++) {
      if (list[j] == other->list[i]) break;
    }
    if (j == oldmax) addPtr(other->list[i]);
  }
}

void ptrList::sort(int (*cmp)(const void *p1, const void *p2)) {
  if (n <= 0) return;
  qsort(list, n, sizeof(void *), cmp);
}

void ptrList::sort(int start, int num,
		   int (*cmp)(const void *p1, const void *p2)) {
  if (n <= 0 || num <= 0 || start < 0 || start >= n) return;
  qsort(list+start, num, sizeof(void *), cmp);
}

int ptrList::removeNullPointers(void) {
  int i, free = -1;

  for (i = 0; i < n; i++) {
    if (list[i]) {
      if (free >= 0) {
	// we've already found an empty spot; move this element there
	list[free] = list[i]; 
	list[i] = NULL;          // clear this element
	free++;                  // advance to next spot (which will be free)
      } 
    } else if (free == -1) free = i;
  }

  if (free == -1) return 0;
  n = free;
  return 1;
}

cptrList::cptrList(int Max) {
  max = Max;
  if (max > 0) {
    list = new const void *[max];
  } else {
    max = 0;
    list = 0;
  }
  n = 0;
}

cptrList::cptrList(const cptrList &other) {
  register int i;

  n = other.n;
  max = n;
  if (n) {
    list = new const void *[max];
    for (i = 0; i < n; i++) {
      list[i] = other.list[i];
    }
  } else {
    list = 0;
  }
}

cptrList::~cptrList(void) {
  if (list) delete [] list;
}

cptrList &cptrList::operator =(const cptrList &other) {
  register int i;

  if (other.n > max || 2*other.n < max) {
    delete [] list;
    max = other.n;
    if (max) list = new const void *[max];
    else list = 0;
  }
  n = other.n;

  for (i = 0; i < n; i++) {
    list[i] = other.list[i];
  }

  return *this;
}

int cptrList::addPtr(const void *p) {
  if (n >= max) {
    if (max) max *= 2;
    else max = 1;

    const void *(*temp) = new const void *[max];

    for (int i = 0; i < n; i++) {
      temp[i] = list[i];
    }
    if (list) delete [] list;
    list = temp;
  }

  list[n] = p;
  n++;
  return n-1;
}

int cptrList::removePtr(const void *p) {
  register int i;

  for (i = 0; i < n; i++) {
    if (list[i] == p) {
      list[i] = list[n-1];
      n--;
      return i;
    }
  }
  return -1;
}

int cptrList::removePtr(int index) {
  if (index >= 0 && index < n) {
    list[index] = list[n-1];
    n--;
    return index;
  } 
  return -1;
}

int cptrList::isPresent(const void *p) const {
  register int i;

  for (i = 0; i < n; i++) {
    if (list[i] == p) return 1;
  }
  return 0;
}

void cptrList::merge(const cptrList *other) {
  register int i, j, oldmax;

  oldmax = n;
  for (i = 0; i < other->n; i++) {
    for (j = 0; j < oldmax; j++) {
      if (list[j] == other->list[i]) break;
    }
    if (j == oldmax) addPtr(other->list[i]);
  }
}

void cptrList::sort(int (*cmp)(const void *p1, const void *p2)) {
  qsort(list, n, sizeof(void *), cmp);
}

int cptrList::removeNullPointers(void) {
  int i, free = -1;

  for (i = 0; i < n; i++) {
    if (list[i]) {
      if (free >= 0) {
	// we've already found an empty spot; move this element there
	list[free] = list[i]; 
	list[i] = NULL;          // clear this element
	free++;                  // advance to next spot (which will be free)
      } 
    } else if (free == -1) free = i;
  }

  if (free == -1) return 0;
  n = free;
  return 1;
}

