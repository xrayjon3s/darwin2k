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
//////////////////////////////////////////////////////////////////////

#ifndef INCptrHash_h
#define INCptrHash_h

#include <ptrList.h>

class ptrHash {
public:
  unsigned int nbins;
  unsigned int mask;
  ptrList **bins;

  ptrHash(unsigned int desiredSize);
  ~ptrHash(void);

  void computeHashSize(unsigned int desiredSize);

  // returns 1 if pointer is present
  int isPresent(const void *ptr, unsigned long key);

  // returns 1 if pointer is already in table, 0 if added
  int addPtr(void *ptr, unsigned long key);

  // returns the bin for the given key
  ptrList *getBin(unsigned long key) const {
    return bins[key&mask];
  }

  // adds a bin for the given key
  ptrList *addBin(unsigned long key, unsigned int size = 10);

  //	
  // WARNING: this assumes you're doing a multidimensional hash table,
  // so each bin has a single element in the list, which is 
  // a ptrHash
  //	
  ptrHash *getHash(unsigned long key) {
    ptrList *p = bins[key&mask];
    if (!p) return 0L;
    return (ptrHash *)(p->list[0]);
  }

  //	
  // WARNING: this assumes you're doing a multidimensional hash table,
  // so each bin has a single element in the list, which is 
  // a ptrHash
  //	
  ptrHash *addHash(unsigned long key, int size);
};

#endif /* INCptrHash_h */



