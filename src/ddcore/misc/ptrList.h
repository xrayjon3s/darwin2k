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

#ifndef INCptrList_h
#define INCptrList_h


class ptrList {
public:
  int n, max;
  void **list;

  ptrList(int Max = 0);
  ptrList(const ptrList &other);
  ~ptrList(void);

  ptrList &operator =(const ptrList &other);
  void *operator()(int i) const { return list[i]; }
  void *&operator()(int i) { return list[i]; }
  void *el(int i) const { return list[i]; }
  void *&el(int i) { return list[i]; }
  
  void clear(void) { n = 0; }
  int addPtr(void *p);
  int addInt(int i) { return addPtr((void *)i); }
  int isPresent(const void *p) const;
  int isPresent(int i) const { return isPresent((void *)i); }
  int getIndex(int i) const { return getIndex((void *)i); }
  int getIndex(const void *p) const;
  int getInt(int i) const { return (int)(list[i]); }

  // warning: this doesn't check to make sure the list isn't empty.
  void *last(void) { return list[n-1]; }

  int removePtr(const void *p);
  int removePtr(int index);
  void merge(const ptrList *other);
  void sort(int (*cmp)(const void *p1, const void *p2));
  void sort(int startIdx, int n, int (*cmp)(const void *p1, const void *p2));
  int removeNullPointers(void);
};

class cptrList {
public:
  int n, max;
  const void *(*list);

  cptrList(int Max = 0);
  cptrList(const cptrList &other);
  cptrList(const ptrList &other);
  ~cptrList(void);

  cptrList &operator =(const cptrList &other);
  cptrList &operator =(const ptrList &other);
  
  const void *operator()(int i) { return list[i]; }
  int addPtr(const void *p);
  void clear(void) { n = 0; }
  int isPresent(const void *p) const;
  int removePtr(const void *p);
  int removePtr(int index);
  void merge(const cptrList *other);
  void sort(int (*cmp)(const void *p1, const void *p2));
  int removeNullPointers(void);
};

#define DECLARE_PTR_LIST(name, type) \
  inline type *get##name(ptrList *p, int n) {\
    return (type *)(p->list[n]);\
  }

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


#endif /* INCptrList_h */
