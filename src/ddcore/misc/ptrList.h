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
//   $Id: ptrList.h,v 1.5 2003/02/12 01:31:05 xrayjones Exp $
//
// Change history:
//   $Log: ptrList.h,v $
//   Revision 1.5  2003/02/12 01:31:05  xrayjones
//   Added dependent include files
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

/*MAKEDOC++ */

#ifndef INCptrList_h
#define INCptrList_h

#ifdef D2K_INTERNAL
# include <synObject.h>
#else
# include <darwin2k/synObject.h>
#endif

/** generic extensible list class.  This list is resized automatically by
 * the addPtr() method, but *not* by accessing elements beyond the current
 * end of the list.  Users are responsible for freeing any dynamically
 * allocated items that they add to the list. */
class ptrList {
public:
  /// number of elements currently in the list
  int n;

  /// maximum number of entries in the list
  int max;

  /// array of items
  void **list;

  /// constructor
  ptrList(int Max = 0);

  /// copy contructor
  ptrList(const ptrList &other);

  /// destructor.  Does not call delete for items in the list
  ~ptrList(void);

  /// assignment operator
  ptrList &operator =(const ptrList &other);

  /** returns the i'th list entry.  WARNING: does not check to make
   * sure that 'i' is in range */
  inline void *operator()(int i) const { return list[i]; }
  
  /** returns a reference to the i'th list entry.  WARNING: does not
   * check to make sure that 'i' is in range. */
  inline void *&operator()(int i) { return list[i]; }

  /** returns the i'th list entry.  WARNING: does not check to make
   * sure that 'i' is in range */
  inline void *el(int i) const { return list[i]; }

  /** returns a reference to the i'th list entry.  WARNING: does not
   * check to make sure that 'i' is in range. */
  inline void *&el(int i) { return list[i]; }
  
  /** clears the list by setting the number of elements to zero.  Does
   * not deallocate the actual array, though. */
  inline void clear(void) { n = 0; }

  /// adds a pointer to the end of the list, resizing if necessary 
  int addPtr(void *p);

  /// adds an int to the end of the list, resizing if necessary
  inline int addInt(int i) { return addPtr((void *)(intptr_t)i); }

  /// returns 1 if the indicated pointer is present in the list.
  int isPresent(const void *p) const;

  /// returns 1 if the indicated int is in the list
  inline int isPresent(int i) const { return isPresent((void *)(intptr_t)i); }

  /** returns the index of the first occurrence of 'i' in the list,
   * or -1 if not found */
  inline int getIndex(int i) const { return getIndex((void *)(intptr_t)i); }

  /** returns the index of the first occurrence of 'p' in the list,
   * or -1 if not found */
  int getIndex(const void *p) const;

  /** typecasts the i'th list item to an int and returns it.  WARNING:
   * does not check to make sure 'i' is in range. */
  inline int getInt(int i) const { return (int)(intptr_t)(list[i]); }

  /** returns the last element in the list.  WARNING: this doesn't check to 
   * make sure the list isn't empty. */
  inline void *last(void) { return list[n-1]; }

  /** If p is present in the list, the last entry in the list is moved into
   * the first spot in the list where p occurs.  Returns the index of p,
   * or -1 if p was not found in the list. */
  int removePtr(const void *p);

  /** Removes the specified entry from the list.  Returns the index,
   * or -1 if the index was out of range. */
  int removePtr(int index);

  /** adds any entries in 'other' to this list if they were not already
   * present.  This uses the simplest possible algorith, so it can be
   * slow for very large lists. */
  void merge(const ptrList *other);

  /// sorts the entire list using qsort with the given comparison function
  void sort(int (*cmp)(const void *p1, const void *p2));

  /** sorts 'n' list entries beginning at 'startIdx' using qsort with the 
   * given comparison function */
  void sort(int startIdx, int n, int (*cmp)(const void *p1, const void *p2));

  /** removes any NULL entries from the list.  Items from the end of the
   * list are moved to the locations of existing NULL pointers. */
  int removeNullPointers(void);
};


/// cptrList - similar to ptrList, but for const void *'s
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
  
  inline const void *operator()(int i) { return list[i]; }
  int addPtr(const void *p);
  inline void clear(void) { n = 0; }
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

/// a generic hash table class.
class ptrHash {
public:
  /// number of bins.
  unsigned int nbins;

  /// bitmask for nbins
  unsigned int mask;

  /// array of ptrLists for each bin
  ptrList **bins;

  /// constructor.  Actual size may be greater than desiredSize.
  ptrHash(unsigned int desiredSize);

  /// destructor.  Deletes any non-null bins, but not their contents.
  ~ptrHash(void);

  /// computes the actual hash size based on the desired size.
  void computeHashSize(unsigned int desiredSize);

  /// returns 1 if pointer is present, using the given key
  int isPresent(const void *ptr, unsigned long key);

  // returns 1 if pointer is already in table, 0 if added, using the given key.
  int addPtr(void *ptr, unsigned long key);

  /// returns the bin for the given key.
  inline ptrList *getBin(unsigned long key) const {
    return bins[key&mask];
  }

  /// adds a bin for the given key.
  ptrList *addBin(unsigned long key, unsigned int size = 10);

  /** returns a hash table for the given key.  WARNING: this assumes you're 
   * doing a multidimensional hash table, in which case each bin has a 
   * single element in the list (a ptrHash). */
  inline ptrHash *getHash(unsigned long key) {
    ptrList *p = bins[key&mask];
    if (!p) return 0L;
    return (ptrHash *)(p->list[0]);
  }

  /** adds a ptrHash with desired size of 'size' for the given key.
   * WARNING: this assumes you're doing a multidimensional hash table,
   * so each bin has a single element in the list, which is 
   * a ptrHash. */
  ptrHash *addHash(unsigned long key, int size);
};

/// container class for use by objHash
class objHashRec {
 public:
  /// the synObject acting as a hash key
  synObject *keyObj;

  /// the data associated with keyObj
  void *data;
  
  /// constructor
  inline objHashRec(void) { keyObj = 0; data = 0; }

  /// constructor
  inline objHashRec(synObject *Key, void *Data) {
    keyObj = Key; data = Data;
  }
};

/// hash table for associating data with synObjects
class objHash {
 public:
  /// hash used for storing objects
  ptrHash *hash;

  /// constructor
  objHash(int desiredSize = 100);

  /// destructor
  ~objHash(void);
  
  /// computes a key for obj
  unsigned long computeKey(synObject *obj);

  /// returns the objHashRec (if any) associated with keyObj
  objHashRec *getRec(synObject *keyObj);

  /// returns 1 if keyObj is in the hash, 0 if not
  inline int isPresent(synObject *keyObj) {
    return getRec(keyObj) ? 1 : 0;
  }

  /** adds 'keyObj' if not present, and sets the data field
   * to 'data' (even if keyObj was already present).  Returns 1
   * if keyObj was present, 0 if not */
  int addObject(synObject *keyObj, void *data = 0);

  /** if keyObj is in the hash, *data is set with the associated data
   * pointer.  Returns 1 if keyObj was found, 0 if not */
  inline int getData(synObject *keyObj, void **data) {
    objHashRec *rec = getRec(keyObj);
    if (rec) {
      *data = rec->data;
      return 1;
    }
    return 0;
  }

  /** if keyObj is in the hash, removes it, puts the associated data
   * into *objData (if objData is non-NULL), and returns 1. 
   * returns 0 otherwise. */
  int removeObject(synObject *keyObj, void **objData = 0);
};


#endif /* INCptrList_h */
