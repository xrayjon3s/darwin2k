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
#include <containers.h>
#include <synObject.h>
#else
#include <darwin2k/containers.h>
#include <darwin2k/synObject.h>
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
  ptrList &operator=(const ptrList &other);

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
  inline void *last(void) { return list[n - 1]; }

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

  cptrList &operator=(const cptrList &other);
  cptrList &operator=(const ptrList &other);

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
  inline type *get##name(ptrList *p, int n) { return (type *)(p->list[n]); }

#endif /* INCptrList_h */
