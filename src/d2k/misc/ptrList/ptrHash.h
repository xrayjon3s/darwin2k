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



