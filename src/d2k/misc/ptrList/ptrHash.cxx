#include <ptrHash.h>

ptrHash::ptrHash(unsigned int desiredSize) {
  register int i;

  computeHashSize(desiredSize);

  bins = new ptrList *[nbins];

  for (i = 0; i < nbins; i++) {
    bins[i] = 0;
  }
}

ptrHash::~ptrHash(void) {
  register int i;

  for (i = 0; i < nbins; i++) {
    if (bins[i]) delete bins[i];
  }
  delete [] bins;
}

void ptrHash::computeHashSize(unsigned int desiredSize) {
  int i;
  
  mask = 1;
  nbins = 2;

  for (i = 0; nbins < desiredSize && i < 31; 
       i++, mask = (mask<<1)+1, nbins <<= 1);
}

int ptrHash::addPtr(void *ptr, unsigned long key) {
  int retval;
  key &= mask;

  if (!bins[key]) {
    retval = 0;
    bins[key] = new ptrList(10);
    bins[key]->addPtr(ptr);
  } else {
    if (bins[key]->isPresent(ptr)) retval = 1;
    else {
      bins[key]->addPtr(ptr);
      retval = 0;
    }
  }
  return retval;
}

int ptrHash::isPresent(const void *ptr, unsigned long key) {
  key &= mask;

  if (!bins[key]) return 0;
  else return bins[key]->isPresent(ptr);
}


ptrHash *ptrHash::addHash(unsigned long key, int size) {
  ptrList **p = &bins[key&mask];
  if (*p) return (ptrHash *)((*p)->list[0]);
  *p = new ptrList(1);

  ptrHash *h = new ptrHash(size);
  (*p)->addPtr(h);
  return h;
}

ptrList *ptrHash::addBin(unsigned long key, unsigned int size) {
  key &= mask;
  ptrList *l;

  l = bins[key];
  if (!l) {
    l = new ptrList(size);
    bins[key] = l;
  } 
  return l;
}

