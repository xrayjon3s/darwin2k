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
//   $Id: ptrHash.cxx,v 1.6 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: ptrHash.cxx,v $
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>
#include <ptrList.h>
#include <synObject.h>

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


//######################################################################
//
// objHash stuff
//
//######################################################################

objHash::objHash(int desiredSize) {
  hash = new ptrHash(desiredSize);
}

objHash::~objHash(void) {
  int i, j;

  for (i = 0; i < hash->nbins; i++) {
    ptrList *bin = hash->bins[i];
    
    if (!bin) continue;

    for (j = 0; j < bin->n; j++) {
      objHashRec *rec = (objHashRec *)(bin->list[j]);
      delete rec;
    }
  }

  delete hash;
}

unsigned long objHash::computeKey(synObject *obj) {
  unsigned long l = ((unsigned long)obj)>>2;
  l += obj->classID();

  return l;
}

objHashRec *objHash::getRec(synObject *keyObj) {
  int i;
  ptrList *bin = hash->getBin(computeKey(keyObj));

  if (!bin) return 0;
  
  for (i = 0; i < bin->n; i++) {
    objHashRec *rec = (objHashRec *)(bin->list[i]);
    if (rec->keyObj == keyObj) return rec;
  }

  return 0;
}

int objHash::addObject(synObject *keyObj, void *data) {
  objHashRec *rec;

  rec = getRec(keyObj);
  if (rec) {
    rec->data = data;
    return 1;
  } 

  rec = new objHashRec(keyObj, data);
  hash->addPtr(rec, computeKey(keyObj));

  return 0;
}

int objHash::removeObject(synObject *keyObj, void **objData) {
  objHashRec *rec;
  int i;

  ptrList *bin = hash->getBin(computeKey(keyObj));
  if (!bin) return 0;

  for (i = 0; i < bin->n; i++) {
    rec = (objHashRec *)(bin->list[i]);
    if (rec && rec->keyObj == keyObj) {
      if (objData) *objData = rec->data;
      bin->removePtr(i);
      delete rec;
      return 1;
    }
  }

  return 0;
}
