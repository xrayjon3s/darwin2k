#ifndef INCpatch_h
#define INCpatch_h

class intersection;
class cdObjectIntersection;
class wheelModule;

class contactPatch {
public:
  int idx;                 // index in list of patches
  int mergeCW, mergeCCW;
  double a1, a2;           // starting, ending angle
  intersection *i1, *i2;   // corresponding intersection points
  intersection *e1, *e2;   // endpoints during merging process
  ptrList ilist;
  triple n;                // contact normal
  double depth;            // -> pt is above plane
  triple pt;               // nominal contact point
  double area;
  int contactsOutside;     // is there contact w/ the outer wheel edge?
  int contactsInside;      // is there contact w/ inner wheel edge?

  contactPatch(int id) {
    idx = id;
    mergeCW = mergeCCW = 0;
    a1 = a2 = 0;
    contactsOutside = contactsInside = 0;
  }
  contactPatch(int id, ptrList *IList);
  ~contactPatch(void);

  // returns 0 if full-circle contact has been made
  int mergeCWPatch(contactPatch *other);
  intersection *getIntersection(int i) { 
    return (intersection *)(ilist.list[i]);
  }
  void print(void);
};

//////////////////////////////////////////////////////////////////////
// public functions
//////////////////////////////////////////////////////////////////////

ptrList *computeWheelContacts(wheelModule *wm, cdObjectIntersection *cdoi);


#endif /* INCpatch_h */
