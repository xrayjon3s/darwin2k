#ifndef INCcontactLocal_h
#define INCcontactLocal_h


class dynoContact {
public:
  link *l;
  triple xcontact;
  triple xlink;
  triple xworld;
  triple n;
  triple xdisp;
  int sliding;
  int isWheel;
  double depth, maxDepth;
  cdRecord *cdr1, *cdr2;
  contactPatch *patch;
  synObject *otherData;
  double lastTimeActive;
  dynoContact *next;
  int active;

  dynoContact(void) { 
    sliding = 0; isWheel = 0; l = NULL; ; patch = NULL; 
    otherData = NULL; cdr1 = cdr2 = NULL;
    next = NULL;
    lastTimeActive = 0;
    active = 0;
  }

  ~dynoContact(void) {
    if (patch) delete patch;
  }
};



#endif /* INCcontactLocal_h */
