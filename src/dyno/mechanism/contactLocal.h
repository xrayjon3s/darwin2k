#ifndef INCcontactLocal_h
#define INCcontactLocal_h


class cdRecord {
public:
  link *l;
  cdPolyhedronObstacle *o;
  dynoContactor::contactType type;
  userContactCB *cb;
  void *userData;
  double muS, muD;
  double kp, kv;

  cdRecord(link *L, dynoContactor::contactType Type,
	   double MuS, double MuD,
	   userContactCB *CB = NULL, void *UserData = NULL) {
    l = L; type = Type; muS = MuS; muD = MuD; cb = CB; userData = UserData;
    kp = kv = -1;
    o = NULL;
  }

  cdRecord(cdPolyhedronObstacle *O, double MuS, double MuD) {
    o = O; muS = MuS; muD = MuD;
    l = NULL; type = dynoContactor::OBSTACLE; cb = NULL; userData = NULL;
    kp = kv = -1;
  }
};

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
