#ifndef INCdynoContactor_h
#define INCdynoContactor_h

class dynoContactor : public dynoComponent {
  MAKE_COVER_FUNCTION_NO_CONS(dynoContactor);
  DECLARE_PARENT_CLASS(dynoComponent);

  dynoContactor(dynamicSystem *ds);
  ~dynoContactor(void);

  ptrList contacts;
  ptrList dcRecord;

  typedef enum { FRICTIONLESS = 1, ROLLING = 2, POINT = 4 } contactType; 

  int update(&violated);

  int addLink(link *l, contactType type, double muS, double muD);
  int addFixedObject(mpoly *p, double muS, double muD);
  int addFixedObjects(ptrList *p, double muS, double muD);
  int removeLink(link *l);
  int removeObjects(mpolyList *p);
};

#endif /* INCdynoContactor_h */
