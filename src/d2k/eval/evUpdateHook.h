#ifndef INCevUpdateHook_h
#define INCevUpdateHook_h

class evUpdateHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(evUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  evaluator *ev;

  inline evUpdateHook(evaluator *EV) {
    ev = EV;
  }

  inline int update(int &violated, int shortCircuit) { 
    return ev->update(violated, shortCircuit);
  }
};

typedef int (*postAccelHookCB)(synObject *obj);

class postAccelHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(evUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  synObject *obj;
  postAccelHookCB hookCB;

  inline postAccelHook(synObject *Obj, 
		postAccelHookCB HookCB) {
    obj = Obj;
    hookCB = HookCB;
    applyAfterAccel = 1;
  }

  inline int update(int &violated, int shortCircuit) { 
    violated = 0;
    return (*hookCB)(obj);
  }
};

#endif /* INCevUpdateHook_h */
