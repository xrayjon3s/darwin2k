#ifndef INCsimUpdateHook_h
#define INCsimUpdateHook_h

class simUpdateHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(simUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  d2kSimulator *sim;

  simUpdateHook(d2kSimulator *SIM) {
    sim = SIM;
  }

  int update(int &violated, int shortCircuit) { 
    return sim->update(violated, shortCircuit);
  }
};

typedef int (*postAccelHookCB)(synObject *obj);

class postAccelHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(simUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  synObject *obj;
  postAccelHookCB hookCB;

  postAccelHook(synObject *Obj, 
		postAccelHookCB HookCB) {
    obj = Obj;
    hookCB = HookCB;
    applyAfterAccel = 1;
  }

  int update(int &violated, int shortCircuit) { 
    violated = 0;
    return (*hookCB)(obj);
  }
};

#endif /* INCsimUpdateHook_h */
