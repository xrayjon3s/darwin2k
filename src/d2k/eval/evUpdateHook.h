#ifndef INCevUpdateHook_h
#define INCevUpdateHook_h

class evUpdateHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(evUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  evaluator *ev;

  evUpdateHook(evaluator *EV, dynamicSystem *ds) : dynoComponent(ds) {
    ev = EV;
  }

  int update(int &violated, int shortCircuit) { 
    return ev->update(violated, shortCircuit);
  }
};

#endif /* INCevUpdateHook_h */
