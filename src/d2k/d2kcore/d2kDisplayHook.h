#ifndef INCd2kDisplayHook_h
#define INCd2kDisplayHook_h

# ifdef D2K_INTERNAL
#  include <d2kComponent.h>
# else
#  include <darwin2k/d2kComponent.h>
# endif

class d2kDisplayHook : public d2kComponent {
 public:

  /** if 1, indicates that the simulation should initially be paused
   * when a graphical display is being used */
  int startPaused;

  d2kSimulator *sim;

  MAKE_COVER_FUNCTIONS(d2kDisplayHook);
  DECLARE_PARENT_CLASS(synObject);

  d2kDisplayHook(void) {
    startPaused = 1;
  }

  virtual int simInit(d2kSimulator *Sim) {
    sim = Sim;
    return 1;
  }

  /// reads display-related parameters
  virtual int readParams(paramParser *parser);

  /// returns 1 if a graphical display is being used
  virtual int usingDisplay(void) { return 1; }

  /// pauses or unpauses the simulation
  virtual void setPauseState(int paused) { }

  /// returns the current pause state
  virtual int getPauseState(void) { return 0; }
};


#endif /* INCd2kDisplayHook_h */
