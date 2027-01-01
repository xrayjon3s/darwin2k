#ifndef INCddRandom_h
#define INCddRandom_h

/** @name ddRandom.h
 * @memo Random numbers with a state for each thread.
 * @doc These return the same sequences as srand48(), lrand48(), and drand48().
 * Those share one state between all threads, so the results of simulations that
 * run at the same time would depend on each other.
 */

//@{

/// Starts a sequence. Without this, it starts as with an uninitialized lrand48.
void seedRandom(long seed);

/// returns an integer between 0 and 2^31 - 1
long randomInteger(void);

/// returns a number >= 0 and < 1
double randomDouble(void);

//@}

#endif /* INCddRandom_h */
