#ifndef INCimages_h
#define INCimages_h

#include <stdio.h>

/*MAKEDOC++ */

/** @name images.h
 * @memo Functions for reading and writing images
 */

//@{

/// writes a PPM image to a file
int writePPM(int w, int h, char *RGBbuf, const char *filename);

/// writes a PPM image to a file
int writePPM(int w, int h, char *RGBbuf, FILE *fp);

/// writes a PGM image to a file
int writePGM(int w, int h, char *buf, const char *filename);

/// writes a PGM image to a file
int writePGM(int w, int h, char *buf, FILE *fp);

//@}

#endif /* INCimages_h */
