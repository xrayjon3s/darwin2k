#ifndef INCimages_h
#define INCimages_h

int writePPM(int w, int h, char *RGBbuf, const char *filename);
int writePPM(int w, int h, char *RGBbuf, FILE *fp);

int writePGM(int w, int h, char *buf, const char *filename);
int writePGM(int w, int h, char *buf, FILE *fp);

#endif /* INCimages_h */
