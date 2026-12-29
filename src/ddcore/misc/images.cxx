#define D2K_INTERNAL
#include <systemIncs.h>

int writePPM(int w, int h, char *RGBbuf, FILE *fp) {
  int numWritten;

  fprintf(fp, "P6\n");
  fprintf(fp, "%d %d 255\n", w, h);

  numWritten = fwrite(RGBbuf, 1, w * h * 3, fp);
  if (numWritten != w * h * 3) {
    logError("writePPM");
    logPrintf("  only wrote %d bytes; should have written %d\n", numWritten,
              w * h * 3);
  }
  return 1;
}

int writePPM(int w, int h, char *RGBbuf, const char *filename) {
  FILE *fp = fopen(filename, "w");
  if (!fp) {
    logError("writePPM");
    logPrintf("  unable to open file %s for output\n", filename);
    return 0;
  }

  if (writePPM(w, h, RGBbuf, fp)) {
    fclose(fp);
    return 1;
  }
  fclose(fp);
  return 0;
}

int writePGM(int w, int h, char *buf, FILE *fp) {
  int numWritten;

  fprintf(fp, "P5\n");
  fprintf(fp, "%d %d 255\n", w, h);

  numWritten = fwrite(buf, 1, w * h, fp);
  if (numWritten != w * h) {
    logError("writePGM");
    logPrintf("  only wrote %d bytes; should have written %d\n", numWritten,
              w * h);
  }
  return 1;
}

int writePGM(int w, int h, char *buf, const char *filename) {
  FILE *fp = fopen(filename, "w");
  if (!fp) {
    logError("writePGM");
    logPrintf("  unable to open file %s for output\n", filename);
    return 0;
  }

  if (writePGM(w, h, buf, fp)) {
    fclose(fp);
    return 1;
  }
  fclose(fp);
  return 0;
}
