#include <systemIncs.h>


int writePPM(int w, int h, char *RGBbuf, FILE *fp) {
  int numWritten;

  fprintf(fp, "P6\n");
  fprintf(fp, "%d %d 255\n", w, h);
  
  numWritten = fwrite(RGBbuf, 1, w*h*3, fp);
  if (numWritten != w*h*3) {
    logError("writePPM");
    logPrintf("  only wrote %d bytes; should have written %d\n",
	      numWritten, w*h*3);
  }
  return 1;
}

int writePPM(int w, int h, char *RGBbuf, const char *filename){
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
