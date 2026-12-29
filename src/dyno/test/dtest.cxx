#define D2K_INTERNAL

#include <systemIncs.h>
#include <dynoGlobals.h>
#include <dynoUser.h>
#include <dynoAux.h>

#define BLOCK_SIZE 10
#define MAXBLOCK 1000
#define MAXCOL (BLOCK_SIZE * MAXBLOCK)
#define TEST_SIZE 2

int bkpt = -1;

// add a random matrix slice to both mResult and smResult and check equality
int addTest(sparseColMatrix &smResult, matrix &mResult) {
  matrix m(6, BLOCK_SIZE);
  int col = BLOCK_SIZE * (lrand48() % MAXBLOCK);
  int i, j, k;
  int deleteSlice = 0;

  sparseColMatrix smTemp;
  matrix temp(6, MAXCOL), temp2(6, MAXCOL);
  temp = 0;

  for (k = 0; k < TEST_SIZE; k++) {
    temp2 = 0;
    for (j = 0; j < 6; j++) {
      for (i = 0; i < BLOCK_SIZE; i++) {
        m(j, i) = (lrand48() % 21) - 10;
      }
    }

    // create matrix slice and corresponding sparse matrix
    matrixSlice *ms = new matrixSlice(BLOCK_SIZE, col);
    *ms->m = m;
    if (smTemp.addSlice(ms)) {
      delete ms;
    }

    // create equivalent matrix
    temp2.setBlock(m, 0, col);
    temp += temp2;
  }

  matrix equiv;
  smTemp.expand(equiv, MAXCOL);

  if (equiv != temp) {
    logError("addTest");
    logPrintf("  temp matrices are not equal\n");
    PRINT_SMATRIX(smTemp);
    PRINT_MATRIX(equiv);
    PRINT_MATRIX(temp);
    return 0;
  }

  mResult += temp;
  smResult += smTemp;

  smResult.expand(equiv, MAXCOL);
  if (equiv != mResult) {
    logError("addTest");
    logPrintf("  result matrices are not equal\n");
    PRINT_SMATRIX(smResult);
    PRINT_MATRIX(equiv);
    PRINT_MATRIX(mResult);
    return 0;
  }

  return 1;
}

// multiply both mResult and smResult by a random matrix and check equality
int multTest(sparseColMatrix &sm, matrix &mm) {
  matrix m(6, 6);
  int col = BLOCK_SIZE * (lrand48() % MAXBLOCK);
  int i, j;

  for (j = 0; j < 6; j++) {
    for (i = 0; i < 6; i++) {
      m(j, i) = ((lrand48() % 5) - 2) / 2.0;
    }
  }

  matrix foo;
  sparseColMatrix smResult;
  mmult(smResult, m, sm);
  mmult(foo, m, mm);

  matrix equiv;
  smResult.expand(equiv, MAXCOL);
  if (equiv != foo) {
    logError("multTest");
    logPrintf("  result matrices are not equal\n");
    PRINT_SMATRIX(sm);
    PRINT_MATRIX(mm);
    PRINT_SMATRIX(smResult);
    PRINT_MATRIX(equiv);
    PRINT_MATRIX(foo);
    return 0;
  }

  return 1;
}

int accumTest(sparseColMatrix &smResult, matrix &mResult) {
  matrix m(6, BLOCK_SIZE);
  int col = BLOCK_SIZE * (lrand48() % MAXBLOCK);
  int i, j, k;
  int deleteSlice = 0;

  sparseColMatrix smTemp;
  matrix temp(6, MAXCOL), temp2(6, MAXCOL);
  temp = 0;

  for (k = 0; k < TEST_SIZE; k++) {
    temp2 = 0;
    for (j = 0; j < 6; j++) {
      for (i = 0; i < BLOCK_SIZE; i++) {
        m(j, i) = (lrand48() % 21) - 10;
      }
    }

    // create matrix slice and corresponding sparse matrix
    matrixSlice *ms = new matrixSlice(BLOCK_SIZE, col);
    *ms->m = m;
    if (smTemp.addSlice(ms)) {
      delete ms;
    }

    // create equivalent matrix
    temp2.setBlock(m, 0, col);
    temp += temp2;
  }

  matrix equiv;
  smTemp.expand(equiv, MAXCOL);

  if (equiv != temp) {
    logError("accumTest");
    logPrintf("  temp matrices are not equal\n");
    PRINT_SMATRIX(smTemp);
    PRINT_MATRIX(equiv);
    PRINT_MATRIX(temp);
    return 0;
  }

  // we've built up temp/smTemp; now built up the multiplier matrix

  matrix m2(6, 6);

  for (j = 0; j < 6; j++) {
    for (i = 0; i < 6; i++) {
      m2(j, i) = ((lrand48() % 5) - 2) / 2.0;
    }
  }

  mResult += m2 * temp;
  mmultAccum(smResult, m2, smTemp);

  smResult.expand(equiv, MAXCOL);
  if (equiv != mResult) {
    logError("accumTest");
    logPrintf("  result matrices are not equal\n");
    PRINT_SMATRIX(smResult);
    PRINT_MATRIX(equiv);
    PRINT_MATRIX(mResult);
    return 0;
  }

  return 1;
}

int main(int argc, char *argv[]) {
  sparseColMatrix smResult;
  matrix result(6, MAXCOL);
  int i;

  if (argc == 2) {
    bkpt = atoi(argv[1]);
  }

  srand48(0xC0FFEE);

  for (i = 0; i < 100; i++) {
    if (i == bkpt) {
      logPrintf("at breakpoint");
    }
    if (!addTest(smResult, result)) {
      logError("main");
      logPrintf("  failed addTest %d\n", i);
      exit(-1);
    }
    if (!accumTest(smResult, result)) {
      logError("main");
      logPrintf("  failed accumTest %d\n", i);
      exit(-1);
    }
    if (!multTest(smResult, result)) {
      logError("main");
      logPrintf("  failed multTest %d\n", i);
      exit(-1);
    }
  }

  logPrintf("---finished %d tests successfully\n", i);

  return 0;
}
