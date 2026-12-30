// Compares two text files token by token. Numbers may differ by
// tolerance * max(1, |expected|); everything else has to match exactly.
//
// usage: compare_numbers <expected> <actual> <tolerance>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>

static bool parseNumber(const std::string &s, double &value) {
  char *end;
  value = strtod(s.c_str(), &end);
  return !s.empty() && *end == '\0';
}

int main(int argc, char *argv[]) {
  if (argc != 4) {
    fprintf(stderr, "usage: %s <expected> <actual> <tolerance>\n", argv[0]);
    return 2;
  }
  std::ifstream expected(argv[1]), actual(argv[2]);
  if (!expected || !actual) {
    fprintf(stderr, "can't open %s\n", expected ? argv[2] : argv[1]);
    return 2;
  }
  const double tolerance = atof(argv[3]);

  std::string line1, line2;
  double worst = 0;
  int worstLine = 0, numBad = 0, lineNumber = 0;
  while (true) {
    const bool more1 = bool(std::getline(expected, line1));
    const bool more2 = bool(std::getline(actual, line2));
    lineNumber++;
    if (more1 != more2) {
      printf("files have different lengths (line %d)\n", lineNumber);
      return 1;
    }
    if (!more1) break;
    std::istringstream tokens1(line1), tokens2(line2);
    std::string t1, t2;
    bool badLine = false;
    while (true) {
      const bool has1 = bool(tokens1 >> t1), has2 = bool(tokens2 >> t2);
      if (has1 != has2) badLine = true;
      if (!has1 || !has2) break;
      double v1, v2;
      if (parseNumber(t1, v1) && parseNumber(t2, v2)) {
        // written so that a NaN on either side counts as a difference
        const double diff = fabs(v1 - v2) / std::max(1.0, fabs(v1));
        if (!(diff <= worst)) {
          worst = diff;
          worstLine = lineNumber;
        }
        if (!(diff <= tolerance)) badLine = true;
      } else if (t1 != t2) {
        badLine = true;
      }
    }
    if (badLine && numBad++ < 5) {
      printf("line %d differs:\n  expected %s\n  actual   %s\n", lineNumber,
             line1.c_str(), line2.c_str());
    }
  }
  printf("largest difference %g (line %d), tolerance %g, %d of %d lines bad\n",
         worst, worstLine, tolerance, numBad, lineNumber - 1);
  return numBad ? 1 : 0;
}
