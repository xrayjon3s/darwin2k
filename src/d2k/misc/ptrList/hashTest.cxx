#include <ptrHash.h>

void main(void) {
  ptrHash *h1 = new ptrHash(10);
  ptrHash *h2 = new ptrHash(0);
  ptrHash *h3 = new ptrHash(15);
  ptrHash *h4 = new ptrHash(16);
  ptrHash *h5 = new ptrHash(512);
  ptrHash *h6 = new ptrHash(16383);
  ptrHash *h7 = new ptrHash(16384);
  ptrHash *h8 = new ptrHash(1048576);
  ptrHash *h9 = new ptrHash(40000);
  ptrHash *h10 = new ptrHash(0xffffffff);
}
