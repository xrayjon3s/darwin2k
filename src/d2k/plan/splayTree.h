//////////////////////////////////////////////////////////////////////
//
// splay tree code based on Dan Sleator's publicly-available code
// 
//////////////////////////////////////////////////////////////////////
#ifndef INCsplayTree_h
#define INCsplayTree_h

class plannerCell;

class searchNode {
public:
  float state[6];          // current state
  float dist;               // distance to goal
  float cost;
  searchNode *prev;         // previous node
  plannerCell *cell;
  char whichCmd;            // index into array of possible commands
  char nm;                  // number of maneuvers
  char sameCell;
  

  searchNode(float Dist, char Nm, char Cmd, searchNode *Prev, plannerCell *c,
	     char SameCell, float *State) {
    dist = Dist;
    nm = Nm;
    prev = Prev;
    whichCmd = Cmd;
    sameCell = SameCell;
    cell = c;
    bcopy(State, state, 6*sizeof(float));
  }
  searchNode(float Dist, char Nm, char Cmd, searchNode *Prev, plannerCell *c,
	     char SameCell) {
    dist = Dist;
    nm = Nm;
    prev = Prev;
    whichCmd = Cmd;
    sameCell = SameCell;
    cell = c;
  }
};

class itemNode {
public:
  float val;
  int numItems;
  int maxItems;
  itemNode *left, *right;

  searchNode **i;

  itemNode(float Key, searchNode *I = NULL);
  itemNode(float Key, int NumItems, searchNode *I = NULL);
  ~itemNode(void);

  void insertItem(searchNode *I);
  int deleteItem(searchNode *I);
  int isPresent(searchNode *I);
};

// At each node in the tree, many items may be stored.  All items at a node
// have the same value.
class splayTree {
  int size;
  itemNode *root;
public:
  splayTree(void);
  splayTree(float val, searchNode *I);
  ~splayTree(void);

  searchNode *popMin(void);
  int getSize(void) { return size; }
  void splay(float val);
  void insertItem(float val, searchNode *I);
  void deleteItem(float val, searchNode *I);
  void deleteSubtree(itemNode *root);
};

#endif /* INCsplayTree_h */
