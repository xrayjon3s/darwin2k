/* modified by Chris Leger, 2/96.  Converted to C++ template. */
/*
                An implementation of top-down splaying
                    D. Sleator <sleator@cs.cmu.edu>
    	                     March 1992

  "Splay trees", or "self-adjusting search trees" are a simple and
  efficient data structure for storing an ordered set.  The data
  structure consists of a binary tree, without parent pointers, and no
  additional fields.  It allows searching, insertion, deletion,
  deletemin, deletemax, splitting, joining, and many other operations,
  all with amortized logarithmic performance.  Since the trees adapt to
  the sequence of requests, their performance on real access patterns is
  typically even better.  Splay trees are described in a number of texts
  and papers [1,2,3,4,5].

  The code here is adapted from simple top-down splay, at the bottom of
  page 669 of [3].  It can be obtained via anonymous ftp from
  spade.pc.cs.cmu.edu in directory /usr/sleator/public.

  The chief modification here is that the splay operation works even if the
  item being splayed is not in the tree, and even if the tree root of the
  tree is NULL.  So the line:

                              t = splay(i, t);

  causes it to search for item with key i in the tree rooted at t.  If it's
  there, it is splayed to the root.  If it isn't there, then the node put
  at the root is the last one before NULL that would have been reached in a
  normal binary search for i.  (It's a neighbor of i in the tree.)  This
  allows many other operations to be easily implemented, as shown below.

  [1] "Fundamentals of data structures in C", Horowitz, Sahni,
       and Anderson-Freed, Computer Science Press, pp 542-547.
  [2] "Data Structures and Their Algorithms", Lewis and Denenberg,
       Harper Collins, 1991, pp 243-251.
  [3] "Self-adjusting Binary Search Trees" Sleator and Tarjan,
       JACM Volume 32, No 3, July 1985, pp 652-686.
  [4] "Data Structure and Algorithm Analysis", Mark Weiss,
       Benjamin Cummins, 1992, pp 119-130.
  [5] "Data Structures, Algorithms, and Performance", Derick Wood,
       Addison-Wesley, 1993, pp 367-375.
*/


#define D2K_INTERNAL
#include <globals.h>


#include <splayTree.h>

splayTree::splayTree(void) {
  root = NULL;
  size = 0;
}


splayTree::splayTree(float val, searchNode *I) {
  root = new itemNode(val, I);
  size = 1;
}

splayTree::~splayTree(void) {
  if (root) deleteSubtree(root);
}

void splayTree::deleteSubtree(itemNode *root) {
  if (root->left) deleteSubtree(root->left);
  if (root->right) deleteSubtree(root->right);
  for (int j = 0; j < root->numItems; j++) {
    if (root->i[j]) delete root->i[j];
  }
  delete root;
}

// Simple top down splay, not requiring i to be in the tree t.  
// What it does is described above.                             


void splayTree::splay(float val) {
  itemNode N(val);
  register itemNode *l, *r, *y, *t;

  t = root;

  if (root == NULL) {
    return;
  }

  N.left = N.right = NULL;
  l = r = &N;

  while (1) {
    if (val < t->val) {
      if (t->left == NULL) break;
      if (val < t->left->val) {
	y = t->left;                           /* rotate right */
	t->left = y->right;
	y->right = t;
	t = y;
	if (t->left == NULL) break;
      }
      r->left = t;                               /* link right */
      r = t;
      t = t->left;
    } else if (val > t->val) {
      if (t->right == NULL) break;
      if (val > t->right->val) {
	y = t->right;                          /* rotate left */
	t->right = y->left;
	y->left = t;
	t = y;
	if (t->right == NULL) break;
      }
      l->right = t;                              /* link left */
      l = t;
      t = t->right;
    } else {
      break;
    }
  }
  l->right = t->left;                                /* assemble */
  r->left = t->right;
  t->left = N.right;
  t->right = N.left;

  root = t;
}


searchNode *splayTree::popMin(void) {
  register itemNode *n = root;
  searchNode *retval = NULL;

  while (n && n->left) n = n->left;
  if (n) {
    if (n->numItems > 0) {
      retval = n->i[0];
      deleteItem(retval->cost, retval);
    }
  }
  return retval;
}

/* Insert i into the splayTree t, unless it's already there.    */
/* Return a pointer to the resulting splayTree.                 */

void splayTree::insertItem(float val, searchNode *I) {
  register itemNode *newNode;

  if (root == NULL) {
    root = new itemNode(val);
    size = 1;
    root->insertItem(I);
    return;
  }

  splay(val);
  if (val < root->val) {
    newNode = new itemNode(val);
    newNode->left = root->left;
    newNode->right = root;
    root->left = NULL;
    size++;
    root = newNode;
  } else if (val > root->val) {
    newNode = new itemNode(val);
    newNode->right = root->right;
    newNode->left = root;
    root->right = NULL;
    size++;
    root = newNode;
  } else { 
    // Just fall through and return the pointer to the new item
  }
  root->insertItem(I);
  return;
}

/* Deletes i from the splayTree if it's there.               */
/* Return a pointer to the resulting splayTree.              */

void splayTree::deleteItem(float val, searchNode *I) {
  register itemNode *x, *oldRoot;

  if (root == NULL) return;
  
  splay(val);
  if (val == root->val) {       
    if (root->deleteItem(I) == 0) {
      // Need to remove node
      if (root->left == NULL) {
	x = root;
	root = root->right;
	delete x;
      } else {
//	x = splay(i, root->left->val);
//	x->right = root->right;
	oldRoot = root;
	x = root->right;
	root = root->left;
	splay(val);
	root->right = x;
	delete oldRoot;
      }
      size--;
    }
  }
  return;
}



itemNode::itemNode(float Val, searchNode *I) {
  maxItems = 2;

  val = Val;
  i = new searchNode *[maxItems];
  if (I) {
    i[0] = I;
    numItems = 1;
  } else {
    numItems = 0;
  }
  left = right = NULL;
}


itemNode::itemNode(float Val, int NumItems, searchNode *I) {
  if (NumItems > 0) {
    numItems = maxItems = NumItems;
  } else {
    numItems = 0;
    maxItems = 1;
  }

  val = Val;
  if (maxItems > 0) {
    i = new searchNode *[maxItems];
    
    if (I) {
      for (int j = 0; j < numItems; j++) {
	i[j] = I+j;
      }
    }
  } else i = NULL;
  left = right = NULL;
}


itemNode::~itemNode(void) {
  if (i) delete [] i;
}


void itemNode::insertItem(searchNode *I) {
  register int j;

  if (numItems >= maxItems) {
    maxItems *= 2;
    searchNode **newitemList = new searchNode *[maxItems];
    for (j = 0; j < numItems; j++) {
      newitemList[j] = i[j];
    }
    if (i) delete [] i;
    i = newitemList;
  }
  i[numItems] = I;
  numItems++;
}


int itemNode::deleteItem(searchNode *I) {
  register int j;

  for (j = 0; j < numItems; j++) {
    if (I == i[j]) {
      i[j] = i[numItems-1];
      numItems--;
      break;
    }
  }
  return numItems;
}


int itemNode::isPresent(searchNode *I) {
  register int j;

  for (j = 0; j < numItems; j++) {
    if (I == i[j]) return 1;
  }
  return 0;
}

