typedef union {
  int ival;
  double dval;
  char str[32];
  symbolTableEntry *val;
  component *comp;
  componentList *compList;
  componentListWrapper *compListWrap;
  componentContext *ctx;        
  componentDB *db;
} YYSTYPE;
#define	CONTEXT	257
#define	PARAMETER	258
#define	COMPONENT_LIST	259
#define	STRING	260
#define	LABEL	261
#define	INT	262
#define	DOUBLE	263


extern YYSTYPE compDBlval;
