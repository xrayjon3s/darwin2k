typedef union {
  int ival;
  double dval;        
  dfExpr *expr;
  dfStatement *stmt;
  ptrList *plist;
} YYSTYPE;
#define	NOP	257
#define	IF	258
#define	RETURN	259
#define	METRIC	260
#define	WEIGHTS	261
#define	NE	262
#define	EQ	263
#define	LT	264
#define	GT	265
#define	LTE	266
#define	GTE	267
#define	MIN_M	268
#define	MAX_M	269
#define	AVG_M	270
#define	RANDOM	271
#define	INDEX	272
#define	CFG_ID	273
#define	INT	274
#define	DOUBLE	275
#define	RELOP	276
#define	AND	277
#define	OR	278
#define	FABS	279
#define	FPC	280
#define	STAT	281
#define	UNARY_FUNC	282
#define	UMINUS	283
#define	LOWER_THAN_ELSE	284
#define	ELSE	285
#define	STRUCT_PTR	286


extern YYSTYPE dflval;
