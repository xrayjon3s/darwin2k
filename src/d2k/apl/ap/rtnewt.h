#ifndef INCrtnewt_h
#define INCrtnewt_h

typedef void (*rnFunc)(float,float *,float *, float * float *); 

float rtnewt(rnFunc funcd, float x1, float x2, float xacc, float x3, float y3);

#endif /* INCrtnewt_h */
