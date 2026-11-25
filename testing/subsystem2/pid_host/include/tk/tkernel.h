#ifndef TK_STUB_H
#define TK_STUB_H
#include <stdint.h>
typedef int ER; typedef int INT; typedef unsigned int UINT;
typedef struct { uint32_t lo; int32_t hi; } SYSTIM;
#define E_OK 0
ER tk_get_otm(SYSTIM *t);
#endif
