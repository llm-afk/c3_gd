#pragma once
#include "axis_offline_ident.h"
bool gd_ident_active(void);
void gd_ident_close(void);
void gd_ident_ping(void);
void gd_ident_begin(void);
int gd_ident_next(void);
void gd_ident_solve(void);
unsigned gd_ident_commit(axis_offline_ident_result_t *out);

