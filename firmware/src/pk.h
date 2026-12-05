/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef GRIMM_PK_H
#define GRIMM_PK_H
#include <stdint.h>
/* (GR!MM BT fork) the tricks' settings, KNOB 1..4 while a trick's key is held (grimm.c pf_edit): TAPE STOP: STOP
 * (0.1 .. 4 s), RETURN (0 .. 1 s), DEPTH (10 % .. a full stop); REVERSE: SIZE; STUTTER: SIZE, PITCH (-12 .. +12),
 * DECAY (each loop quieter), GATE (how much of the loop sounds); FILTER DOWN / UP: TIME (0.2 .. 4 s), RESO. The
 * defaults are GR!MM's own tricks */
enum { PK_TSTOP, PK_TBACK, PK_TDEPTH, PK_RSIZE, PK_SSIZE, PK_SPITCH, PK_SDECAY, PK_SGATE, PK_FDT, PK_FDR, PK_FUT, PK_FUR, NPK };
static const int8_t PK_MIN[NPK] = {1, 0, 1, 0, 0, -12, 0, 1, 2, 0, 2, 0};
static const int8_t PK_MAX[NPK] = {40, 20, 10, 2, 4, 12, 9, 10, 40, 10, 40, 10};
static const int8_t PK_DEF[NPK] = {10, 6, 10, 2, 2, 0, 0, 10, 20, 0, 23, 0};
static volatile int8_t pk[NPK] = {10, 6, 10, 2, 2, 0, 0, 10, 20, 0, 23, 0};
#endif
