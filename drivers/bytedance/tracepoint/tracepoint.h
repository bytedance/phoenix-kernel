// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022, Pico Immersive Pte. Ltd ("Pico"). All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef KEYWORD

#define KEYWORD_ENUM
#define KEYWORD(symbol) symbol,

enum TRACE_POINT_E{
#endif

KEYWORD(trace)
KEYWORD(usb)
KEYWORD(display)
KEYWORD(kmem)
KEYWORD(sched)
KEYWORD(kio)
KEYWORD(dp)
KEYWORD(wifi)
KEYWORD(gpu)
KEYWORD(traintime)
KEYWORD(fs)
KEYWORD(test)

#ifdef KEYWORD_ENUM
KEYWORD(TRACE_POINT_MAX)
};

#undef KEYWORD_ENUM
#undef KEYWORD
#endif
