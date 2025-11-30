
#ifndef TIME_HAL_H_
#define TIME_HAL_H_

#include "main.h"

// time difference, 32 bits always sufficient
typedef int32_t timeDelta_t;
// millisecond time
typedef uint32_t timeMs_t ;
// microsecond time
typedef uint32_t timeUs_t;
#define TIMEUS_MAX UINT32_MAX

static inline timeDelta_t cmpTimeUs(timeUs_t a, timeUs_t b) { return (timeDelta_t)(a - b); }

void TIME_SetTimeOut(uint32_t time);

uint32_t TIME_GetTimeOut(void);

void HAL_IncTick(void);

uint32_t HAL_GetTick(void);

uint32_t TIME_GetMicroSec_SYSTICK(void);

uint32_t TIME_GetMilliSec_SYSTICK(void);

uint32_t TIME_GetMicroSec(void);

uint32_t TIME_GetMilliSec(void);

void TIME_DelayMilliSec(uint32_t msec);

void TIME_DelayMicroSec(uint32_t usec);



#endif
