// Minimal CMSIS-RTOS stubs for host-side tests of header-only logic.
#pragma once

#include <cstdint>

typedef uint32_t osStatus;
typedef void* osMessageQId;

#define taskENTER_CRITICAL_FROM_ISR() 0
#define taskEXIT_CRITICAL_FROM_ISR(x) ((void)(x))

static inline osStatus osThreadYield(void) { return 0; }
static inline osStatus osMessagePut(osMessageQId, uintptr_t, uint32_t) { return 0; }
