#ifndef INC_FREERTOS_H
#define INC_FREERTOS_H

#include <stdint.h>

typedef int32_t BaseType_t;
typedef uint32_t UBaseType_t;
typedef uint32_t TickType_t;
typedef uint32_t EventBits_t;

#define pdFALSE ((BaseType_t)0)
#define pdTRUE ((BaseType_t)1)
#define portMAX_DELAY ((TickType_t)0xFFFFFFFFUL)
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portYIELD_FROM_ISR(x) ((void)(x))
#define tskIDLE_PRIORITY ((UBaseType_t)0U)
#define INCLUDE_uxTaskGetStackHighWaterMark 1

#endif // INC_FREERTOS_H
