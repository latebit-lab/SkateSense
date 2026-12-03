/*
 * mem_common.h
 *
 * Heap capabilities for the large application buffers (captures, dataset
 * index, export/JSON scratch). On a module with PSRAM (ESP32-WROVER) they go
 * to external RAM; on a target without it (ESP32-C3) they come from internal
 * RAM, which is enough for the ~100 KB the application needs at most.
 */

#ifndef APP_COMMON_MEM_COMMON_H_
#define APP_COMMON_MEM_COMMON_H_

#include "sdkconfig.h"
#include "esp_heap_caps.h"

#if CONFIG_SPIRAM
#define APP_BIG_BUF_CAPS	MALLOC_CAP_SPIRAM
#else
#define APP_BIG_BUF_CAPS	MALLOC_CAP_8BIT
#endif

#endif /* APP_COMMON_MEM_COMMON_H_ */
