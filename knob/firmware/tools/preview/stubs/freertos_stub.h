#pragma once
#include <deque>
#include <vector>
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFFFFFFu
#define pdMS_TO_TICKS(x) (x)
struct StubSem { int x; };
typedef StubSem *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new StubSem{0}; }
static inline int xSemaphoreTake(SemaphoreHandle_t, uint32_t) { return 1; }
static inline int xSemaphoreGive(SemaphoreHandle_t) { return 1; }
struct StubQ { size_t item, cap; std::deque<std::vector<uint8_t>> q; };
typedef StubQ *QueueHandle_t;
static inline QueueHandle_t xQueueCreate(size_t n, size_t item) { return new StubQ{item, n, {}}; }
static inline int xQueueSend(QueueHandle_t q, const void *p, uint32_t) { if (q->q.size() >= q->cap) return 0; q->q.emplace_back((const uint8_t *)p, (const uint8_t *)p + q->item); return 1; }
static inline int xQueueReceive(QueueHandle_t q, void *p, uint32_t) { if (q->q.empty()) return 0; memcpy(p, q->q.front().data(), q->item); q->q.pop_front(); return 1; }
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) (void)(m)
#define portEXIT_CRITICAL(m) (void)(m)
typedef void (*TaskFunction_t)(void *);
static inline int xTaskCreatePinnedToCore(TaskFunction_t, const char *, int, void *, int, void *, int) { return 1; }
static inline void vTaskDelay(uint32_t) {}
static inline void vTaskDelayUntil(TickType_t *, TickType_t) {}
static inline TickType_t xTaskGetTickCount() { return millis(); }
