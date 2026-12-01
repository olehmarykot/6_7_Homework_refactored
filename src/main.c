#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include "esp_random.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define BUFFER_CAPACITY       ((size_t)64)
#define TEMP_PERIOD_MS        UINT32_C(100)
#define HUM_PERIOD_MS         UINT32_C(50)
#define HUM_PAUSE_MS          UINT32_C(3000)
#define REPORT_PERIOD_MS      UINT32_C(2000)

#define TEMP_BASE_C           (20.0f)
#define TEMP_RANDOM_STEPS     UINT32_C(100)
#define HUM_BASE_PCT          (40.0f)
#define HUM_RANDOM_STEPS      UINT32_C(300)
#define SAMPLE_SCALE          (10.0f)
#define HUM_PAUSE_ONE_IN      UINT32_C(50)

// Report has higher priority to collect samples promptly at its deadline.
// Both producers have equal priority; all tasks block between operations.
#define PRIO_TEMP             ((UBaseType_t)4)
#define PRIO_HUM              ((UBaseType_t)4)
#define PRIO_REPORT           ((UBaseType_t)5)

// ESP-IDF stack depths are in bytes. Override after measuring HWM.
#ifndef TEMP_STACK_BYTES
#define TEMP_STACK_BYTES UINT32_C(4096)
#endif
#ifndef HUM_STACK_BYTES
#define HUM_STACK_BYTES UINT32_C(4096)
#endif
#ifndef REPORT_STACK_BYTES
#define REPORT_STACK_BYTES UINT32_C(4096)
#endif
#define STACK_ELEMENTS(bytes) ((bytes) / sizeof(StackType_t))

typedef struct {
    const char *name;
    float data[BUFFER_CAPACITY];
    size_t count;
    uint32_t dropped;
} sensor_buf_t;

typedef struct {
    float avg, min, max;
    size_t count;
    uint32_t dropped;
} sensor_stats_t;

static sensor_buf_t temp_buf = { .name = "temperature" };
static sensor_buf_t hum_buf = { .name = "humidity" };
static StaticSemaphore_t mutex_storage;
static SemaphoreHandle_t buffer_mutex;

static StaticTask_t temp_tcb, hum_tcb, report_tcb;
static StackType_t temp_stack[STACK_ELEMENTS(TEMP_STACK_BYTES)];
static StackType_t hum_stack[STACK_ELEMENTS(HUM_STACK_BYTES)];
static StackType_t report_stack[STACK_ELEMENTS(REPORT_STACK_BYTES)];
static TaskHandle_t temp_handle, hum_handle;

static void lock_buffers(void)
{
    if (xSemaphoreTake(buffer_mutex, portMAX_DELAY) != pdTRUE) abort();
}

static void unlock_buffers(void)
{
    if (xSemaphoreGive(buffer_mutex) != pdTRUE) abort();
}

// Buffer logic is independent of FreeRTOS; caller owns synchronization.
static void buffer_push(sensor_buf_t *buf, float value)
{
    if (buf->count < BUFFER_CAPACITY) {
        buf->data[buf->count++] = value;
    } else if (buf->dropped < UINT32_MAX) {
        buf->dropped++; // Drop newest; keep existing samples.
    }
}

static void add_sample(sensor_buf_t *buf, float value)
{
    lock_buffers();
    buffer_push(buf, value);
    unlock_buffers();
}

// Read-only calculation; caller must ensure a stable buffer.
static sensor_stats_t calculate_stats(const sensor_buf_t *buf)
{
    sensor_stats_t stats = { .count = buf->count, .dropped = buf->dropped };
    if (buf->count != 0) {
        float sum = 0.0f;
        stats.min = stats.max = buf->data[0];
        for (size_t i = 0; i < buf->count; i++) {
            float value = buf->data[i];
            sum += value;
            if (value < stats.min) stats.min = value;
            if (value > stats.max) stats.max = value;
        }
        stats.avg = sum / (float)buf->count;
    }
    return stats;
}

// Called only while the mutex is held.
static sensor_stats_t collect_stats(sensor_buf_t *buf)
{
    sensor_stats_t stats = calculate_stats(buf);
    buf->count = 0;
    buf->dropped = 0;
    return stats;
}

static void temp_task(void *arg)
{
    (void)arg;
    for (;;) {
        float value = TEMP_BASE_C + (esp_random() % TEMP_RANDOM_STEPS) / SAMPLE_SCALE;
        add_sample(&temp_buf, value);
        vTaskDelay(pdMS_TO_TICKS(TEMP_PERIOD_MS));
    }
}

static void hum_task(void *arg)
{
    (void)arg;
    for (;;) {
        float value = HUM_BASE_PCT + (esp_random() % HUM_RANDOM_STEPS) / SAMPLE_SCALE;
        add_sample(&hum_buf, value);
        if (esp_random() % HUM_PAUSE_ONE_IN == 0) {
            vTaskDelay(pdMS_TO_TICKS(HUM_PAUSE_MS));
        }
        vTaskDelay(pdMS_TO_TICKS(HUM_PERIOD_MS));
    }
}

static void print_stats(const char *name, sensor_stats_t stats)
{
    if (stats.count == 0) {
        printf("%s: No data (n=0, dropped=%lu)", name, (unsigned long)stats.dropped);
    } else {
        printf("%s: avg=%.1f min=%.1f max=%.1f n=%u dropped=%lu",
               name, (double)stats.avg, (double)stats.min, (double)stats.max,
               (unsigned)stats.count, (unsigned long)stats.dropped);
    }
}

static void report_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(REPORT_PERIOD_MS));

        lock_buffers();
        sensor_stats_t temp = collect_stats(&temp_buf);
        sensor_stats_t hum = collect_stats(&hum_buf);
        unlock_buffers();

        // No slow UART output or HWM scans while holding the mutex.
        print_stats(temp_buf.name, temp);
        printf(" | ");
        print_stats(hum_buf.name, hum);
        printf(" | free heap: %lu | min free heap: %lu\n",
               (unsigned long)esp_get_free_heap_size(),
               (unsigned long)esp_get_minimum_free_heap_size());
        printf("HWM bytes: temp=%u/%u hum=%u/%u report=%u/%u\n",
               (unsigned)uxTaskGetStackHighWaterMark(temp_handle), (unsigned)TEMP_STACK_BYTES,
               (unsigned)uxTaskGetStackHighWaterMark(hum_handle), (unsigned)HUM_STACK_BYTES,
               (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)REPORT_STACK_BYTES);
    }
}

void app_main(void)
{
    buffer_mutex = xSemaphoreCreateMutexStatic(&mutex_storage);
    if (buffer_mutex == NULL) abort();

    temp_handle = xTaskCreateStatic(temp_task, "temp", TEMP_STACK_BYTES,
                                    NULL, PRIO_TEMP, temp_stack, &temp_tcb);
    hum_handle = xTaskCreateStatic(hum_task, "hum", HUM_STACK_BYTES,
                                   NULL, PRIO_HUM, hum_stack, &hum_tcb);
    if (temp_handle == NULL || hum_handle == NULL) abort();

    if (xTaskCreateStatic(report_task, "report", REPORT_STACK_BYTES,
                          NULL, PRIO_REPORT, report_stack, &report_tcb) == NULL) abort();
}
