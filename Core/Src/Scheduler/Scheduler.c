#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "../../Inc/Scheduler/Scheduler.h"

typedef struct {
    Updateable* updateable;
    TickType_t period_ticks;
    TickType_t next_run_tick;
    int suspended;
} ScheduledUpdateable;

static ScheduledUpdateable scheduledTasks[MAX_SENSORS];
static int taskCount = 0;
static TickType_t basePeriodTicks = 10;
static Scheduler* activeScheduler = NULL;
static TaskHandle_t workerTaskHandle = NULL;

#define WORKER_STACK_SIZE 1024
#define WORKER_PRIORITY   (tskIDLE_PRIORITY + 3)

// Deterministic FreeRTOS worker task: executes due Updateables in exact array order
static void workerTask(void* pvParameters) {
    (void)pvParameters;
    TickType_t lastWakeTime = xTaskGetTickCount();

    // Align all scheduled items to the same initial tick
    for (int i = 0; i < taskCount; i++) {
        scheduledTasks[i].next_run_tick = lastWakeTime;
    }

    for (;;) {
        if (activeScheduler != NULL && activeScheduler->running) {
            TickType_t now = xTaskGetTickCount();

            for (int i = 0; i < taskCount; i++) {
                ScheduledUpdateable* entry = &scheduledTasks[i];
                if (entry->updateable == NULL || entry->suspended) {
                    continue;
                }

                // Signed subtraction handles 32-bit tick rollover safely
                if ((int32_t)(now - entry->next_run_tick) >= 0) {
                    Task task;
                    TaskInit(&task, entry->updateable, entry->updateable->hz);
                    TaskExecute(&task);

                    // Advance next deadline without drift; resync if severely overrun
                    entry->next_run_tick += entry->period_ticks;
                    if ((int32_t)(now - entry->next_run_tick) >= (int32_t)entry->period_ticks) {
                        entry->next_run_tick = now + entry->period_ticks;
                    }
                }
            }
        }

        vTaskDelayUntil(&lastWakeTime, basePeriodTicks);
    }
}

void SchedulerInit(Scheduler* scheduler, Updateable* updatableArray[]) {
    if (scheduler == NULL || updatableArray == NULL) {
        return;
    }

    activeScheduler = scheduler;
    scheduler->running = 1;
    taskCount = 0;
    basePeriodTicks = pdMS_TO_TICKS(10); // Default 100 Hz base tick

    for (int i = 0; updatableArray[i] != NULL && taskCount < MAX_SENSORS; i++) {
        Updateable* updateable = updatableArray[i];
        if (updateable->hz <= 0 || updateable->hz > MAX_HZ) {
            continue;
        }

        TickType_t period = pdMS_TO_TICKS(1000 / updateable->hz);
        if (period == 0) {
            period = 1;
        }

        scheduledTasks[taskCount].updateable = updateable;
        scheduledTasks[taskCount].period_ticks = period;
        scheduledTasks[taskCount].next_run_tick = 0;
        scheduledTasks[taskCount].suspended = 0;
        taskCount++;

        if (period < basePeriodTicks) {
            basePeriodTicks = period;
        }
    }

    if (workerTaskHandle == NULL) {
        xTaskCreate(workerTask, "SchedulerWorker", WORKER_STACK_SIZE, NULL,
                    WORKER_PRIORITY, &workerTaskHandle);
    }
}

void SchedulerRun(Scheduler* scheduler) {
    if (scheduler != NULL) {
        scheduler->running = 1;
    }
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        vTaskStartScheduler();
    }
}

void SchedulerStop(Scheduler* scheduler) {
    if (scheduler != NULL) {
        scheduler->running = 0;
    }
}

void SchedulerSuspendUpdateable(const char* name) {
    if (name == NULL) return;
    for (int i = 0; i < taskCount; i++) {
        if (scheduledTasks[i].updateable != NULL &&
            strcmp(scheduledTasks[i].updateable->name, name) == 0) {
            scheduledTasks[i].suspended = 1;
            return;
        }
    }
}

void SchedulerResumeUpdateable(const char* name) {
    if (name == NULL) return;
    for (int i = 0; i < taskCount; i++) {
        if (scheduledTasks[i].updateable != NULL &&
            strcmp(scheduledTasks[i].updateable->name, name) == 0) {
            scheduledTasks[i].suspended = 0;
            scheduledTasks[i].next_run_tick = xTaskGetTickCount();
            return;
        }
    }
}

void SchedulerGetStats(void) {
    if (workerTaskHandle != NULL) {
        TaskStatus_t taskStatus;
        vTaskGetInfo(workerTaskHandle, &taskStatus, pdTRUE, eInvalid);
        (void)taskStatus;
    }
}

void SchedulerCleanup(void) {
    if (workerTaskHandle != NULL) {
        vTaskDelete(workerTaskHandle);
        workerTaskHandle = NULL;
    }
    activeScheduler = NULL;
    taskCount = 0;
}
