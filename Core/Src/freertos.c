/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_common.h"
#include "app_control.h"
#include "app_perception.h"
#include "app_ui.h"
#include "app_planning.h"
#include "app_supervisor.h"
#include "app_test_maze.h"
#include "lib_odometry.h"
#include "lib_maze.h"
#include "test_unit.h"  /* Unused in maze test flow — kept for reference */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Task1 */
osThreadId_t Task1Handle;
const osThreadAttr_t Task1_attributes = {
  .name = "Task1",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* ── Unit test functions (disabled — enable one at a time for testing) ── */
#if 0
void lidar_recv_test(void)
{
    RplidarDriver_t *drv = rplidar_get_default_driver();

    printf("\r\n========================================\r\n");
    printf("[LIDAR_TEST] Unit test start\r\n");
    printf("[LIDAR_TEST] USART3 @ 460800 baud, DMA1_Stream1\r\n");
    printf("========================================\r\n\r\n");
    fflush(stdout);

    TickType_t lastWakeTime = xTaskGetTickCount();
    uint32_t cycleCount = 0;
    bool scanStarted = false;
    TickType_t retryCooldownTick = 0;
    #define RETRY_COOLDOWN_MS  800U

    for (;;) {
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(50)); /* 50ms = 20Hz */
        cycleCount++;
        TickType_t now = xTaskGetTickCount();

        /* ── Phase 1: Start scanning (blocking init) ── */
        if (!scanStarted) {
            if (retryCooldownTick != 0) {
                if ((now - retryCooldownTick) < pdMS_TO_TICKS(RETRY_COOLDOWN_MS)) {
                    continue;
                }
                retryCooldownTick = 0;
                printf("[LIDAR_TEST] Cooldown over, retrying scan...\r\n");
            }
            printf("[LIDAR_TEST] Phase 1: sending scan command...\r\n");
            fflush(stdout);
            int start_ret = rplidar_start_scanning(drv);
            if (start_ret == 1) {
                printf("[LIDAR_TEST] Phase 2: scanning started!\r\n\r\n");
                fflush(stdout);
                scanStarted = true;
            } else {
                printf("[LIDAR_TEST] start_scanning FAILED (%d), cooldown\r\n",
                       start_ret);
                retryCooldownTick = now;
            }
            continue;
        }

        /* ── Phase 2: Drain point queue and print diagnostics ── */
        RplidarPoint_t pt;
        uint32_t pointsRead = 0;
        int lastAngle_x10 = -10;
        int minDist_mm = 9999;

        while (rplidar_get_point(drv, &pt)) {
            pointsRead++;
            lastAngle_x10 = (int)(pt.angle_deg * 10.0f);
            int d = (int)pt.distance_mm;
            if (d < minDist_mm && d > 0) {
                minDist_mm = d;
            }
        }

        /* Heartbeat every 1s (20 cycles) */
        if (cycleCount % 20 == 0) {
            int ang_int = lastAngle_x10 / 10;
            int ang_frac = lastAngle_x10 % 10;
            if (ang_frac < 0) ang_frac = -ang_frac;
            printf("[LIDAR_TEST] T=%lus | pts=%lu | ang=%d.%d | minD=%dmm | "
                   "cb=%lu ok=%lu fail=%lu err=%lu\r\n",
                   (unsigned long)(xTaskGetTickCount() / 1000),
                   (unsigned long)pointsRead,
                   ang_int, ang_frac,
                   minDist_mm,
                   (unsigned long)g_lidar_dma_cb_count,
                   (unsigned long)g_lidar_parse_ok_count,
                   (unsigned long)g_lidar_parse_fail_count,
                   (unsigned long)g_lidar_dma_err_count);
        }
    }
}

/* ── All other test functions commented out for LiDAR unit test ── */
void motor_test(void) { /* ... */ }
void encoder_test(void) { /* ... */ }
void mpu6500_test(void) { /* ... */ }
void oled_test(void) { /* ... */ }
void odometry_test(void) { /* ... */ }
#endif

/* USER CODE END FunctionPrototypes */

void StartTask1(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
    /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
    /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
    /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Task1 */
  Task1Handle = osThreadNew(StartTask1, NULL, &Task1_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
    /* Create RTOS communication primitives needed by Supervisor/Planning */
    g_supervisorReqQueue = xQueueCreate(8, sizeof(SupervisorRequest_t));
    g_systemEventFlags   = xEventGroupCreate();

    app_control_init();
    app_perception_init();
    app_supervisor_init();
    app_planning_init();
    app_ui_comm_init();
    /* USER CODE END RTOS_THREADS */

    /* USER CODE BEGIN RTOS_EVENTS */
    /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartTask1 */
/**
  * @brief  Function implementing the Task1 thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask1 */
void StartTask1(void *argument)
{
  /* USER CODE BEGIN StartTask1 */
  (void) argument;

  /* ══════════════════════════════════════════════════════════════════════
   * Test mode selector:
   *   Unit tests  → change #if 0 to #if 1, uncomment test_unit.h include
   *                  above, then uncomment ONE test call below.
   *   Maze tests  → keep #if 0 (default).
   * ══════════════════════════════════════════════════════════════════════ */
#if 0  /* Unit tests — also uncomment #include "test_unit.h" near line 36 */
  g_systemMode = SYS_MODE_READY;
  vTaskDelay(pdMS_TO_TICKS(3000));
//   test_ogm_build();         /* OGM建图验证 (需LiDAR，机器人静止) */
//   test_astar_plan();      /* A*寻路验证 (合成地图，无需LiDAR) */
  test_frontier_search(); /* Frontier搜索验证 (合成地图，无需LiDAR) */
#else  /* Auto GO_EXIT — pure autonomous, no test menu */
  /* ── 7x7 fixed maze: auto Start→Exit→Return mission ── */
  printf("[AUTO] 7x7 fixed maze | Start(0,0) -> Exit(2,2) -> Return\r\n");
  printf("[AUTO] Initializing...\r\n");

  g_systemMode = SYS_MODE_READY;

  /* Maze frame: start at lower-left corner, facing +Y (north) */
  app_control_set_pose(0.0f, 0.0f, M_PI * 0.5f);

  /* Wait for PerceptionTask + LiDAR (~3s) */
  vTaskDelay(pdMS_TO_TICKS(3000));

  /* Set exit and launch GO_EXIT mode */
  app_supervisor_set_exit(MAZE_EXIT_GX, MAZE_EXIT_GY);
  g_systemMode = SYS_MODE_GO_EXIT;
  app_planning_set_goal(MAZE_EXIT_GX, MAZE_EXIT_GY);

  printf("[AUTO] GO_EXIT mode active. E-STOP ready.\r\n");
#endif

  /* Idle loop — MCU reset to run another test */
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10000));
  }

  /* USER CODE END StartTask1 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

