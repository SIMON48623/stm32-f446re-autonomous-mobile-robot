/******************************************************************************
 *
 * All Rights Reserved.
 *
 * @file rplidar.c
 *
 * @author Yuzhang Wu
 *
 * @brief RPLIDAR C1 Protocol Implementation
 *        Parses raw UART data into structured laser scan points
 *
 * Reference: RPLIDAR C1 Protocol Specification
 * https://www.slamtec.com/en/Lidar/C1#Download-Section
 *
 * @version V1.0 2026-5-9
 *
 *****************************************************************************/

/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "app_ui.h"
#include "lidar.h"
#include "stm32f446xx.h"
#include "stm32f4xx_hal_dma.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"
/* USER CODE END Includes */

/* ==================== Private Macros ==================== */

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

/* ==================== Private Variables ==================== */

/** Global RPLIDAR driver instance (singleton pattern for simplicity) */
static RplidarDriver_t s_rplidar_driver;

/** Scan command frame for RPLIDAR C1 */
static const uint8_t s_scan_cmd[] = {
    0xA5, 0x20,///< Start scanning
};

/** Stop command frame */
static const uint8_t s_stop_cmd[] = {
    0xA5, 0x25 ///< Same for simplicity
};

/* Direct distance array — ISR writes directly, PerceptionTask reads */
volatile uint16_t g_lidar_direct_dist[LIDAR_DIST_BINS];
volatile bool g_lidar_direct_valid = false;

/* Debug counters for diagnosing DMA reception */
volatile uint32_t g_lidar_dma_cb_count   = 0;  /* DMA transfer-complete callback fires */
volatile uint32_t g_lidar_parse_ok_count = 0;  /* Frames parsed successfully */
volatile uint32_t g_lidar_parse_fail_count = 0; /* Frames rejected by validation */
volatile uint32_t g_lidar_dma_err_count  = 0;  /* HAL_UART_Receive_DMA restart failures */
volatile uint32_t g_lidar_sof_timeout_count = 0; /* SOF watchdog resets */
volatile uint32_t g_lidar_queue_overflow_count = 0; /* Queue-full drops (legacy, now unused) */

/** New-scan flag: set by ISR when angle wraps to <10° (start of new 360° rotation) */
volatile bool g_lidar_new_scan_flag = false;

void lidar_direct_dist_clear(void)
{
    for (uint32_t i = 0; i < LIDAR_DIST_BINS; i++) {
        g_lidar_direct_dist[i] = 0U;
    }
}


/* ==================== Public API Functions ==================== */

int rplidar_init(RplidarDriver_t *driver) {
  if (driver == NULL) {
    return -1;
  }

  /* Initialize driver structure */
  memset(driver, 0, sizeof(RplidarDriver_t));
  driver->state = RPLIDAR_STATE_IDLE;
  driver->initialized = false;
  driver->points_queue.r = 0;
  driver->points_queue.w = 0;
  driver->last_sof_tick_ms = 0;
  driver->sof_timeout_reset_count = 0;
  driver->queue_overflow_count = 0;
  /* Clear buffers */
  driver->initialized = true;

  return 0;
}


RplidarDriver_t* rplidar_get_default_driver(){
  if(s_rplidar_driver.initialized) {
    return &s_rplidar_driver;
  } else {
    rplidar_init(&s_rplidar_driver);
    return &s_rplidar_driver;
  }
}


int rplidar_stop_scanning(RplidarDriver_t *driver) {
  if (driver == NULL || !driver->initialized) {
    return -1;
  }

  __HAL_UART_DISABLE_IT(RPLIDAR_UART, UART_IT_IDLE);
  // todo : ADD response receive
  HAL_UART_AbortReceive(RPLIDAR_UART);

  HAL_StatusTypeDef status = HAL_UART_Transmit(
      RPLIDAR_UART, (uint8_t *)s_stop_cmd, sizeof(s_stop_cmd), 100);

  return (status == HAL_OK) ? 0 : -2;
}



bool rplidar_get_point(RplidarDriver_t *driver, RplidarPoint_t *ptn) {
  if (driver == NULL || ptn == NULL) {
    return false;
  }

  uint16_t w = s_rplidar_driver.points_queue.w;
  uint16_t r = s_rplidar_driver.points_queue.r;

  if(r == w) {
    // queue empty
    return false;
  }

  memcpy(ptn, (void*)&s_rplidar_driver.points_queue.points[r], sizeof(RplidarPoint_t));
  
  __asm__ volatile("" ::: "memory");
  
  s_rplidar_driver.points_queue.r = (r + 1) % 128;

  return true;
}  



static bool _rplidar_parse_frame(uint8_t *data) {

  if((data[0] & 0x1) == ((data[0] & 0x02) >> 1)) {
    return false;
  }

  if((data[1] & 0x1) == 0) {
    return false;
  }

  /** SOF detection: byte1 bit0 == 1 marks start of new 360° scan */
  s_rplidar_driver.last_sof_tick_ms = HAL_GetTick();

  float angl = (float)(((data[1] & 0xFE) >> 1) | (data[2] << 7)) / 64.f;
  float dist = (float)(data[3] | (data[4] << 8)) / 8.f;

  /** Scan-start detection: angle wraps to <10° → new rotation began */
  if (angl < 10.0f) {
      g_lidar_new_scan_flag = true;
  }

  /* ── Direct array update (ISR context, atomic uint16_t write on Cortex-M4) ── */
  {
      int bin = (int)angl;
      if (bin < 0) bin = 0;
      if (bin >= (int)LIDAR_DIST_BINS) bin = (int)LIDAR_DIST_BINS - 1;

      uint16_t d = (uint16_t)dist;
      if (d > 0U) {
          g_lidar_direct_dist[bin] = d;
      }
      g_lidar_direct_valid = true;
  }

  /* ── Legacy queue (disabled — direct array path is used instead) ── */
#if 0
  {
      uint16_t w = s_rplidar_driver.points_queue.w;
      uint16_t nw = (w + 1) % RPLIDAR_POINTS_QUEUE_LEN;
      uint16_t r = s_rplidar_driver.points_queue.r;

      if (nw == r) {
          /* Queue full — drop oldest to keep write pointer advancing */
          r = (r + 1) % RPLIDAR_POINTS_QUEUE_LEN;
          s_rplidar_driver.points_queue.r = r;
          g_lidar_queue_overflow_count++;
          s_rplidar_driver.queue_overflow_count++;
      }

      s_rplidar_driver.points_queue.points[w].quality = q;
      s_rplidar_driver.points_queue.points[w].angle_deg = angl;
      s_rplidar_driver.points_queue.points[w].distance_mm = dist;

      __asm__ volatile("" ::: "memory");

      s_rplidar_driver.points_queue.w = nw;
  }
#endif

  return true;
}







int rplidar_start_scanning(RplidarDriver_t *driver) {
  if (driver == NULL || !driver->initialized) {
    return -1;
  }

  /* ── Step 0: Stop any ongoing scan (LiDAR may still be streaming from before MCU reset) ── */
  if (RPLIDAR_UART->RxState != HAL_UART_STATE_READY) {
    HAL_UART_AbortReceive(RPLIDAR_UART);
  }
  HAL_UART_Transmit(RPLIDAR_UART, (uint8_t *)s_stop_cmd, sizeof(s_stop_cmd), 50);
  HAL_Delay(30);

  /* Drain residual data stream */
  __HAL_UART_CLEAR_OREFLAG(RPLIDAR_UART);
  __HAL_UART_CLEAR_FEFLAG(RPLIDAR_UART);
  __HAL_UART_CLEAR_NEFLAG(RPLIDAR_UART);
  __HAL_UART_CLEAR_PEFLAG(RPLIDAR_UART);
  for (int i = 0; i < 64; i++) {
    (void)RPLIDAR_UART->Instance->SR;
    (void)RPLIDAR_UART->Instance->DR;
  }

  /* ── Step 1: Send scan command {0xA5, 0x20} ── */
  HAL_StatusTypeDef status = HAL_UART_Transmit(
      RPLIDAR_UART, (uint8_t *)s_scan_cmd, sizeof(s_scan_cmd), 100);
  if (status != HAL_OK) {
    printf("[LIDAR_DBG] TX scan cmd FAILED: %d\r\n", status);
    return -2;
  }

  /* ── Step 2: Blocking receive for 7-byte response descriptor ── */
  memset(driver->init_desc_buf, 0, 7);
  HAL_StatusTypeDef rx_ret = HAL_UART_Receive(RPLIDAR_UART,
      driver->init_desc_buf, 7, 500);
  if (rx_ret != HAL_OK) {
    printf("[LIDAR_DBG] Descriptor rx FAILED: %d\r\n", rx_ret);
    driver->state = RPLIDAR_STATE_IDLE;
    return -3;
  }

  /* Validate descriptor header */
  if (driver->init_desc_buf[0] != 0xA5 || driver->init_desc_buf[1] != 0x5A) {
    printf("[LIDAR_DBG] BAD_DESC: %02X %02X %02X %02X %02X %02X %02X\r\n",
           driver->init_desc_buf[0], driver->init_desc_buf[1],
           driver->init_desc_buf[2], driver->init_desc_buf[3],
           driver->init_desc_buf[4], driver->init_desc_buf[5],
           driver->init_desc_buf[6]);
    driver->state = RPLIDAR_STATE_IDLE;
    return -4;
  }

  printf("[LIDAR_DBG] DESC_OK: %02X %02X %02X %02X %02X %02X %02X\r\n",
         driver->init_desc_buf[0], driver->init_desc_buf[1],
         driver->init_desc_buf[2], driver->init_desc_buf[3],
         driver->init_desc_buf[4], driver->init_desc_buf[5],
         driver->init_desc_buf[6]);

  /* ── Step 3: Start DMA for measurement data ── */
  __HAL_UART_CLEAR_OREFLAG(RPLIDAR_UART);
  __HAL_UART_CLEAR_FEFLAG(RPLIDAR_UART);

  if (HAL_UART_Receive_DMA(RPLIDAR_UART, driver->rx_buffer, 5) != HAL_OK) {
    printf("[LIDAR_DBG] DMA start FAILED\r\n");
    driver->state = RPLIDAR_STATE_IDLE;
    return -5;
  }

  driver->state = RPLIDAR_STATE_SCAN;
  return 1;
}

/**
 * @brief Non-blocking init poll — call from PerceptionTask each 50ms cycle
 *
 * Checks whether the 7-byte response descriptor has been fully received
 * (via UART IT).  Once received, validates it and starts 5-byte DMA.
 *
 * @return  0 = still in progress
 *          1 = init succeeded, scanning
 *         -1 = init failed (timeout or bad descriptor)
 */
int rplidar_init_poll(RplidarDriver_t *driver)
{
  if (driver == NULL) return -1;

  if (driver->state != RPLIDAR_STATE_INIT_WAIT_DESC) {
    return (driver->state == RPLIDAR_STATE_SCAN) ? 1 : 0;
  }

  /* Check for timeout: 500ms */
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  if (now >= driver->init_desc_start_tick) {
    elapsed = now - driver->init_desc_start_tick;
  } else {
    elapsed = 0xFFFFFFFF - driver->init_desc_start_tick + now + 1;
  }
  if (elapsed > 500) {
    printf("[LIDAR_DBG] TIMEOUT: elapsed=%lums, RxState=%d, idx=%d\r\n",
           (unsigned long)elapsed, RPLIDAR_UART->RxState, driver->init_desc_idx);
    HAL_UART_AbortReceive(RPLIDAR_UART);
    driver->state = RPLIDAR_STATE_IDLE;
    return -1;
  }

  /* Still receiving via IT */
  if (RPLIDAR_UART->RxState == HAL_UART_STATE_BUSY_RX) {
    /* Print raw UART status every 10th poll (~500ms) to diagnose HW */
    static uint32_t poll_cnt = 0;
    if (++poll_cnt % 3 == 0) {
      uint32_t sr  = RPLIDAR_UART->Instance->SR;
      uint32_t cr1 = RPLIDAR_UART->Instance->CR1;
      uint32_t cr3 = RPLIDAR_UART->Instance->CR3;
      printf("[LIDAR_DBG] poll#%lu SR=0x%04lX CR1=0x%04lX CR3=0x%04lX\r\n",
             (unsigned long)poll_cnt,
             (unsigned long)sr,
             (unsigned long)cr1,
             (unsigned long)cr3);
    }
    return 0;
  }

  /* ── Validate descriptor (expect A5 5A ...) ── */
  if (driver->init_desc_buf[0] != 0xA5 || driver->init_desc_buf[1] != 0x5A) {
    printf("[LIDAR_DBG] BAD_DESC: buf[0..1]=0x%02X 0x%02X (expected A5 5A), drain+retry\r\n",
           driver->init_desc_buf[0], driver->init_desc_buf[1]);
    /* Drain and retry once */
    for (int i = 0; i < 16; i++) {
      (void)RPLIDAR_UART->Instance->SR;
      (void)RPLIDAR_UART->Instance->DR;
    }
    driver->init_desc_idx = 0;
    driver->init_desc_start_tick = HAL_GetTick();
    if (HAL_UART_Receive_IT(RPLIDAR_UART, driver->init_desc_buf, 7) != HAL_OK) {
      printf("[LIDAR_DBG] Retry IT rx start FAILED\r\n");
      driver->state = RPLIDAR_STATE_IDLE;
      return -1;
    }
    printf("[LIDAR_DBG] Retry IT rx started OK\r\n");
    return 0; /* Retry in progress */
  }

  /* Descriptor OK — print full 7 bytes for confirmation */
  printf("[LIDAR_DBG] DESC_OK: %02X %02X %02X %02X %02X %02X %02X\r\n",
         driver->init_desc_buf[0], driver->init_desc_buf[1], driver->init_desc_buf[2],
         driver->init_desc_buf[3], driver->init_desc_buf[4], driver->init_desc_buf[5],
         driver->init_desc_buf[6]);

  /* ── Start DMA for measurement data ── */
  __HAL_UART_CLEAR_OREFLAG(RPLIDAR_UART);
  __HAL_UART_CLEAR_FEFLAG(RPLIDAR_UART);

  if (HAL_UART_Receive_DMA(RPLIDAR_UART, driver->rx_buffer, 5) != HAL_OK) {
    printf("[LIDAR_DBG] DMA start FAILED\r\n");
    driver->state = RPLIDAR_STATE_IDLE;
    return -1;
  }
  printf("[LIDAR_DBG] DMA started OK, entering SCAN state\r\n");

  driver->state = RPLIDAR_STATE_SCAN;
  return 1;
}



/**
 * @brief SOF frame sync watchdog — call from PerceptionTask at 50ms period
 *
 * If no start-of-frame (byte1 bit0==1) is detected within LIDAR_SOF_TIMEOUT_MS,
 * the parser may be stuck mid-frame (half-frame lockup).  Reset:
 *   - Flush UART error flags
 *   - Restart DMA reception
 *   - Increment timeout counter for diagnostics
 *
 * This is benign: the next valid 5-byte sample will re-sync naturally
 * because RPLIDAR C1 sends ~90 samples per rotation at 5.5Hz = ~500 samples/s.
 */
void lidar_check_frame_timeout(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed;

    if (s_rplidar_driver.last_sof_tick_ms == 0) {
        /* No frame received yet — skip (may still be in scan startup) */
        return;
    }

    if (now >= s_rplidar_driver.last_sof_tick_ms) {
        elapsed = now - s_rplidar_driver.last_sof_tick_ms;
    } else {
        /* Tick wraparound (~49.7 days) — treat as timeout for safety */
        elapsed = LIDAR_SOF_TIMEOUT_MS + 1;
    }

    if (elapsed > LIDAR_SOF_TIMEOUT_MS) {
        g_lidar_sof_timeout_count++;
        s_rplidar_driver.sof_timeout_reset_count++;

        /* Flush error flags and restart DMA cleanly */
        __HAL_UART_CLEAR_OREFLAG(RPLIDAR_UART);
        __HAL_UART_CLEAR_FEFLAG(RPLIDAR_UART);
        __HAL_UART_CLEAR_NEFLAG(RPLIDAR_UART);
        __HAL_UART_CLEAR_PEFLAG(RPLIDAR_UART);

        /* Restart DMA if not already running */
        if (RPLIDAR_UART->RxState != HAL_UART_STATE_BUSY_RX) {
            HAL_UART_Receive_DMA(RPLIDAR_UART, s_rplidar_driver.rx_buffer, 5);
        }

        /* Reset timestamp so we don't spam resets */
        s_rplidar_driver.last_sof_tick_ms = now;
    }
}

/**
 * @brief USART3 receive complete callback (DMA Circular mode)
 *
 * In SCAN state: 5-byte DMA sample received. Parse frame, DMA auto-restarts.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart == &huart1) || (huart == &huart2)) {
    app_ui_uart_rx_callback(huart);
    return;
  }

  if (huart != &huart3) {
    return;
  }

  g_lidar_dma_cb_count++;

  if (s_rplidar_driver.state != RPLIDAR_STATE_SCAN) {
    return;
  }

  /* 5-byte DMA measurement sample.
     Circular DMA auto-restarts — no manual HAL_UART_Receive_DMA() needed. */
  if (_rplidar_parse_frame(s_rplidar_driver.rx_buffer)) {
    g_lidar_parse_ok_count++;
  } else {
    g_lidar_parse_fail_count++;
  }
}

/**
 * @brief UART error callback — called when UART error aborts DMA reception.
 *        At 460800 baud, even a single Frame Error or Overrun Error causes
 *        HAL_UART_IRQHandler to call UART_EndRxTransfer, killing DMA silently.
 *        This callback detects the error and restarts DMA reception.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart3) {
    return;
  }

  g_lidar_dma_err_count++;

  /* Clear all error flags */
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);

  if (s_rplidar_driver.state != RPLIDAR_STATE_SCAN) {
    return;
  }

  /* Only restart DMA if HAL actually terminated the transfer (RxState == READY).
     In Circular mode, if DMA is still running, no restart needed. */
  if (huart->RxState == HAL_UART_STATE_READY) {
    HAL_UART_Receive_DMA(huart, s_rplidar_driver.rx_buffer, 5);
  }
}

