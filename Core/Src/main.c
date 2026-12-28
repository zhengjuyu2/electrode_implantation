/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_main.h"
#include "app_config.h"
#include "bsp_board.h"
#include "bsp_imu.h"
#include "bsp_motor.h"
#include "bsp_servo.h"
#include "bsp_ads1220.h"
#include "app_median3.h"
#include <stdio.h>
#include <math.h>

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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if APP_SERVO_TEST_ENABLE
typedef enum {
  SERVO_TEST_WAIT = 0,
  SERVO_TEST_PROBE,
  SERVO_TEST_READY,
  SERVO_TEST_FORWARD,
  SERVO_TEST_REVERSE,
  SERVO_TEST_FAULT
} servo_test_phase_t;

static servo_test_phase_t s_servo_test_phase = SERVO_TEST_FAULT;
static uint8_t s_servo_test_pending;
static uint8_t s_servo_test_reached;
static uint32_t s_servo_test_started_ms;
static uint32_t s_servo_test_last_request_ms;
static uint32_t s_servo_test_wait_started_ms;
static uint32_t s_servo_test_probe_attempts;

static void servo_test_fail(int rc, int device_error)
{
  bsp_servo_diagnostics_t diagnostic;
  int diagnostic_rc = bsp_servo_get_diagnostics(&diagnostic);
  uint8_t index;

  s_servo_test_phase = SERVO_TEST_FAULT;
  s_servo_test_pending = 0u;
  (void)bsp_servo_stop();
  if (device_error < 0) {
    printf("Servo test FAILED: rc=%d device_error=unknown; STOP requested, reset to retry\r\n",
           rc);
  } else {
    printf("Servo test FAILED: rc=%d device_error=%u (0x%02X); STOP requested, reset to retry\r\n",
           rc, (unsigned int)device_error, (unsigned int)device_error);
  }
  if (diagnostic_rc != BSP_OK) {
    return;
  }
  printf("Servo diag: tx_started=%lu tx_done=%lu rx_bytes=%lu rx_active=%u UART_error=0x%08lX\r\n",
         (unsigned long)diagnostic.tx_started, (unsigned long)diagnostic.tx_completed,
         (unsigned long)diagnostic.rx_bytes, (unsigned int)diagnostic.uart_rx_active,
         (unsigned long)diagnostic.uart_error_flags);
  printf("Servo diag: valid_frames=%lu matched=%lu checksum_errors=%lu parser_timeouts=%lu\r\n",
         (unsigned long)diagnostic.valid_frames, (unsigned long)diagnostic.matched_frames,
         (unsigned long)diagnostic.checksum_errors, (unsigned long)diagnostic.parser_timeouts);
  printf("Servo TX:");
  for (index = 0u; index < diagnostic.tx_len; index++) {
    printf(" %02X", (unsigned int)diagnostic.tx[index]);
  }
  printf("\r\nServo RX (first %u bytes):", (unsigned int)diagnostic.rx_len);
  for (index = 0u; index < diagnostic.rx_len; index++) {
    printf(" %02X", (unsigned int)diagnostic.rx[index]);
  }
  printf("\r\n");
}

static void servo_test_probe_retry(int rc)
{
  if ((rc == BSP_ETIMEOUT || rc == BSP_EBUS) &&
      s_servo_test_probe_attempts < APP_SERVO_TEST_PROBE_ATTEMPTS) {
    s_servo_test_wait_started_ms = bsp_millis();
    printf("Servo startup probe %lu/%lu failed: rc=%d; retry in %lu ms\r\n",
           (unsigned long)s_servo_test_probe_attempts,
           (unsigned long)APP_SERVO_TEST_PROBE_ATTEMPTS, rc,
           (unsigned long)APP_SERVO_TEST_RETRY_MS);
    return;
  }
  servo_test_fail(rc, -1);
}

static void servo_test_move(servo_test_phase_t phase)
{
  uint16_t target = phase == SERVO_TEST_FORWARD ? APP_SERVO_TEST_FORWARD_POS :
                                                APP_SERVO_TEST_REVERSE_POS;
  int rc = bsp_servo_extend(APP_SERVO_TEST_SPEED, target, APP_SERVO_TIMEOUT_MS);

  if (rc == BSP_EBUSY) {
    return;
  }
  if (rc != BSP_OK) {
    servo_test_fail(rc, -1);
    return;
  }
  s_servo_test_phase = phase;
  s_servo_test_pending = 1u;
  s_servo_test_reached = 0u;
  s_servo_test_started_ms = bsp_millis();
  s_servo_test_last_request_ms = s_servo_test_started_ms;
  printf("Servo test: %s target=%u speed=%u travel_timeout=%lu ms\r\n",
         phase == SERVO_TEST_FORWARD ? "FORWARD" : "REVERSE",
         (unsigned int)target, (unsigned int)APP_SERVO_TEST_SPEED,
         (unsigned long)APP_SERVO_TEST_TRAVEL_TIMEOUT_MS);
}

static void servo_test_init(void)
{
  int rc = bsp_servo_init();

  s_servo_test_phase = SERVO_TEST_FAULT;
  s_servo_test_pending = 0u;
  s_servo_test_probe_attempts = 0u;
  s_servo_test_reached = 0u;
  if (rc != BSP_OK) {
    printf("Servo test init FAILED: rc=%d; reset to retry\r\n", rc);
    return;
  }

  printf("\r\nServo test: USART3 PB10/TX PB11/RX, 921600 8N1, ID=1\r\n");
  printf("Full-stroke test: %u <-> %u; reverse only after actual position reaches target\r\n",
         (unsigned int)APP_SERVO_TEST_REVERSE_POS,
         (unsigned int)APP_SERVO_TEST_FORWARD_POS);
  printf("Status poll=%lu ms, speed=%u steps/s, travel timeout=%lu ms\r\n",
         (unsigned long)APP_SERVO_TEST_POLL_MS, (unsigned int)APP_SERVO_TEST_SPEED,
         (unsigned long)APP_SERVO_TEST_TRAVEL_TIMEOUT_MS);
  printf("Startup wait=%lu ms, status probe attempts=%lu, retry interval=%lu ms\r\n",
         (unsigned long)APP_SERVO_TEST_STARTUP_MS,
         (unsigned long)APP_SERVO_TEST_PROBE_ATTEMPTS,
         (unsigned long)APP_SERVO_TEST_RETRY_MS);
  s_servo_test_phase = SERVO_TEST_WAIT;
  s_servo_test_wait_started_ms = bsp_millis();
}

static void servo_test_step(void)
{
  bsp_servo_status_t status;
  uint32_t now;
  uint16_t target;
  int rc;

  bsp_servo_step();
  if (s_servo_test_phase == SERVO_TEST_FAULT) {
    return;
  }
  now = bsp_millis();
  if (s_servo_test_phase == SERVO_TEST_WAIT) {
    if ((uint32_t)(now - s_servo_test_wait_started_ms) < APP_SERVO_TEST_STARTUP_MS) {
      return;
    }
    s_servo_test_phase = SERVO_TEST_PROBE;
  }
  if (s_servo_test_phase == SERVO_TEST_PROBE && s_servo_test_pending == 0u) {
    if (s_servo_test_probe_attempts != 0u &&
        (uint32_t)(now - s_servo_test_wait_started_ms) < APP_SERVO_TEST_RETRY_MS) {
      return;
    }
    rc = bsp_servo_read_status(APP_SERVO_TIMEOUT_MS);
    if (rc == BSP_EBUSY) {
      return;
    }
    s_servo_test_probe_attempts++;
    if (rc != BSP_OK) {
      servo_test_probe_retry(rc);
      return;
    }
    s_servo_test_pending = 1u;
    printf("Servo startup probe %lu/%lu\r\n",
           (unsigned long)s_servo_test_probe_attempts,
           (unsigned long)APP_SERVO_TEST_PROBE_ATTEMPTS);
    return;
  }
  if ((s_servo_test_phase == SERVO_TEST_FORWARD ||
       s_servo_test_phase == SERVO_TEST_REVERSE) &&
      (uint32_t)(now - s_servo_test_started_ms) >= APP_SERVO_TEST_TRAVEL_TIMEOUT_MS) {
    printf("Servo travel timeout: target=%u not reached within %lu ms\r\n",
           (unsigned int)(s_servo_test_phase == SERVO_TEST_FORWARD ?
                          APP_SERVO_TEST_FORWARD_POS : APP_SERVO_TEST_REVERSE_POS),
           (unsigned long)APP_SERVO_TEST_TRAVEL_TIMEOUT_MS);
    servo_test_fail(BSP_ETIMEOUT, -1);
    return;
  }
  if (s_servo_test_pending != 0u) {
    rc = bsp_servo_result(&status);
    if (rc == BSP_EBUSY) {
      return;
    }
    s_servo_test_pending = 0u;
    if (rc != BSP_OK) {
      if (s_servo_test_phase == SERVO_TEST_PROBE) {
        servo_test_probe_retry(rc);
      } else {
        servo_test_fail(rc, -1);
      }
      return;
    }
    if (status.err != 0u) {
      servo_test_fail(BSP_ENODEV, status.err);
      return;
    }
    printf("Servo reply: target=%d actual=%d current=%u error=%u\r\n",
           (int)status.target_pos, (int)status.actual_pos,
           (unsigned int)status.current, (unsigned int)status.err);
    if (s_servo_test_phase == SERVO_TEST_PROBE) {
      s_servo_test_phase = SERVO_TEST_READY;
    } else {
      target = s_servo_test_phase == SERVO_TEST_FORWARD ? APP_SERVO_TEST_FORWARD_POS :
                                                        APP_SERVO_TEST_REVERSE_POS;
      if (status.target_pos == (int16_t)target && status.actual_pos == (int16_t)target) {
        s_servo_test_reached = 1u;
        printf("Servo reached: actual=%d; reversing\r\n", (int)status.actual_pos);
      }
    }
  }
  if (s_servo_test_phase == SERVO_TEST_READY) {
    servo_test_move(SERVO_TEST_FORWARD);
    return;
  }
  now = bsp_millis();
  if (s_servo_test_reached != 0u) {
    servo_test_move(s_servo_test_phase == SERVO_TEST_FORWARD ?
                    SERVO_TEST_REVERSE : SERVO_TEST_FORWARD);
    return;
  }
  if ((uint32_t)(now - s_servo_test_last_request_ms) >= APP_SERVO_TEST_POLL_MS) {
    rc = bsp_servo_read_status(APP_SERVO_TIMEOUT_MS);
    if (rc == BSP_EBUSY) {
      return;
    }
    if (rc != BSP_OK) {
      servo_test_fail(rc, -1);
      return;
    }
    s_servo_test_pending = 1u;
    s_servo_test_last_request_ms = now;
  }
}
#endif

#if APP_ADS1220_TEST_ENABLE
static int s_ads_test_init_rc = BSP_ENODEV;
static uint32_t s_ads_test_last_sample_ms;
static uint8_t s_ads_test_pending;
static uint32_t s_ads_test_wait_started_ms;
static uint32_t s_ads_test_last_print_ms;
static uint32_t s_ads_test_warmup;
static uint32_t s_ads_test_tare_count;
static int64_t s_ads_test_tare_sum;
static int32_t s_ads_test_zero;
static app_median3_t s_ads_test_median;

static int32_t ads_test_input_nv(int32_t raw)
{
  return (int32_t)((int64_t)raw * APP_ADS1220_TEST_VREF_UV * 1000 /
                   ((int64_t)APP_ADS1220_TEST_GAIN * 8388608));
}

static void ads_test_init(void)
{
  const uint8_t config[4] = { 0x6Eu, 0xA4u, 0x00u, 0x00u };
  uint8_t registers[4];
  int read_rc;

  printf("\r\nADS1220 force test: SPI1 Mode1, CS=PA4, DRDY=PC13\r\n");
  printf("AIN1(S+)/AIN0(S-), excitation=5V, gain=128, internal VREF=2048000uV, 600SPS\r\n");
  printf("Input range: +/-16000uV; keep sensor UNLOADED during warmup/tare\r\n");
  s_ads_test_init_rc = bsp_ads1220_init_config(config);
  read_rc = bsp_ads1220_read_registers(registers);
  if (read_rc == BSP_OK) {
    printf("ADS1220 REG0..3=%02X,%02X,%02X,%02X expected=6E,A4,00,00\r\n",
           (unsigned int)registers[0], (unsigned int)registers[1],
           (unsigned int)registers[2], (unsigned int)registers[3]);
  } else {
    printf("ADS1220 register read failed: rc=%d\r\n", read_rc);
    s_ads_test_init_rc = read_rc;
  }
  if (s_ads_test_init_rc == BSP_OK) {
    s_ads_test_init_rc = bsp_ads1220_start();
  }
  if (s_ads_test_init_rc != BSP_OK) {
    printf("ADS1220 init/start FAILED: rc=%d; check power/SPI, then reset\r\n",
           s_ads_test_init_rc);
    return;
  }

  s_ads_test_warmup = APP_ADS1220_TEST_WARMUP;
  s_ads_test_tare_count = 0u;
  s_ads_test_tare_sum = 0;
  s_ads_test_zero = 0;
  s_ads_test_pending = 0u;
  app_median3_reset(&s_ads_test_median);
  s_ads_test_last_sample_ms = bsp_millis();
  s_ads_test_last_print_ms = s_ads_test_last_sample_ms;
  printf("ADS1220 START OK: discard %lu, tare %lu samples, then apply load\r\n",
         (unsigned long)APP_ADS1220_TEST_WARMUP,
         (unsigned long)APP_ADS1220_TEST_TARE_SAMPLES);
}

static void ads_test_step(void)
{
  uint32_t now;
  int32_t raw;
  int32_t filtered;
  int32_t delta;
  int rc;

  now = bsp_millis();
  if (s_ads_test_init_rc != BSP_OK) {
    return;
  }
  if (s_ads_test_pending == 0u) {
    if ((uint32_t)(now - s_ads_test_last_sample_ms) < APP_ADS1220_TEST_SAMPLE_MS) {
      return;
    }
    s_ads_test_pending = 1u;
    s_ads_test_wait_started_ms = now;
  }
  rc = bsp_ads1220_wait_drdy(0u);
  if (rc != BSP_OK &&
      (uint32_t)(now - s_ads_test_wait_started_ms) < APP_ADS1220_TEST_TIMEOUT_MS) {
    return;
  }
  s_ads_test_pending = 0u;
  s_ads_test_last_sample_ms = now;
  if (rc == BSP_OK) {
    rc = bsp_ads1220_read_raw(&raw, 0u);
  }
  now = bsp_millis();
  if (rc != BSP_OK || raw == 8388607 || raw == -8388608) {
    app_median3_reset(&s_ads_test_median);
    if (s_ads_test_tare_count < APP_ADS1220_TEST_TARE_SAMPLES) {
      s_ads_test_tare_count = 0u;
      s_ads_test_tare_sum = 0;
    }
    if ((uint32_t)(now - s_ads_test_last_print_ms) >= APP_ADS1220_TEST_PRINT_MS) {
      s_ads_test_last_print_ms = now;
      if (rc != BSP_OK) {
        printf("ADS1220 read FAILED: rc=%d DRDY=%u SPI_error=0x%08lX\r\n",
               rc, (unsigned int)HAL_GPIO_ReadPin(ADS_DRDY_GPIO_Port, ADS_DRDY_Pin),
               (unsigned long)HAL_SPI_GetError(&hspi1));
      } else {
        printf("ADS1220 SATURATED: raw=%ld; check input range/common-mode/wiring\r\n",
               (long)raw);
      }
    }
    return;
  }

  if (s_ads_test_warmup > 0u) {
    s_ads_test_warmup--;
    return;
  }
  if (!app_median3_push(&s_ads_test_median, raw, &filtered)) {
    return;
  }
  if (s_ads_test_tare_count < APP_ADS1220_TEST_TARE_SAMPLES) {
    s_ads_test_tare_sum += filtered;
    s_ads_test_tare_count++;
    if (s_ads_test_tare_count == APP_ADS1220_TEST_TARE_SAMPLES) {
      s_ads_test_zero = (int32_t)(s_ads_test_tare_sum / APP_ADS1220_TEST_TARE_SAMPLES);
      printf("ADS1220 TARE OK: zero=%ld; apply load now (reset unloaded to tare again)\r\n",
             (long)s_ads_test_zero);
    }
    return;
  }

  if ((uint32_t)(now - s_ads_test_last_print_ms) < APP_ADS1220_TEST_PRINT_MS) {
    return;
  }
  s_ads_test_last_print_ms = now;
  delta = filtered - s_ads_test_zero;
  printf("%lu ms raw=%ld filtered=%ld zero=%ld delta=%ld vin[nV]=%ld delta[nV]=%ld\r\n",
         (unsigned long)now, (long)raw, (long)filtered, (long)s_ads_test_zero,
         (long)delta, (long)ads_test_input_nv(raw), (long)ads_test_input_nv(delta));
}
#endif

#if APP_MOTOR_TEST_ENABLE
static bsp_motor_out_t s_motor_test_output;
static uint32_t s_motor_test_started_ms;

static void motor_test_init(void)
{
  printf("\r\nMotor test: FORWARD %lu ms, REVERSE %lu ms, repeat\r\n",
         (unsigned long)APP_MOTOR_TEST_RUN_MS,
         (unsigned long)APP_MOTOR_TEST_RUN_MS);
  bsp_motor_sleep(1);
  s_motor_test_output = BSP_MOTOR_FORWARD;
  bsp_motor_set_output(s_motor_test_output);
  s_motor_test_started_ms = bsp_millis();
}

static void motor_test_step(void)
{
  if (s_motor_test_output == BSP_MOTOR_COAST ||
      (uint32_t)(bsp_millis() - s_motor_test_started_ms) < APP_MOTOR_TEST_RUN_MS) {
    return;
  }

  bsp_motor_set_output(BSP_MOTOR_COAST);
  if (s_motor_test_output == BSP_MOTOR_FORWARD) {
    s_motor_test_output = BSP_MOTOR_REVERSE;
  } else {
    s_motor_test_output = BSP_MOTOR_FORWARD;
  }
  bsp_motor_set_output(s_motor_test_output);
  s_motor_test_started_ms = bsp_millis();
  printf("Motor test: %s\r\n",
         s_motor_test_output == BSP_MOTOR_FORWARD ? "FORWARD" : "REVERSE");
}
#endif
#if APP_MAG_PRINT_TEST_ENABLE
static int s_mag_test_init_rc = BSP_ENODEV;
static uint32_t s_mag_test_last_ms;

static void mag_print_diagnostics(const char *stage, uint8_t expected_cfg_b)
{
  bsp_imu_mag_diagnostics_t diagnostic;
  int rc = bsp_imu_mag_diagnostics(&diagnostic);

  if (rc != BSP_OK) {
    printf("LIS2MDL diag %s failed: rc=%d\r\n", stage, rc);
    return;
  }
  printf("LIS2MDL diag %s: ID=%02X CFG[A,B,C]=%02X,%02X,%02X expected=8C,%02X,10 STATUS=%02X\r\n",
         stage, (unsigned int)diagnostic.who_am_i,
         (unsigned int)diagnostic.cfg[0], (unsigned int)diagnostic.cfg[1],
         (unsigned int)diagnostic.cfg[2], (unsigned int)expected_cfg_b,
         (unsigned int)diagnostic.status);
  printf("LIS2MDL CFG single=%02X,%02X,%02X offset[LSB]=%d,%d,%d\r\n",
         (unsigned int)diagnostic.cfg_single[0], (unsigned int)diagnostic.cfg_single[1],
         (unsigned int)diagnostic.cfg_single[2], (int)diagnostic.offset[0],
         (int)diagnostic.offset[1], (int)diagnostic.offset[2]);
  printf("LIS2MDL raw burst=%d,%d,%d single=%d,%d,%d (adjacent reads)\r\n",
         (int)diagnostic.raw_burst[0], (int)diagnostic.raw_burst[1],
         (int)diagnostic.raw_burst[2], (int)diagnostic.raw_single[0],
         (int)diagnostic.raw_single[1], (int)diagnostic.raw_single[2]);
  if (diagnostic.cfg[0] != 0x8Cu || diagnostic.cfg[1] != expected_cfg_b ||
      diagnostic.cfg[2] != 0x10u ||
      diagnostic.cfg_single[0] != diagnostic.cfg[0] ||
      diagnostic.cfg_single[1] != diagnostic.cfg[1] ||
      diagnostic.cfg_single[2] != diagnostic.cfg[2]) {
    printf("LIS2MDL CONFIG MISMATCH: inspect configuration and register reads\r\n");
  }
}

#if APP_MAG_COMPARE_ENABLE
static uint8_t s_mag_compare_offset_canc;
static uint8_t s_mag_compare_move_prompted;
static uint8_t s_mag_compare_settling;
static uint32_t s_mag_compare_settle_started_ms;
static uint32_t s_mag_compare_started_ms;
static uint32_t s_mag_compare_samples;
static float s_mag_compare_norm_min;
static float s_mag_compare_norm_max;
static float s_mag_compare_norm_sum;

static void mag_compare_begin_mode(uint8_t enabled)
{
  int rc = bsp_imu_mag_set_offset_cancellation(enabled);

  if (rc != BSP_OK) {
    s_mag_test_init_rc = rc;
    printf("LIS2MDL compare mode switch failed: offset_canc=%u rc=%d\r\n",
           (unsigned int)enabled, rc);
    return;
  }
  s_mag_compare_offset_canc = enabled;
  s_mag_compare_settling = 1u;
  s_mag_compare_settle_started_ms = bsp_millis();
}

static void mag_compare_start_sampling(void)
{
  uint8_t enabled = s_mag_compare_offset_canc;

  s_mag_compare_settling = 0u;
  s_mag_compare_move_prompted = 0;
  s_mag_compare_samples = 0;
  s_mag_compare_norm_sum = 0.0f;
  mag_print_diagnostics(enabled ? "compare-B02" : "compare-B00", enabled ? 0x02u : 0x00u);
  printf("LIS2MDL MODE B%02X START: offset_canc=%s, self-test=OFF\r\n",
         enabled ? 0x02u : 0x00u, enabled ? "ON" : "OFF");
  printf("Keep STILL for %lu ms; then ROTATE for %lu ms; mode switches automatically\r\n",
         (unsigned long)APP_MAG_COMPARE_STILL_MS,
         (unsigned long)(APP_MAG_COMPARE_PHASE_MS - APP_MAG_COMPARE_STILL_MS));
  s_mag_compare_started_ms = bsp_millis();
  s_mag_test_last_ms = s_mag_compare_started_ms;
}

static void mag_compare_record(float norm_ut)
{
  if (s_mag_compare_samples == 0u || norm_ut < s_mag_compare_norm_min) {
    s_mag_compare_norm_min = norm_ut;
  }
  if (s_mag_compare_samples == 0u || norm_ut > s_mag_compare_norm_max) {
    s_mag_compare_norm_max = norm_ut;
  }
  s_mag_compare_norm_sum += norm_ut;
  s_mag_compare_samples++;
}

static uint8_t mag_compare_step(uint32_t now)
{
  uint32_t elapsed_ms;

  if (s_mag_compare_settling != 0u) {
    float discarded[3];
    int rc;

    if ((uint32_t)(now - s_mag_compare_settle_started_ms) < APP_MAG_COMPARE_SETTLE_MS) {
      return 1u;
    }
    rc = bsp_imu_read_mag(discarded);
    if (rc != BSP_OK) {
      s_mag_test_init_rc = rc;
      printf("LIS2MDL compare settling failed: rc=%d\r\n", rc);
      return 1u;
    }
    mag_compare_start_sampling();
    return 1u;
  }
  elapsed_ms = (uint32_t)(now - s_mag_compare_started_ms);

  if (elapsed_ms >= APP_MAG_COMPARE_PHASE_MS) {
    if (s_mag_compare_samples != 0u) {
      printf("LIS2MDL MODE B%02X SUMMARY: count=%lu norm[nT] min=%lu max=%lu mean=%lu\r\n",
             s_mag_compare_offset_canc ? 0x02u : 0x00u,
             (unsigned long)s_mag_compare_samples,
             (unsigned long)(s_mag_compare_norm_min * 1000.0f),
             (unsigned long)(s_mag_compare_norm_max * 1000.0f),
             (unsigned long)(s_mag_compare_norm_sum / (float)s_mag_compare_samples * 1000.0f));
    } else {
      printf("LIS2MDL MODE B%02X SUMMARY: no valid samples\r\n",
             s_mag_compare_offset_canc ? 0x02u : 0x00u);
    }
    mag_compare_begin_mode((uint8_t)!s_mag_compare_offset_canc);
    return 1u;
  }
  if (!s_mag_compare_move_prompted && elapsed_ms >= APP_MAG_COMPARE_STILL_MS) {
    s_mag_compare_move_prompted = 1;
    printf("LIS2MDL MODE B%02X: ROTATE board slowly now\r\n",
           s_mag_compare_offset_canc ? 0x02u : 0x00u);
  }
  return 0u;
}
#endif

#if APP_MAG_SELF_TEST_ENABLE
static void mag_print_self_test(void)
{
  bsp_imu_mag_self_test_t result;
  int32_t baseline_nt[3];
  int32_t stimulated_nt[3];
  int32_t delta_nt[3];
  int rc;

  printf("LIS2MDL self-test: keep board still, collecting 50+50 samples\r\n");
  rc = bsp_imu_mag_self_test(&result);
  if (rc != BSP_OK) {
    printf("LIS2MDL self-test ERROR: rc=%d restore_rc=%d\r\n", rc, result.restore_rc);
  } else {
    for (uint8_t axis = 0; axis < 3u; axis++) {
      baseline_nt[axis] = (int32_t)(result.baseline_ut[axis] * 1000.0f);
      stimulated_nt[axis] = (int32_t)(result.stimulated_ut[axis] * 1000.0f);
      delta_nt[axis] = (int32_t)(result.delta_ut[axis] * 1000.0f);
    }
    printf("LIS2MDL self-test OFF[nT]=%ld,%ld,%ld ON[nT]=%ld,%ld,%ld\r\n",
           (long)baseline_nt[0], (long)baseline_nt[1], (long)baseline_nt[2],
           (long)stimulated_nt[0], (long)stimulated_nt[1], (long)stimulated_nt[2]);
    printf("LIS2MDL self-test %s: delta[nT]=%ld,%ld,%ld each axis limit=1500..50000 restore_rc=%d\r\n",
           result.passed ? "PASS" : "FAIL", (long)delta_nt[0],
           (long)delta_nt[1], (long)delta_nt[2], result.restore_rc);
  }
  if (result.restore_rc != BSP_OK) {
    s_mag_test_init_rc = result.restore_rc;
  }
}
#endif

static void mag_print_test_init(void)
{
  printf("\r\nLIS2MDL print test: I2C1, address=0x1E\r\n");
  s_mag_test_init_rc = bsp_imu_mag_init();
  s_mag_test_last_ms = bsp_millis();
  bsp_delay_ms(30u);
  mag_print_diagnostics("init", 0x02u);
  if (s_mag_test_init_rc != BSP_OK) {
    printf("LIS2MDL init failed: rc=%d\r\n", s_mag_test_init_rc);
    return;
  }
  printf("LIS2MDL init OK: WHO_AM_I=0x40, ODR=100Hz, continuous mode\r\n");
#if APP_MAG_SELF_TEST_ENABLE
  mag_print_self_test();
  mag_print_diagnostics("after-self-test", 0x02u);
#endif
  s_mag_test_last_ms = bsp_millis();
#if APP_MAG_COMPARE_ENABLE
  if (s_mag_test_init_rc == BSP_OK) {
    mag_compare_begin_mode(0u);
  }
#endif
  printf("Output: mag[nT] XYZ and raw[LSB] XYZ; 1000nT=1uT, 1LSB=150nT\r\n");
}

static void mag_print_test_step(void)
{
  uint32_t now = bsp_millis();
  bsp_imu_magnetic_t sample;
  int32_t magnetic_nt[3];
  float norm_ut;
  const char *mode = "B02";
  const char *phase = "normal";
  int rc;

  if (s_mag_test_init_rc != BSP_OK) {
    return;
  }
#if APP_MAG_COMPARE_ENABLE
  if (mag_compare_step(now) != 0u) {
    return;
  }
  mode = s_mag_compare_offset_canc ? "B02" : "B00";
  phase = s_mag_compare_move_prompted ? "rotate" : "still";
#endif
  if ((uint32_t)(now - s_mag_test_last_ms) < APP_MAG_PRINT_PERIOD_MS) {
    return;
  }
  s_mag_test_last_ms = now;
  rc = bsp_imu_read_magnetic(&sample);
  if (rc == BSP_EBUSY) {
    printf("LIS2MDL: waiting for magnetic data\r\n");
    return;
  }
  if (rc != BSP_OK) {
    printf("LIS2MDL read failed: rc=%d\r\n", rc);
    return;
  }
  for (uint8_t axis = 0; axis < 3u; axis++) {
    magnetic_nt[axis] = (int32_t)(sample.mag_ut[axis] * 1000.0f);
  }
  norm_ut = sqrtf(sample.mag_ut[0] * sample.mag_ut[0] +
                  sample.mag_ut[1] * sample.mag_ut[1] +
                  sample.mag_ut[2] * sample.mag_ut[2]);
#if APP_MAG_COMPARE_ENABLE
  mag_compare_record(norm_ut);
#endif
  printf("%lu ms mag[nT]=%ld,%ld,%ld raw[LSB]=%d,%d,%d mode=%s phase=%s norm[nT]=%lu\r\n",
         (unsigned long)sample.timestamp_ms,
         (long)magnetic_nt[0], (long)magnetic_nt[1], (long)magnetic_nt[2],
         (int)sample.raw[0], (int)sample.raw[1], (int)sample.raw[2],
         mode, phase, (unsigned long)(norm_ut * 1000.0f));
}
#endif

#if APP_IMU_PRINT_TEST_ENABLE
static int s_imu_test_init_rc = BSP_ENODEV;
static uint32_t s_imu_test_last_ms;

static void imu_print_test_init(void)
{
  printf("\r\nLSM6DSO print test: I2C1, probing 0x6A/0x6B\r\n");
  s_imu_test_init_rc = bsp_imu_init();
  s_imu_test_last_ms = bsp_millis();
  if (s_imu_test_init_rc != BSP_OK) {
    printf("LSM6DSO init failed: rc=%d\r\n", s_imu_test_init_rc);
    return;
  }
  printf("LSM6DSO init OK: WHO_AM_I=0x6C, ODR=104Hz, FS=2g/250dps\r\n");
  printf("Output: accel[mg] XYZ, gyro[mdps] XYZ; 1000mg=1g, 1000mdps=1dps\r\n");
}

static void imu_print_test_step(void)
{
  uint32_t now = bsp_millis();
  bsp_imu_motion_t sample;
  int32_t accel_mg[3];
  int32_t gyro_mdps[3];
  int rc;

  if (s_imu_test_init_rc != BSP_OK ||
      (uint32_t)(now - s_imu_test_last_ms) < APP_IMU_PRINT_PERIOD_MS) {
    return;
  }
  s_imu_test_last_ms = now;
  rc = bsp_imu_read_motion(&sample);
  if (rc == BSP_EBUSY) {
    printf("LSM6DSO: waiting for accel/gyro data\r\n");
    return;
  }
  if (rc != BSP_OK) {
    printf("LSM6DSO read failed: rc=%d\r\n", rc);
    return;
  }
  for (uint8_t axis = 0; axis < 3u; axis++) {
    accel_mg[axis] = (int32_t)(sample.accel_mps2[axis] * (1000.0f / 9.80665f));
    gyro_mdps[axis] = (int32_t)(sample.gyro_dps[axis] * 1000.0f);
  }
  printf("%lu ms accel[mg]=%ld,%ld,%ld gyro[mdps]=%ld,%ld,%ld\r\n",
         (unsigned long)sample.timestamp_ms,
         (long)accel_mg[0], (long)accel_mg[1], (long)accel_mg[2],
         (long)gyro_mdps[0], (long)gyro_mdps[1], (long)gyro_mdps[2]);
}
#endif

/* USER CODE END 0 */

#if (APP_SERVO_TEST_ENABLE || APP_ADS1220_TEST_ENABLE || APP_MOTOR_TEST_ENABLE || \
     APP_MAG_PRINT_TEST_ENABLE || APP_IMU_PRINT_TEST_ENABLE)
static void test_threads_init(void)
{
  int rc = bsp_board_init();

  if (rc != BSP_OK) {
    printf("Test board init FAILED: rc=%d\r\n", rc);
    return;
  }
#if APP_SERVO_TEST_ENABLE || APP_ADS1220_TEST_ENABLE || APP_MOTOR_TEST_ENABLE
  rc = bsp_motor_init();
  if (rc != BSP_OK) {
    printf("Test motor init FAILED: rc=%d\r\n", rc);
    return;
  }
#endif
#if APP_ADS1220_TEST_ENABLE
  ads_test_init();
#endif
#if APP_MOTOR_TEST_ENABLE
  motor_test_init();
#endif
#if APP_MAG_PRINT_TEST_ENABLE
  mag_print_test_init();
#endif
#if APP_IMU_PRINT_TEST_ENABLE
  imu_print_test_init();
#endif
#if APP_SERVO_TEST_ENABLE
  servo_test_init();
#endif
  printf("Test threads started: each enabled test runs independently\r\n");
}

static void test_threads_step(void)
{
#if APP_SERVO_TEST_ENABLE
  servo_test_step();
#endif
#if APP_ADS1220_TEST_ENABLE
  ads_test_step();
#endif
#if APP_MOTOR_TEST_ENABLE
  motor_test_step();
#endif
#if APP_MAG_PRINT_TEST_ENABLE
  mag_print_test_step();
#endif
#if APP_IMU_PRINT_TEST_ENABLE
  imu_print_test_step();
#endif
  bsp_delay_ms(1u);
}
#endif

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  printf("BOOT: USART1 OK\r\n");
  MX_FDCAN1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  printf("BOOT: USART3 OK\r\n");
  /* USER CODE BEGIN 2 */
#if (APP_SERVO_TEST_ENABLE || APP_ADS1220_TEST_ENABLE || APP_MOTOR_TEST_ENABLE || \
     APP_MAG_PRINT_TEST_ENABLE || APP_IMU_PRINT_TEST_ENABLE)
  test_threads_init();
#else
  app_main_init();    /* 板级 + 电机/伺服/力传初始化 */
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 多测试任务调度：各 step 共享主循环，由各自时间戳控制周期。 */
#if (APP_SERVO_TEST_ENABLE || APP_ADS1220_TEST_ENABLE || APP_MOTOR_TEST_ENABLE || \
     APP_MAG_PRINT_TEST_ENABLE || APP_IMU_PRINT_TEST_ENABLE)
    test_threads_step();
#else
    app_main_loop();
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 36;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
