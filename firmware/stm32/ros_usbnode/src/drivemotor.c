/****************************************************************************
* Title                 :   drive motor module
* Filename              :   drivemotor.c
* Author                :   Nekraus
* Origin Date           :   18/08/2022
* Version               :   1.0.0

*****************************************************************************/
/** \file drivemotor.c
 *  \brief drive motor module
 *
 */
/******************************************************************************
 * Includes
 *******************************************************************************/
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f_board_hal.h"

#include "adc.h"
#include "board.h"
#include "actuator_authorization.h"
#include "emergency.h"
#include "main.h"
#include "pac5210_drive_request.h"
#include "ros/ros_custom/cpp_main.h"

#include "drivemotor.h"
#include "fw_param_catalog.h"

/******************************************************************************
 * Module Preprocessor Constants
 *******************************************************************************/
#define DRIVEMOTOR_LENGTH_INIT_MSG 38
#define DRIVEMOTOR_LENGTH_RQST_MSG 12
#define DRIVEMOTOR_LENGTH_RECEIVED_MSG 20
#define DRIVEMOTOR_FEEDBACK_TIMEOUT_MS 75u

/* Kinematic ceiling on encoder motion between source acquisitions. cmd_vel
 * is capped to runtime max_mps. Use the measured interval (nominally 20 ms),
 * bounded by the feedback deadline, with x3 slack for source-frame jitter.
 * Reject larger magnitudes before USB gating; always allow one quantized tick.
 */
#define DRIVEMOTOR_MIN_TICKS_PER_M 50.0f
#define DRIVEMOTOR_MAX_TICKS_PER_M 5000.0f
/* The runtime max-speed cap (fw_params, protocol v7) is clamped to the absolute
 * envelope of fw_param_catalog.h; the compile-time MAX_MPS is its default. */
/******************************************************************************
 * Module Preprocessor Macros
 *******************************************************************************/

/******************************************************************************
 * Module Typedefs
 *******************************************************************************/
typedef enum {
  DRIVEMOTOR_INIT_1,
  DRIVEMOTOR_INIT_2,
  DRIVEMOTOR_RUN,
  DRIVEMOTOR_BACKWARD,
  DRIVEMOTOR_WAIT
} DRIVEMOTOR_STATE_e;

typedef struct {
  /* 0*/ uint16_t u16_preambule;
  /* 2*/ uint8_t u8_length;
  /* 3*/ uint16_t u16_id;
  /* 5*/ uint8_t u8_direction;
  /* 6*/ uint8_t u8_left_speed;
  /* 7*/ uint8_t u8_right_speed;
  /* 8*/ uint16_t u16_ukndata0;
  /*10*/ uint8_t u8_left_power;
  /*11*/ uint8_t u8_right_power;
  /*12*/ uint8_t u8_error;
  /*13*/ uint16_t u16_left_ticks;
  /*15*/ uint16_t u16_right_ticks;
  /*17*/ uint8_t u8_left_ukn;
  /*18*/ uint8_t u8_right_ukn;
  /*19*/ uint8_t u8_CRC;
} __attribute__((__packed__)) DRIVEMOTORS_data_t;

/* Per-wheel travel-direction filter (see resolve_direction /
 * DRIVEMOTOR_App_Rx). Holds the last *confirmed* physical direction so the
 * motor controller's one-frame-early direction flip on a reversal cannot
 * mis-sign coast ticks. */
typedef struct {
  int8_t s8Eff;     /* committed/published travel direction (-1/0/+1)        */
  uint8_t u8Resets; /* counter resets counted during an unconfirmed reversal */
  uint32_t sample_tick; /* timestamp of this wheel's previous acquisition */
  uint8_t have_sample_tick;
} DRIVEMOTOR_dirfilter_t;

/******************************************************************************
 * Module Variable Definitions
 *******************************************************************************/
UART_HandleTypeDef DRIVEMOTORS_USART_Handler; // UART  Handle

DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

static DRIVEMOTOR_STATE_e drivemotor_eState = DRIVEMOTOR_INIT_1;
static rx_status_e drivemotors_eRxFlag = RX_WAIT;
static volatile uint32_t drivemotor_last_valid_tick = 0u;
static volatile uint32_t drivemotor_fault_sequence = 0u;
static volatile uint8_t drivemotor_seen_valid = 0u;
static volatile uint8_t drivemotor_last_error = 0u;
static volatile uint8_t drivemotor_host_zero_intent = 1u;
static volatile uint32_t drivemotor_authorization_epoch = 0u;

static DRIVEMOTORS_data_t drivemotor_psReceivedData = {0};
static uint8_t drivemotor_pu8RqstMessage[DRIVEMOTOR_LENGTH_RQST_MSG] = {
    0x55, 0xaa, 0x08, 0x10, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

const uint8_t drivemotor_pcu8Preamble[5] = {0x55, 0xAA, 0x10, 0x01, 0xE0};
// const uint8_t drivemotor_pcu8InitMsg[DRIVEMOTOR_LENGTH_INIT_MSG] = { 0x55,
// 0xaa, 0x08, 0x10, 0x80, 0xa0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x37};
const uint8_t drivemotor_pcu8InitMsg[DRIVEMOTOR_LENGTH_INIT_MSG] = {
    0x55, 0xaa, 0x22, 0x10, 0x80, 0x00, 0x00, 0x00, 0x00, 0x02,
    0xC8, 0x46, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x05, 0x0F, 0x14,
    0x96, 0x0A, 0x1E, 0x5a, 0xfa, 0x05, 0x0A, 0x14, 0x32, 0x40,
    0x04, 0x20, 0x01, 0x00, 0x00, 0x2C, 0x01, 0xEE};

uint16_t prev_right_encoder_val = 0;
uint16_t prev_left_encoder_val = 0;
/* Last *confirmed* per-wheel direction + reset-bracket counters. Replaces the
 * old prev_*_direction / prev_*_wheel_speed_val edge-prediction fence, which
 * raced the controller's reset latency and mis-signed reversal coast ticks. */
static DRIVEMOTOR_dirfilter_t left_dir_filter = {0};
static DRIVEMOTOR_dirfilter_t right_dir_filter = {0};
uint32_t right_encoder_ticks = 0;
uint32_t left_encoder_ticks = 0;
int32_t right_ticks_signed =
    0; /**< Cumulative SIGNED encoder ticks (polarity = direction) */
int32_t left_ticks_signed = 0;
int8_t left_direction = 0;
int8_t right_direction = 0;
uint16_t right_encoder_val = 0;
uint16_t left_encoder_val = 0;
int16_t right_wheel_speed_val = 0;
int16_t left_wheel_speed_val = 0;
uint8_t right_power = 0;
uint8_t left_power = 0;

uint32_t DRIVEMOTOR_u32ErrorCnt = 0;
volatile float g_ticks_per_meter = (float)TICKS_PER_M;
/* Runtime max wheel-speed cap. Seeded with the compile-time MAX_MPS; init_ROS()
 * then applies the persisted value (fw_params). See drivemotor_clamp_max_mps. */
volatile float g_max_mps = (float)MAX_MPS;

static float drivemotor_clamp_ticks_per_meter(float ticks_per_meter) {
  if (!isfinite(ticks_per_meter) || ticks_per_meter <= 0.0f) {
    return (float)TICKS_PER_M;
  }
  if (ticks_per_meter < DRIVEMOTOR_MIN_TICKS_PER_M) {
    return DRIVEMOTOR_MIN_TICKS_PER_M;
  }
  if (ticks_per_meter > DRIVEMOTOR_MAX_TICKS_PER_M) {
    return DRIVEMOTOR_MAX_TICKS_PER_M;
  }
  return ticks_per_meter;
}

/* Clamp the runtime max-speed cap to the absolute envelope. An invalid value
 * falls back to the compiled MAX_MPS. */
static float drivemotor_clamp_max_mps(float max_mps) {
  if (!isfinite(max_mps) || max_mps <= 0.0f) {
    return (float)MAX_MPS;
  }
  if (max_mps < FW_ENVELOPE_MAX_MPS_MIN) {
    return FW_ENVELOPE_MAX_MPS_MIN;
  }
  if (max_mps > FW_ENVELOPE_MAX_MPS_MAX) {
    return FW_ENVELOPE_MAX_MPS_MAX;
  }
  return max_mps;
}

static uint32_t drivemotor_max_ticks_per_frame(uint32_t elapsed_ms) {
  const float ticks_per_meter =
      drivemotor_clamp_ticks_per_meter(g_ticks_per_meter);
  /* Allow normal source-frame jitter/gaps, but stale feedback must not grow
   * the acceptance budget indefinitely. USB gaps do not affect this clock. */
  uint32_t window_ms = elapsed_ms > DRIVEMOTOR_FEEDBACK_TIMEOUT_MS
                           ? DRIVEMOTOR_FEEDBACK_TIMEOUT_MS : elapsed_ms;
  if (window_ms < 20u) {
    window_ms = 20u;
  }
  const uint32_t limit = (uint32_t)(drivemotor_clamp_max_mps(g_max_mps) *
                                   ticks_per_meter * (float)window_ms * 0.003f);
  /* Low-speed travel can average less than one tick per frame, but a real
   * encoder pulse is still one whole tick. Never quantize the ceiling to 0. */
  return limit > 0u ? limit : 1u;
}

static uint8_t left_speed_req;
static uint8_t right_speed_req;
static uint8_t left_dir_req;
static uint8_t right_dir_req;

/* No host-side PWM deadband: the PAC5210 drive-motor controller runs its
 * own internal loop and handles sub-threshold commands gracefully (this
 * is how the original cedbossneo/mowgli firmware behaved, and it worked
 * fine). Adding a host-side deadband promotion on 2026-04-19 introduced
 * a 2.5× angular overshoot at low wz — any command between [-34, -1] ∪
 * [1, 34] got snapped to ±35, so wz=0.30 rad/s produced physical rotation
 * at ~0.72 rad/s. Confirmed in Voie C Test 2026-04-24 (commanded 90°
 * → measured 225° physical). The fix is to pass PWM through unchanged
 * and let the motor controller handle its own dynamics. */

/******************************************************************************
 * Function Prototypes
 *******************************************************************************/
__STATIC_INLINE void drivemotor_prepareMsg(uint8_t left_speed,
                                           uint8_t right_speed,
                                           uint8_t left_dir, uint8_t right_dir);

/******************************************************************************
 *  Public Functions
 *******************************************************************************/

/// @brief Initialize STM32 hardware UART to control drive motors
/// @param
void DRIVEMOTOR_Init(void) {
  PAC5210RESET_GPIO_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct;
  GPIO_InitStruct.Pin = PAC5210RESET_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
  HAL_GPIO_Init(PAC5210RESET_GPIO_PORT, &GPIO_InitStruct);
  HAL_GPIO_WritePin(PAC5210RESET_GPIO_PORT, PAC5210RESET_PIN,
                    0); // take Drive Motor PAC out of reset if LOW

  // PD7 (->PAC5210 PC4), PD8 (->PAC5210 PC3)
  __HAL_RCC_GPIOD_CLK_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_7 | GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7 | GPIO_PIN_8, 1);

  // enable port and usart clocks
  DRIVEMOTORS_USART_GPIO_CLK_ENABLE();
  DRIVEMOTORS_USART_USART_CLK_ENABLE();

#if BOARD_YARDFORCE500_VARIANT_ORIG
  // RX
  GPIO_InitStruct.Pin = DRIVEMOTORS_USART_RX_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
  HAL_GPIO_Init(DRIVEMOTORS_USART_RX_PORT, &GPIO_InitStruct);

  // TX
  GPIO_InitStruct.Pin = DRIVEMOTORS_USART_TX_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
  HAL_GPIO_Init(DRIVEMOTORS_USART_TX_PORT, &GPIO_InitStruct);

  // Alternate Pin Set ?
  __HAL_AFIO_REMAP_USART2_ENABLE();
#elif BOARD_YARDFORCE500_VARIANT_B
  // RX TX
  GPIO_InitStruct.Pin = DRIVEMOTORS_USART_TX_PIN | DRIVEMOTORS_USART_RX_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(DRIVEMOTORS_USART_TX_PORT, &GPIO_InitStruct);
#endif

  DRIVEMOTORS_USART_Handler.Instance = DRIVEMOTORS_USART_INSTANCE; // USART2
  DRIVEMOTORS_USART_Handler.Init.BaudRate = 115200;                // Baud rate
  DRIVEMOTORS_USART_Handler.Init.WordLength =
      UART_WORDLENGTH_8B; // The word is  8  Bit format
  DRIVEMOTORS_USART_Handler.Init.StopBits = USART_STOPBITS_1; // A stop bit
  DRIVEMOTORS_USART_Handler.Init.Parity = UART_PARITY_NONE;   // No parity bit
  DRIVEMOTORS_USART_Handler.Init.HwFlowCtl =
      UART_HWCONTROL_NONE; // No hardware flow control
  DRIVEMOTORS_USART_Handler.Init.Mode = USART_MODE_TX_RX; // Transceiver mode

  HAL_UART_Init(&DRIVEMOTORS_USART_Handler);

  /* USART2 DMA Init */
  /* USART2_RX Init */
#if BOARD_YARDFORCE500_VARIANT_ORIG
  hdma_usart2_rx.Instance = DMA1_Channel6;
#elif BOARD_YARDFORCE500_VARIANT_B
  hdma_usart2_rx.Instance = DMA1_Stream5;
  hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
  hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
#endif
  hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart2_rx.Init.Mode = DMA_NORMAL;
  hdma_usart2_rx.Init.Priority = DMA_PRIORITY_LOW;
  if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {
    Error_Handler();
  }

  __HAL_LINKDMA(&DRIVEMOTORS_USART_Handler, hdmarx, hdma_usart2_rx);

  // USART2_TX Init */
#if BOARD_YARDFORCE500_VARIANT_ORIG
  hdma_usart2_tx.Instance = DMA1_Channel7;
#elif BOARD_YARDFORCE500_VARIANT_B
  hdma_usart2_tx.Instance = DMA1_Stream6;
  hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
  hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
#endif
  hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart2_tx.Init.Mode = DMA_NORMAL;
  hdma_usart2_tx.Init.Priority = DMA_PRIORITY_HIGH;
  if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&DRIVEMOTORS_USART_Handler, hdmatx, hdma_usart2_tx);

  // enable IRQ
  HAL_NVIC_SetPriority(DRIVEMOTORS_USART_IRQ, 0, 0);
  HAL_NVIC_EnableIRQ(DRIVEMOTORS_USART_IRQ);

  __HAL_UART_ENABLE_IT(&DRIVEMOTORS_USART_Handler, UART_IT_TC);

  right_encoder_ticks = 0;
  left_encoder_ticks = 0;
  prev_right_encoder_val = 0;
  prev_left_encoder_val = 0;
  left_dir_filter = (DRIVEMOTOR_dirfilter_t){0};
  right_dir_filter = (DRIVEMOTOR_dirfilter_t){0};
}

/// @brief handle drive motor messages
/// @param
void DRIVEMOTOR_App_10ms(void) {

  static uint32_t l_u32Timestamp = 0;

  switch (drivemotor_eState) {
  case DRIVEMOTOR_INIT_1:

    HAL_UART_Transmit_DMA(&DRIVEMOTORS_USART_Handler,
                          (uint8_t *)drivemotor_pcu8InitMsg,
                          DRIVEMOTOR_LENGTH_INIT_MSG);
    drivemotor_eState = DRIVEMOTOR_RUN;
    debug_printf(" * Drive Motor Controller initialized\r\n");
    break;

  case DRIVEMOTOR_RUN:

    if (!DRIVEMOTOR_FeedbackHealthy()) {
      MOTORLINK_ForceInhibit();
    }

    /* prepare to receive the message before to launch the command */
    HAL_UART_Receive_DMA(&DRIVEMOTORS_USART_Handler,
                         (uint8_t *)&drivemotor_psReceivedData,
                         sizeof(DRIVEMOTORS_data_t));

    if (MOTORLINK_OutputInhibited() || !DRIVEMOTOR_FeedbackHealthy()) {
      drivemotor_prepareMsg(0, 0, 0, 0);
    } else {
      drivemotor_prepareMsg(left_speed_req, right_speed_req, left_dir_req,
                            right_dir_req);
    }
    /* error State*/
    if (drivemotor_psReceivedData.u8_error != 0) {
      drivemotor_prepareMsg(0, 0, 0, 0);
      DRIVEMOTOR_u32ErrorCnt++;
    }

    /* todo add also accelerometer detection*/
    if ((HALLSTOP_Left_Sense() || HALLSTOP_Right_Sense()) &&
        (left_dir_req || right_dir_req)) {

      switch (main_eOpenmowerStatus) {
      case OPENMOWER_STATUS_MOWING:
        /*hit something goes back */
        drivemotor_eState = DRIVEMOTOR_BACKWARD;
        l_u32Timestamp = HAL_GetTick();
        break;
      case OPENMOWER_STATUS_DOCKING:
        /* Get voltage from dock, stop the mower*/
        if (chargerInputVoltage > MIN_DOCKED_VOLTAGE) {
          drivemotor_prepareMsg(0, 0, 0, 0);
        } else { /*hit something goes back */
          drivemotor_eState = DRIVEMOTOR_BACKWARD;
          l_u32Timestamp = HAL_GetTick();
        }

        break;
      case OPENMOWER_STATUS_UNDOCKING:
      case OPENMOWER_STATUS_IDLE:
      case OPENMOWER_STATUS_RECORD:
      default:
        /* nothing to do in these modes*/
        break;
      }
    }

    /* Recheck the actuator gates atomically at the UART DMA handoff. A USB,
     * emergency or feedback ISR may have changed them after the earlier
     * request calculation. */
    {
      const uint32_t primask = __get_PRIMASK();
      __disable_irq();
      const bool recovery_authorized = Emergency_RecoveryOutputAuthorized() != 0u;
      if (pac5210_should_stop_output_with_recovery(
              Emergency_State() != 0u,
              main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE,
              MOTORLINK_OutputInhibited() != 0u, DRIVEMOTOR_FeedbackHealthy(),
              drivemotor_host_zero_intent != 0u,
              ActuatorAuthorization_DriveRequestIsCurrent(
                  drivemotor_authorization_epoch),
              recovery_authorized)) {
        drivemotor_prepareMsg(0, 0, 0, 0);
      }
      HAL_UART_Transmit_DMA(&DRIVEMOTORS_USART_Handler,
                            (uint8_t *)drivemotor_pu8RqstMessage,
                            DRIVEMOTOR_LENGTH_RQST_MSG);
      __set_PRIMASK(primask);
    }

    break;

  case DRIVEMOTOR_BACKWARD:
    /* prepare to receive the message before to launch the command */
    HAL_UART_Receive_DMA(&DRIVEMOTORS_USART_Handler,
                         (uint8_t *)&drivemotor_psReceivedData,
                         sizeof(DRIVEMOTORS_data_t));

    /* SAFETY: the collision auto-reverse drives the wheels open-loop at
     * 100 PWM. It must NEVER run while an emergency (e-stop button, wheel
     * lift, tilt, accelerometer, heartbeat-loss) is asserted. If emergency
     * fires mid-reverse, hard-stop the wheels this frame and abandon the
     * maneuver back to RUN (where cmd_vel drive is itself gated to 0 by the
     * hard_stop path in cpp_main). */
    if (Emergency_State() != 0 || MOTORLINK_OutputInhibited() ||
        !DRIVEMOTOR_FeedbackHealthy()) {
      MOTORLINK_ForceInhibit();
      drivemotor_prepareMsg(0, 0, 0, 0);
      drivemotor_eState = DRIVEMOTOR_RUN;
    } else {
      drivemotor_prepareMsg(100, 100, 0, 0); /* set to -0.33m/s  */
      if ((HAL_GetTick() - l_u32Timestamp) > 2000) {
        drivemotor_eState = DRIVEMOTOR_WAIT;
        l_u32Timestamp = HAL_GetTick();
      }
    }
    {
      const uint32_t primask = __get_PRIMASK();
      __disable_irq();
      if (Emergency_State() != 0u ||
          main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE ||
          MOTORLINK_OutputInhibited() || !DRIVEMOTOR_FeedbackHealthy() ||
          drivemotor_host_zero_intent != 0u ||
          !ActuatorAuthorization_DriveRequestIsCurrent(
              drivemotor_authorization_epoch)) {
        drivemotor_prepareMsg(0, 0, 0, 0);
        drivemotor_eState = DRIVEMOTOR_RUN;
      }
      HAL_UART_Transmit_DMA(&DRIVEMOTORS_USART_Handler,
                            (uint8_t *)drivemotor_pu8RqstMessage,
                            DRIVEMOTOR_LENGTH_RQST_MSG);
      __set_PRIMASK(primask);
    }

    break;

  case DRIVEMOTOR_WAIT:
    /* prepare to receive the message before to launch the command */
    HAL_UART_Receive_DMA(&DRIVEMOTORS_USART_Handler,
                         (uint8_t *)&drivemotor_psReceivedData,
                         sizeof(DRIVEMOTORS_data_t));
    drivemotor_prepareMsg(0, 0, 0, 0);
    HAL_UART_Transmit_DMA(&DRIVEMOTORS_USART_Handler,
                          (uint8_t *)drivemotor_pu8RqstMessage,
                          DRIVEMOTOR_LENGTH_RQST_MSG);

    /* SAFETY: bail out of the post-reverse settle immediately on emergency
     * so the state machine returns to the (emergency-gated) RUN state
     * instead of holding here. WAIT already commands 0, so this only shortens
     * the dwell — it never drives. */
    if (Emergency_State() != 0) {
      drivemotor_eState = DRIVEMOTOR_RUN;
    } else if ((HAL_GetTick() - l_u32Timestamp) > 1000) {
      drivemotor_eState = DRIVEMOTOR_RUN;
    }

    break;

  default:
    break;
  }

  /* TODO error management */
  switch (drivemotors_eRxFlag) {
  case RX_VALID:
    break;

  case RX_WAIT:

    /* todo check for timeout */

    break;

  case RX_CRC_ERROR:
  case RX_INVALID_ERROR:
  case RX_TIMEOUT_ERROR:
  default:
    /* inform for error */
    break;
  }
}

/// @brief Resolve the physical travel direction of a wheel for odometry.
///
/// The drive controller flips its reported direction bit one to two frames
/// BEFORE the wheel has actually reversed. For those frames it reports the new
/// direction with a speed byte of 0 while the wheel is really still coasting in
/// the OLD direction. Believing that bit feeds odometry a few ticks with the
/// wrong sign on every reversal (which here corrupts BOTH /wheel_odom and the
/// wheel-PI loop, since both consume left/right_ticks_signed).
///
/// So a reported reversal (opposite sign to the committed direction) is only
/// adopted once the new segment is confirmed by EITHER
///   (B) the reported speed byte going non-zero (controller now actively
///       driving the new direction), OR
///   (A) a second counter reset (the controller's documented double-reset that
///       brackets the real new segment).
/// Until then the previously committed direction keeps being reported. Resumes
/// in the same direction and the first motion from rest carry no stale motion
/// to mis-sign, so they are adopted immediately.
///
/// @param f         per-wheel filter state (updated in place)
/// @param reported  decoded reported direction this frame (-1/0/+1)
/// @param speed     reported speed byte this frame
/// @param reset     non-zero if the raw counter decreased this frame (a reset)
/// @return the committed (publishable) travel direction
static int8_t resolve_direction(DRIVEMOTOR_dirfilter_t *f, int8_t reported,
                                uint8_t speed, int reset) {
  if (reported != 0 && (speed != 0 || f->s8Eff == 0)) {
    /* (B) the speed byte confirms real motion in the reported direction -
     * or this is the first motion from rest, with no old direction to
     * protect. Either way, believe the reported direction immediately. */
    f->s8Eff = reported;
    f->u8Resets = 0;
  } else if (reported == -f->s8Eff) {
    /* Unconfirmed reversal: the controller reports the opposite direction
     * but the speed byte is still 0 while the wheel coasts the old way.
     * Keep the old direction until (A) a second counter reset confirms the
     * real new segment. (Frames here have speed 0, handled above first.) */
    if (reset && ++f->u8Resets >= 2) {
      f->s8Eff = reported;
      f->u8Resets = 0;
    }
  } else {
    /* stop report or same-direction frame: no reversal in progress */
    f->u8Resets = 0;
  }
  return f->s8Eff;
}

/// @brief Fold one controller frame into a wheel's tick totals + travel dir.
///
/// Rule 1 - fold the raw 16-bit counter at every controller acquisition. A
/// decrease with a plausible modular delta is a natural wrap; otherwise use
/// the post-reset remainder. An increase uses the ordinary difference. (The
/// old code PREDICTED the reset from direction/speed edges and pre-synced
/// prev_*, which raced the controller's one-frame reset latency and scored the
/// pre-reset count as a phantom jump.) Apply the frame's kinematic limit to
/// EVERY candidate before accumulation: USB gaps must never hide a 65536-tick
/// glitch inside an otherwise plausible cumulative host-side delta.
///
/// Rule 2 - the magnitude is signed by the CONFIRMED direction from
/// resolve_direction(), not the reported byte, so coast ticks on a reversal
/// keep the old sign until the wheel has truly turned around.
///
/// Accumulates both the legacy unsigned-abs counter (*ticks) and the signed
/// cumulative counter (*ticks_signed, consumed by the host + wheel-PI loop).
///
/// @return the committed (publishable) travel direction for this wheel.
static int8_t DRIVEMOTOR_UpdateWheel(DRIVEMOTOR_dirfilter_t *f, int8_t reported,
                                     uint8_t speed, uint16_t val,
                                     uint16_t *prev, uint32_t *ticks,
                                     int32_t *ticks_signed,
                                     uint32_t sample_tick) {
  int32_t l_s32Delta = (int32_t)val - (int32_t)*prev;
  /* Confirmed travel direction for THIS frame's motion. */
  int8_t l_s8Eff = resolve_direction(f, reported, speed, l_s32Delta < 0);

  const uint32_t elapsed_ms = f->have_sample_tick
                                 ? sample_tick - f->sample_tick : 20u;
  f->sample_tick = sample_tick;
  f->have_sample_tick = 1u;
  const uint32_t frame_limit = drivemotor_max_ticks_per_frame(elapsed_ms);
  uint32_t l_u32Mag = 0;
  if (reported != 0) {
    if (l_s32Delta >= 0) {
      l_u32Mag = (uint32_t)l_s32Delta; /* progress within a segment */
    } else {
      const uint32_t wrapped_delta = (uint16_t)(val - *prev);
      l_u32Mag = wrapped_delta <= frame_limit ? wrapped_delta : (uint32_t)val;
    }
    if (l_u32Mag > frame_limit) {
      l_u32Mag = 0; /* implausible progress/reset remainder: discard glitch */
    }
  }
  *prev = val;
  *ticks += l_u32Mag; /* legacy unsigned-abs counter */
  *ticks_signed +=
      (int32_t)l_u32Mag * (int32_t)l_s8Eff; /* signed by CONFIRMED dir */
  return l_s8Eff;
}

/// @brief Decode received drive motor messages
/// @param
void DRIVEMOTOR_App_Rx(void) {
  if (drivemotors_eRxFlag == RX_VALID) {
    /* decode */
    uint8_t direction = drivemotor_psReceivedData.u8_direction;
    // we need to adjust for direction (+/-) !
    if ((direction & 0xc0) == 0xc0) {
      left_direction = 1;
    } else if ((direction & 0x80) == 0x80) {
      left_direction = -1;
    } else {
      left_direction = 0;
    }
    if ((direction & 0x30) == 0x30) {
      right_direction = 1;
    } else if ((direction & 0x20) == 0x20) {
      right_direction = -1;
    } else {
      right_direction = 0;
    }

    left_encoder_val = drivemotor_psReceivedData.u16_left_ticks;
    right_encoder_val = drivemotor_psReceivedData.u16_right_ticks;

    // power consumption
    left_power = drivemotor_psReceivedData.u8_left_power;
    right_power = drivemotor_psReceivedData.u8_right_power;

    /*
     * Fold each wheel's controller frame into its tick totals and resolve
     * the true travel direction (DRIVEMOTOR_UpdateWheel / resolve_direction).
     * Counter decreases use a plausible natural-wrap delta or the post-reset
     * remainder; every candidate is bounded at acquisition before USB gating.
     * The publishable direction is held
     * at the old sign through a reversal until the speed byte or a second
     * reset confirms the wheel has truly turned around, so the coast ticks
     * the controller emits one frame early are never mis-signed. This
     * replaces the old predict-the-reset fence + raw-direction signing, which
     * raced the controller's reset latency and corrupted left/right_ticks_
     * signed (and thus /wheel_odom + the wheel-PI loop) on every reversal.
     */
    const uint32_t acquisition_tick = drivemotor_last_valid_tick;
    int8_t l_s8EffLeftDir = DRIVEMOTOR_UpdateWheel(
        &left_dir_filter, left_direction,
        drivemotor_psReceivedData.u8_left_speed, left_encoder_val,
        &prev_left_encoder_val, &left_encoder_ticks, &left_ticks_signed,
        acquisition_tick);
    int8_t l_s8EffRightDir = DRIVEMOTOR_UpdateWheel(
        &right_dir_filter, right_direction,
        drivemotor_psReceivedData.u8_right_speed, right_encoder_val,
        &prev_right_encoder_val, &right_encoder_ticks, &right_ticks_signed,
        acquisition_tick);

    /* Sign the reported speed magnitude by the CONFIRMED direction too, so
     * the host's velocity sign agrees with the signed-tick trend. */
    left_wheel_speed_val =
        l_s8EffLeftDir * drivemotor_psReceivedData.u8_left_speed;
    right_wheel_speed_val =
        l_s8EffRightDir * drivemotor_psReceivedData.u8_right_speed;

    wheelTicks_handler(left_ticks_signed, right_ticks_signed,
                       left_wheel_speed_val, right_wheel_speed_val);

    drivemotors_eRxFlag = RX_WAIT; // ready for next message
  }
}

void DRIVEMOTOR_SetHostZeroMotionIntent(uint8_t zero_intent) {
  drivemotor_host_zero_intent = zero_intent != 0u;
}

void DRIVEMOTOR_SetTicksPerMeter(float ticks_per_meter) {
  g_ticks_per_meter = drivemotor_clamp_ticks_per_meter(ticks_per_meter);
}

float DRIVEMOTOR_GetTicksPerMeter(void) {
  return drivemotor_clamp_ticks_per_meter(g_ticks_per_meter);
}

void DRIVEMOTOR_SetMaxMps(float max_mps) {
  g_max_mps = drivemotor_clamp_max_mps(max_mps);
}

float DRIVEMOTOR_GetMaxMps(void) { return drivemotor_clamp_max_mps(g_max_mps); }

/**
 * @brief  Set drive motor speeds from a signed PWM command per wheel.
 *
 * Single scalar per wheel encodes both magnitude and direction: positive =
 * forward, negative = reverse, 0 = stop. The motor-controller PCB's legacy
 * (|speed|, direction-bit) interface is produced internally by this function.
 *
 * No host-side deadband: the PAC5210 motor controller handles sub-threshold
 * commands on its own. Saturates to 8-bit motor-controller magnitude range.
 *
 * @param  left_pwm_signed   signed PWM command for the left wheel
 * @param  right_pwm_signed  signed PWM command for the right wheel
 */
void DRIVEMOTOR_SetSpeedSigned(int16_t left_pwm_signed,
                               int16_t right_pwm_signed,
                               uint32_t authorization_epoch) {
  const Pac5210DriveRequest request =
      pac5210_request_from_signed_pwm(left_pwm_signed, right_pwm_signed);
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  left_speed_req = request.left_speed;
  right_speed_req = request.right_speed;
  left_dir_req = (request.direction & 0xc0u) == 0xc0u ? 1u : 0u;
  right_dir_req = (request.direction & 0x30u) == 0x30u ? 1u : 0u;
  drivemotor_authorization_epoch = authorization_epoch;
  __set_PRIMASK(primask);
}

/**
 * @brief  Legacy 4-argument form kept as a thin shim over the signed API so
 *         any caller that still uses `(speed, speed, dir, dir)` keeps
 *         working. New code should call DRIVEMOTOR_SetSpeedSigned directly.
 */
void DRIVEMOTOR_SetSpeed(uint8_t left_speed, uint8_t right_speed,
                         uint8_t left_dir, uint8_t right_dir,
                         uint32_t authorization_epoch) {
  const int16_t l_signed =
      left_dir ? (int16_t)left_speed : -(int16_t)left_speed;
  const int16_t r_signed =
      right_dir ? (int16_t)right_speed : -(int16_t)right_speed;
  /* If both speeds are 0, the deadband path passes 0 through unchanged,
   * matching the old "0,0,0,0 == stop" contract. */
  DRIVEMOTOR_SetSpeedSigned((left_speed == 0) ? 0 : l_signed,
                            (right_speed == 0) ? 0 : r_signed,
                            authorization_epoch);
}

/// @brief drive motor receive interrupt handler
/// @param
void DRIVEMOTOR_ReceiveIT(void) {
  const uint32_t now = HAL_GetTick();
  /* decode the frame */
  if (memcmp(drivemotor_pcu8Preamble, (uint8_t *)&drivemotor_psReceivedData,
             5) == 0) {
    uint8_t l_u8crc = crcCalc((uint8_t *)&drivemotor_psReceivedData,
                              DRIVEMOTOR_LENGTH_RECEIVED_MSG - 1);
    if (drivemotor_psReceivedData.u8_CRC == l_u8crc) {
      drivemotors_eRxFlag = RX_VALID;
      if (drivemotor_seen_valid != 0u &&
          (uint32_t)(now - drivemotor_last_valid_tick) >
              DRIVEMOTOR_FEEDBACK_TIMEOUT_MS) {
        ++drivemotor_fault_sequence;
        MOTORLINK_ForceInhibit();
      }
      drivemotor_seen_valid = 1u;
      drivemotor_last_valid_tick = now;
      drivemotor_last_error = drivemotor_psReceivedData.u8_error != 0u;
      if (drivemotor_last_error != 0u) {
        ++drivemotor_fault_sequence;
        MOTORLINK_ForceInhibit();
      }
    } else {
      drivemotors_eRxFlag = RX_CRC_ERROR;
      ++drivemotor_fault_sequence;
      MOTORLINK_ForceInhibit();
    }
  } else {
    drivemotors_eRxFlag = RX_INVALID_ERROR;
    ++drivemotor_fault_sequence;
    MOTORLINK_ForceInhibit();
  }
}

bool DRIVEMOTOR_FeedbackHealthy(void) {
  return drivemotor_seen_valid != 0u && drivemotor_last_error == 0u &&
         (uint32_t)(HAL_GetTick() - drivemotor_last_valid_tick) <=
             DRIVEMOTOR_FEEDBACK_TIMEOUT_MS;
}

uint32_t DRIVEMOTOR_FaultSequence(void) { return drivemotor_fault_sequence; }

/******************************************************************************
 *  Private Functions
 *******************************************************************************/

__STATIC_INLINE void drivemotor_prepareMsg(uint8_t left_speed,
                                           uint8_t right_speed,
                                           uint8_t left_dir,
                                           uint8_t right_dir) {

  Pac5210DriveRequest request = {
      (uint8_t)((right_dir ? 0x30u : 0x20u) |
                (left_dir ? 0xc0u : 0x80u)),
      left_speed,
      right_speed};
  const bool stop = pac5210_should_stop_output_with_recovery(
      Emergency_State() != 0u,
      main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE,
      MOTORLINK_OutputInhibited() != 0u, DRIVEMOTOR_FeedbackHealthy(),
      drivemotor_host_zero_intent != 0u,
      ActuatorAuthorization_DriveRequestIsCurrent(
          drivemotor_authorization_epoch),
      Emergency_RecoveryOutputAuthorized() != 0u);
  request = pac5210_apply_final_output_gate(request, stop);
  pac5210_encode_drive_packet(drivemotor_pu8RqstMessage, request);
}
