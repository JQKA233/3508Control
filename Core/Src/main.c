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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define M3508_MOTOR_COUNT               8U
#define M3508_CMD_MIN                   (-16384)
#define M3508_CMD_MAX                   16384
#define UART_RX_BUFFER_SIZE             64U
#define UART_TX_BUFFER_SIZE             128U
#define FEEDBACK_PERIOD_MS              50U
#define COMMAND_PERIOD_MS               10U
#define OFFLINE_TIMEOUT_MS              200U
#define SPEED_PID_DT_S                  0.01f
#define SPEED_INTEGRAL_LIMIT            12000.0f
#define SPEED_TARGET_MIN_RPM            (-10000)
#define SPEED_TARGET_MAX_RPM            10000
#define C620_GROUP1_STDID               0x200U
#define C620_GROUP2_STDID               0x1FFU
#define C620_FEEDBACK_BASE_STDID        0x200U
#define GROUP1_MASK                     0x01U
#define GROUP2_MASK                     0x02U
#define GROUP_ALL_MASK                  (GROUP1_MASK | GROUP2_MASK)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperature;
  uint8_t online;
  uint32_t update_tick;
} MotorFeedback_t;

typedef struct
{
  float kp;
  float ki;
  float kd;
  float integral;
  float prev_error;
} SpeedPid_t;

typedef enum
{
  CONTROL_MODE_CURRENT = 0,
  CONTROL_MODE_SPEED = 1
} ControlMode_t;

static volatile uint8_t uart_rx_byte;
static char uart_rx_buffer[UART_RX_BUFFER_SIZE];
static uint8_t uart_rx_index;
static uint8_t target_motor_id = 1U;
static int16_t target_current_cmd;
static int16_t target_speed_rpm;
static int16_t motor_current_cmd[M3508_MOTOR_COUNT];
static MotorFeedback_t motor_feedback[M3508_MOTOR_COUNT];
static SpeedPid_t speed_pid = {.kp = 6.0f, .ki = 0.2f, .kd = 0.0f};
static ControlMode_t control_mode = CONTROL_MODE_CURRENT;
static uint32_t last_feedback_tick;
static uint32_t last_command_tick;
static uint8_t feedback_dirty;
static uint8_t pending_group_mask;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_StartPeripherals(void);
static void UART_StartReceiveIT(void);
static void HandleSerialByte(uint8_t byte);
static void ProcessSerialCommand(char *command);
static void StopAllMotors(void);
static void SendTargetMotorFeedback(void);
static void SendPidStatus(void);
static void UartPrintf(const char *format, ...);
static int16_t ClampCurrentCommand(long value);
static int16_t ClampSpeedTarget(long value);
static bool ParseInt32(const char *text, long *value);
static uint8_t GetGroupMaskForMotor(uint8_t motor_id);
static void ScheduleCommandSend(uint8_t group_mask);
static void ServiceMotorCommandTx(void);
static HAL_StatusTypeDef SendMotorCommandGroup(uint32_t std_id, uint8_t start_index);
static void ResetSpeedPidState(void);
static void UpdateSpeedClosedLoop(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_StartPeripherals(void)
{
  FDCAN_FilterTypeDef filter = {0};

  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x000U;
  filter.FilterID2 = 0x000U;

  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    Error_Handler();
  }

  UART_StartReceiveIT();
  UartPrintf("READY ID %u\r\n", target_motor_id);
}

static void UART_StartReceiveIT(void)
{
  if (HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
}

static void HandleSerialByte(uint8_t byte)
{
  if ((byte == '\r') || (byte == '\n'))
  {
    if (uart_rx_index > 0U)
    {
      uart_rx_buffer[uart_rx_index] = '\0';
      ProcessSerialCommand(uart_rx_buffer);
      uart_rx_index = 0U;
    }
    return;
  }

  if (uart_rx_index >= (UART_RX_BUFFER_SIZE - 1U))
  {
    uart_rx_index = 0U;
    UartPrintf("ERR CMD_TOO_LONG\r\n");
    return;
  }

  uart_rx_buffer[uart_rx_index++] = (char)byte;
}

static void ProcessSerialCommand(char *command)
{
  long id_value = 0;
  long current_value = 0;
  long speed_value = 0;
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;

  while (*command == ' ')
  {
    ++command;
  }

  if (strncmp(command, "ID ", 3U) == 0)
  {
    if ((!ParseInt32(command + 3, &id_value)) || (id_value < 1L) || (id_value > 8L))
    {
      UartPrintf("ERR BAD_ID\r\n");
      return;
    }

    StopAllMotors();
    target_motor_id = (uint8_t)id_value;
    target_current_cmd = 0;
    target_speed_rpm = 0;
    control_mode = CONTROL_MODE_CURRENT;
    ResetSpeedPidState();
    ScheduleCommandSend(GROUP_ALL_MASK);
    UartPrintf("OK ID %u\r\n", target_motor_id);
    return;
  }

  if (strncmp(command, "CUR ", 4U) == 0)
  {
    if (!ParseInt32(command + 4, &current_value))
    {
      UartPrintf("ERR BAD_CUR\r\n");
      return;
    }

    StopAllMotors();
    target_current_cmd = ClampCurrentCommand(current_value);
    target_speed_rpm = 0;
    control_mode = CONTROL_MODE_CURRENT;
    ResetSpeedPidState();
    motor_current_cmd[target_motor_id - 1U] = target_current_cmd;
    ScheduleCommandSend(GROUP_ALL_MASK);
    UartPrintf("OK CUR %d ID %u\r\n", target_current_cmd, target_motor_id);
    return;
  }

  if (strncmp(command, "SET ", 4U) == 0)
  {
    if ((sscanf(command + 4, "%ld %ld", &id_value, &current_value) != 2) ||
        (id_value < 1L) || (id_value > 8L))
    {
      UartPrintf("ERR BAD_SET\r\n");
      return;
    }

    StopAllMotors();
    target_motor_id = (uint8_t)id_value;
    target_current_cmd = ClampCurrentCommand(current_value);
    target_speed_rpm = 0;
    control_mode = CONTROL_MODE_CURRENT;
    ResetSpeedPidState();
    motor_current_cmd[target_motor_id - 1U] = target_current_cmd;
    ScheduleCommandSend(GROUP_ALL_MASK);
    UartPrintf("OK SET ID %u CUR %d\r\n", target_motor_id, target_current_cmd);
    return;
  }

  if (strncmp(command, "SPD ", 4U) == 0)
  {
    if ((sscanf(command + 4, "%ld %ld", &id_value, &speed_value) != 2) ||
        (id_value < 1L) || (id_value > 8L))
    {
      UartPrintf("ERR BAD_SPD\r\n");
      return;
    }

    StopAllMotors();
    target_motor_id = (uint8_t)id_value;
    target_speed_rpm = ClampSpeedTarget(speed_value);
    target_current_cmd = 0;
    control_mode = CONTROL_MODE_SPEED;
    ResetSpeedPidState();
    UartPrintf("OK SPD ID %u RPM %d\r\n", target_motor_id, target_speed_rpm);
    return;
  }

  if (strncmp(command, "PID ", 4U) == 0)
  {
    if (sscanf(command + 4, "%f %f %f", &kp, &ki, &kd) != 3)
    {
      UartPrintf("ERR BAD_PID\r\n");
      return;
    }

    speed_pid.kp = kp;
    speed_pid.ki = ki;
    speed_pid.kd = kd;
    ResetSpeedPidState();
    SendPidStatus();
    return;
  }

  if (strcmp(command, "MODE CUR") == 0)
  {
    control_mode = CONTROL_MODE_CURRENT;
    target_speed_rpm = 0;
    ResetSpeedPidState();
    UartPrintf("OK MODE CUR\r\n");
    return;
  }

  if (strcmp(command, "MODE SPD") == 0)
  {
    control_mode = CONTROL_MODE_SPEED;
    ResetSpeedPidState();
    UartPrintf("OK MODE SPD\r\n");
    return;
  }

  if (strcmp(command, "STOP") == 0)
  {
    target_current_cmd = 0;
    target_speed_rpm = 0;
    control_mode = CONTROL_MODE_CURRENT;
    ResetSpeedPidState();
    StopAllMotors();
    UartPrintf("OK STOP\r\n");
    return;
  }

  if (strcmp(command, "GET") == 0)
  {
    SendTargetMotorFeedback();
    return;
  }

  if (strcmp(command, "HELP") == 0)
  {
    UartPrintf("CMDS: ID n | CUR x | SET n x | SPD n rpm | PID kp ki kd | MODE CUR|SPD | STOP | GET | HELP\r\n");
    return;
  }

  UartPrintf("ERR UNKNOWN_CMD\r\n");
}

static HAL_StatusTypeDef SendMotorCommandGroup(uint32_t std_id, uint8_t start_index)
{
  FDCAN_TxHeaderTypeDef tx_header = {0};
  uint8_t tx_data[8] = {0};
  uint8_t index = 0U;

  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
  {
    return HAL_BUSY;
  }

  tx_header.Identifier = std_id;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  for (index = 0U; index < 4U; ++index)
  {
    tx_data[index * 2U] = (uint8_t)((motor_current_cmd[start_index + index] >> 8) & 0xFF);
    tx_data[index * 2U + 1U] = (uint8_t)(motor_current_cmd[start_index + index] & 0xFF);
  }

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_data);
}

static uint8_t GetGroupMaskForMotor(uint8_t motor_id)
{
  return (motor_id <= 4U) ? GROUP1_MASK : GROUP2_MASK;
}

static void ScheduleCommandSend(uint8_t group_mask)
{
  pending_group_mask |= group_mask;
}

static void ServiceMotorCommandTx(void)
{
  if ((pending_group_mask & GROUP1_MASK) != 0U)
  {
    if (SendMotorCommandGroup(C620_GROUP1_STDID, 0U) == HAL_OK)
    {
      pending_group_mask &= (uint8_t)(~GROUP1_MASK);
    }
    return;
  }

  if ((pending_group_mask & GROUP2_MASK) != 0U)
  {
    if (SendMotorCommandGroup(C620_GROUP2_STDID, 4U) == HAL_OK)
    {
      pending_group_mask &= (uint8_t)(~GROUP2_MASK);
    }
  }
}

static void StopAllMotors(void)
{
  memset(motor_current_cmd, 0, sizeof(motor_current_cmd));
  ScheduleCommandSend(GROUP_ALL_MASK);
}

static void SendTargetMotorFeedback(void)
{
  MotorFeedback_t feedback = motor_feedback[target_motor_id - 1U];

  if (feedback.online == 0U)
  {
    UartPrintf("FB ID %u OFFLINE\r\n", target_motor_id);
    return;
  }

  UartPrintf("FB ID %u MODE %s TRPM %d TCUR %d ECD %u RPM %d CUR %d TEMP %u TICK %lu KP %.3f KI %.3f KD %.3f\r\n",
             target_motor_id,
             (control_mode == CONTROL_MODE_SPEED) ? "SPD" : "CUR",
             target_speed_rpm,
             target_current_cmd,
             feedback.ecd,
             feedback.speed_rpm,
             feedback.given_current,
             feedback.temperature,
             feedback.update_tick,
             (double)speed_pid.kp,
             (double)speed_pid.ki,
             (double)speed_pid.kd);
}

static void UartPrintf(const char *format, ...)
{
  char tx_buffer[UART_TX_BUFFER_SIZE];
  va_list args;
  int length = 0;

  va_start(args, format);
  length = vsnprintf(tx_buffer, sizeof(tx_buffer), format, args);
  va_end(args);

  if (length <= 0)
  {
    return;
  }

  if ((size_t)length > sizeof(tx_buffer))
  {
    length = (int)sizeof(tx_buffer);
  }

  (void)HAL_UART_Transmit(&huart1, (uint8_t *)tx_buffer, (uint16_t)length, HAL_MAX_DELAY);
}

static int16_t ClampCurrentCommand(long value)
{
  if (value < M3508_CMD_MIN)
  {
    return M3508_CMD_MIN;
  }

  if (value > M3508_CMD_MAX)
  {
    return M3508_CMD_MAX;
  }

  return (int16_t)value;
}

static int16_t ClampSpeedTarget(long value)
{
  if (value < SPEED_TARGET_MIN_RPM)
  {
    return SPEED_TARGET_MIN_RPM;
  }

  if (value > SPEED_TARGET_MAX_RPM)
  {
    return SPEED_TARGET_MAX_RPM;
  }

  return (int16_t)value;
}

static bool ParseInt32(const char *text, long *value)
{
  return (sscanf(text, "%ld", value) == 1);
}

static void ResetSpeedPidState(void)
{
  speed_pid.integral = 0.0f;
  speed_pid.prev_error = 0.0f;
}

static void UpdateSpeedClosedLoop(void)
{
  float error = 0.0f;
  float derivative = 0.0f;
  float output = 0.0f;
  MotorFeedback_t *feedback = &motor_feedback[target_motor_id - 1U];

  if (control_mode != CONTROL_MODE_SPEED)
  {
    return;
  }

  if (feedback->online == 0U)
  {
    target_current_cmd = 0;
    motor_current_cmd[target_motor_id - 1U] = 0;
    return;
  }

  error = (float)target_speed_rpm - (float)feedback->speed_rpm;
  speed_pid.integral += error * SPEED_PID_DT_S;

  if (speed_pid.integral > SPEED_INTEGRAL_LIMIT)
  {
    speed_pid.integral = SPEED_INTEGRAL_LIMIT;
  }
  else if (speed_pid.integral < -SPEED_INTEGRAL_LIMIT)
  {
    speed_pid.integral = -SPEED_INTEGRAL_LIMIT;
  }

  derivative = (error - speed_pid.prev_error) / SPEED_PID_DT_S;
  output = (speed_pid.kp * error) + (speed_pid.ki * speed_pid.integral) + (speed_pid.kd * derivative);
  speed_pid.prev_error = error;

  target_current_cmd = ClampCurrentCommand((long)output);
  motor_current_cmd[target_motor_id - 1U] = target_current_cmd;
}

static void SendPidStatus(void)
{
  UartPrintf("OK PID KP %.3f KI %.3f KD %.3f\r\n",
             (double)speed_pid.kp,
             (double)speed_pid.ki,
             (double)speed_pid.kd);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HandleSerialByte(uart_rx_byte);
    UART_StartReceiveIT();
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];
  uint32_t feedback_id = 0U;

  if ((hfdcan->Instance != FDCAN1) || ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U))
  {
    return;
  }

  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
  {
    return;
  }

  if ((rx_header.IdType != FDCAN_STANDARD_ID) ||
      (rx_header.Identifier < (C620_FEEDBACK_BASE_STDID + 1U)) ||
      (rx_header.Identifier > (C620_FEEDBACK_BASE_STDID + M3508_MOTOR_COUNT)))
  {
    return;
  }

  feedback_id = rx_header.Identifier - C620_FEEDBACK_BASE_STDID;
  motor_feedback[feedback_id - 1U].ecd = (uint16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]);
  motor_feedback[feedback_id - 1U].speed_rpm = (int16_t)(((uint16_t)rx_data[2] << 8) | rx_data[3]);
  motor_feedback[feedback_id - 1U].given_current = (int16_t)(((uint16_t)rx_data[4] << 8) | rx_data[5]);
  motor_feedback[feedback_id - 1U].temperature = rx_data[6];
  motor_feedback[feedback_id - 1U].online = 1U;
  motor_feedback[feedback_id - 1U].update_tick = HAL_GetTick();

  if (feedback_id == target_motor_id)
  {
    feedback_dirty = 1U;
  }
}

/* USER CODE END 0 */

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
  MX_FDCAN1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  App_StartPeripherals();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if ((HAL_GetTick() - last_command_tick) >= COMMAND_PERIOD_MS)
    {
      last_command_tick = HAL_GetTick();
      UpdateSpeedClosedLoop();
      ScheduleCommandSend(GetGroupMaskForMotor(target_motor_id));
    }

    ServiceMotorCommandTx();

    if (motor_feedback[target_motor_id - 1U].online != 0U &&
        ((HAL_GetTick() - motor_feedback[target_motor_id - 1U].update_tick) >= OFFLINE_TIMEOUT_MS))
    {
      motor_feedback[target_motor_id - 1U].online = 0U;
      feedback_dirty = 1U;
    }

    if ((feedback_dirty != 0U) && ((HAL_GetTick() - last_feedback_tick) >= FEEDBACK_PERIOD_MS))
    {
      feedback_dirty = 0U;
      last_feedback_tick = HAL_GetTick();
      SendTargetMotorFeedback();
    }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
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
#ifdef USE_FULL_ASSERT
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
