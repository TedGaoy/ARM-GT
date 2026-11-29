/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dr_arm_task.h"
#include "telemetry_task.h"
#include "self_ctrl_app_config.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* CubeMX's static CMSIS-RTOS V2 task template names this object type
 * osStaticThreadDef_t, while the bundled CMSIS V2 wrapper exposes the native
 * FreeRTOS StaticTask_t.  Keep the generated section regeneration-safe. */
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static StaticTask_t telemetryTaskControlBlock;
#if SELF_CTRL_MODEL_OBSERVER != 0
static StackType_t telemetryTaskStack[640]; /* 2560 B; model + snapshot + formatter; measure high-water. */
#else
static StackType_t telemetryTaskStack[384]; /* 1536 B; formatting buffer is static in BSP. */
#endif
static osThreadId_t telemetryTaskHandle;
static const osThreadAttr_t telemetryTask_attributes = {
  .name = "TelemetryTask",
  .cb_mem = &telemetryTaskControlBlock,
  .cb_size = sizeof(telemetryTaskControlBlock),
  .stack_mem = telemetryTaskStack,
  .stack_size = sizeof(telemetryTaskStack),
  .priority = (osPriority_t) osPriorityBelowNormal,
};
static volatile uint32_t s_rtos_fault_code;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
#if SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_STATIC_CALIBRATION != 0
uint32_t defaultTaskBuffer[384]; /* 1536 B; owned command conversion and runtime. */
#else
uint32_t defaultTaskBuffer[256];
#endif
osStaticThreadDef_t defaultTaskControlBlock;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .cb_mem = &defaultTaskControlBlock,
  .cb_size = sizeof(defaultTaskControlBlock),
  .stack_mem = &defaultTaskBuffer[0],
  .stack_size = sizeof(defaultTaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  if ((DrArmTask_Init() == 0u))
  {
    Error_Handler();
  }
  TelemetryTask_Init();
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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  telemetryTaskHandle = osThreadNew(TelemetryTask_Run, NULL, &telemetryTask_attributes);
  if ((defaultTaskHandle == NULL) || (telemetryTaskHandle == NULL))
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  DrArmTask_Run(argument);
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
  (void)task;
  (void)task_name;
  s_rtos_fault_code = 1u;
  taskDISABLE_INTERRUPTS();
  for (;;) { }
}

void vApplicationMallocFailedHook(void)
{
  s_rtos_fault_code = 2u;
  taskDISABLE_INTERRUPTS();
  for (;;) { }
}

/* USER CODE END Application */

