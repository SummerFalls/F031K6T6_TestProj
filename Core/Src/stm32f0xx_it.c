/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f0xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f0xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static uint16_t Time50msCnt = 0;
static uint16_t Time200msCnt = 0;
static uint16_t Time500msCnt = 0;
static uint16_t Time1sCnt = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/

/* USER CODE BEGIN EV */
extern tTickFlag gTickFlag;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M0 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
    /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

    /* USER CODE END NonMaskableInt_IRQn 0 */
    /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
    while (1)
    {
    }

    /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
    /* USER CODE BEGIN HardFault_IRQn 0 */

    /* USER CODE END HardFault_IRQn 0 */
    while (1)
    {
        /* USER CODE BEGIN W1_HardFault_IRQn 0 */
        /* USER CODE END W1_HardFault_IRQn 0 */
    }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
    /* USER CODE BEGIN SVC_IRQn 0 */
    /* USER CODE END SVC_IRQn 0 */
    /* USER CODE BEGIN SVC_IRQn 1 */
    /* USER CODE END SVC_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
    /* USER CODE BEGIN PendSV_IRQn 0 */
    /* USER CODE END PendSV_IRQn 0 */
    /* USER CODE BEGIN PendSV_IRQn 1 */
    /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
    /* USER CODE BEGIN SysTick_IRQn 0 */
    /* USER CODE END SysTick_IRQn 0 */
    /* USER CODE BEGIN SysTick_IRQn 1 */
    gTickFlag.Delay1ms = 1;

    if (++Time50msCnt >= 50)
    {
        Time50msCnt = 0;
        gTickFlag.Delay50ms = 1;
    }

    if (++Time200msCnt >= 200)
    {
        Time200msCnt = 0;
        gTickFlag.Delay200ms = 1;
    }

    if (++Time500msCnt >= 500)
    {
        Time500msCnt = 0;
        gTickFlag.Delay500ms = 1;
    }

    if (++Time1sCnt >= 1000)
    {
        Time1sCnt = 0;
        gTickFlag.Delay1s = 1;
    }

    /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F0xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f0xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 channel 1 interrupt.
  */
void DMA1_Channel1_IRQHandler(void)
{
    /* USER CODE BEGIN DMA1_Channel1_IRQn 0 */
    /* USER CODE END DMA1_Channel1_IRQn 0 */
    /* USER CODE BEGIN DMA1_Channel1_IRQn 1 */
    /* USER CODE END DMA1_Channel1_IRQn 1 */
}

/**
  * @brief This function handles TIM14 global interrupt.
  */
void TIM14_IRQHandler(void)
{
    /* USER CODE BEGIN TIM14_IRQn 0 */
    if (LL_TIM_IsActiveFlag_UPDATE(TIM14))
    {
        LL_TIM_ClearFlag_UPDATE(TIM14);

        /* TIM14: 10kHz / 100us */
#ifdef RTT_JSCOPE_TIMESTAMP_USED
        acValBuffer.Timestamp += 100;
#endif
        acValBuffer.u8 = sI8VarTest;
        acValBuffer.gTEMPSENSOR = gTEMPSENSOR;
        acValBuffer.i8 = sI8VarTest;
        acValBuffer.u16 = sI16VarTest;
        acValBuffer.gVREFINT = gVREFINT;
        acValBuffer.flt = sFltVarTest;
        acValBuffer.boolean = !acValBuffer.boolean;
        acValBuffer.Sine1 = Sine1;
        acValBuffer.Sine2 = Sine2;
        acValBuffer.Sine3 = Sine3;
        SEGGER_RTT_Write(JS_RTT_Channel, &acValBuffer, sizeof(acValBuffer));
    }

    /* USER CODE END TIM14_IRQn 0 */
    /* USER CODE BEGIN TIM14_IRQn 1 */
    /* USER CODE END TIM14_IRQn 1 */
}

/**
  * @brief This function handles TIM16 global interrupt.
  */
void TIM16_IRQHandler(void)
{
    /* USER CODE BEGIN TIM16_IRQn 0 */
    if (LL_TIM_IsActiveFlag_UPDATE(TIM16))
    {
        LL_TIM_ClearFlag_UPDATE(TIM16);
    }

    /* USER CODE END TIM16_IRQn 0 */
    /* USER CODE BEGIN TIM16_IRQn 1 */
    /* USER CODE END TIM16_IRQn 1 */
}

/**
  * @brief This function handles TIM17 global interrupt.
  */
void TIM17_IRQHandler(void)
{
    /* USER CODE BEGIN TIM17_IRQn 0 */
    if (LL_TIM_IsActiveFlag_UPDATE(TIM17))
    {
        LL_TIM_ClearFlag_UPDATE(TIM17);
    }

    /* USER CODE END TIM17_IRQn 0 */
    /* USER CODE BEGIN TIM17_IRQn 1 */
    /* USER CODE END TIM17_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
