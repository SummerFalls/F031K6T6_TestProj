/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "adc.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "SEGGER_RTT.h"
#include "flight.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct Vectors_t
{
    uint32_t begin;
    uint32_t end;
    uint32_t size;
} tVectors;

typedef struct HSS_ValueTypeTest_t
{
    uint64_t u64;
    int64_t i64;

    uint32_t u32;
    int32_t i32;

    uint16_t u16[2];
    int16_t i16[2];

    uint8_t u8[4];
    int8_t i8[4];

    float flt;
    double dbl;
} tHSS_ValueTypeTest;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define __SOFTWARE_VERSION__    ("1.0.0")
#define __PRODUCT_MODEL__       ("F031K6T6")

#define APP_COMPILE_INFO_CNT    4
#define COMPILE_INFO_STR_SIZE   16

#define NUMBER_OF_ADC_CHN       11

/* Temperature sensor calibration value address */
#define TEMP110_CAL_ADDR ((uint16_t *)((uint32_t)0x1FFFF7C2))
#define TEMP30_CAL_ADDR ((uint16_t *)((uint32_t)0x1FFFF7B8))
#define VDD_CALIB ((uint16_t) (330))
#define VDD_APPLI ((uint16_t) (300))


#define PI 3.14159265358979323846f

#define SINUS_SAMPLE_DATA  100 // Number of Sinus samples per 90
#define SINUS_SCALE      12000 // SIN_MAX = sin(90) = 1 * SINUS_SCALE (PI/2*SINUS_SCALE)

#define RTT_JSCOPE_TIMESTAMP_USED // 是否使用芯片端的时间戳
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern uint32_t __Vectors;
extern uint32_t __Vectors_End;
extern uint32_t __Vectors_Size;

tVectors gVectors;
tHSS_ValueTypeTest gHSS_ValueTypeTest;
tTickFlag gTickFlag;


const char compileInfo[APP_COMPILE_INFO_CNT][COMPILE_INFO_STR_SIZE] __attribute__((used, section(".ARM.__at_0x080000B0"))) =
{
    {__DATE__},
    {__TIME__},
    {__SOFTWARE_VERSION__},
    {__PRODUCT_MODEL__},
};

__IO uint16_t gAdcSmplData[NUMBER_OF_ADC_CHN];
__IO uint32_t gTEMPSENSORCH9;

float gTEMPSENSOR = 0; /* will contain the temperature in degrees Celsius */
float gVREFINT = 0;

int8_t sI8VarTest = 0;
int16_t sI16VarTest = 0;
int32_t sI32VarTest = 0;
float sFltVarTest = 0.0f;
static float staticFltVarTest = 0.0f;
double sDblVar = 0.0;


char JS_RTT_UpBuffer[1300];    // J-Scope RTT Buffer
int  JS_RTT_Channel = 1;       // J-Scope RTT Channel

/* Static sinus lookup table */
static int32_t _aSin[SINUS_SAMPLE_DATA];
static uint32_t _SinAShift;
static uint32_t _SinBShift;
static uint32_t _SinCShift;
#ifdef RTT_JSCOPE_TIMESTAMP_USED
static uint32_t _Timestamp;
#endif

int32_t Sine1; // Sine wave 1
int32_t Sine2; // Sine wave 2
int32_t Sine3; // Sine wave 3
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*********************************************************************
*
*       _CalcSinusData()
*
* Function description
*   Fills _aSin[SINUS_SAMPLE_DATA] with data values
*
*/
static void _CalcSinusData(void)
{
    uint32_t i;

    for (i = 0; i < SINUS_SAMPLE_DATA; i++)
    {
        _aSin[i] = (sin((float)i * PI / (2. * SINUS_SAMPLE_DATA)) * SINUS_SCALE); // Calcs sin data for 0-90? (0-PI/2)
    }

    _SinAShift = SINUS_SAMPLE_DATA * 0.00000f;
    _SinBShift = SINUS_SAMPLE_DATA * 1.33333f;
    _SinCShift = SINUS_SAMPLE_DATA * 2.66667f;
}

/*********************************************************************
*
*       _GetSinVal()
*
* Function description
*   Returns the corresponding y-value for the x-Value passed
*
*  Parameter
*    XVal - 0 <= XVal < (4 * SINUS_SAMPLE_DATA)
*/
int32_t _GetSinVal(uint32_t XVal)
{
    switch (XVal / SINUS_SAMPLE_DATA)
    {
        case 0:
            return _aSin[XVal];                                          // Values 0?-90?   = "normal"

        case 1:
            return _aSin[(((2 * SINUS_SAMPLE_DATA) - 1) - XVal)];        // Values 90?-180? = 0?-90? in reverse order (=> 89? <=> 91?; 30? <=> 150? etc)

        case 2:
            return _aSin[XVal - (2 * SINUS_SAMPLE_DATA)] * (-1);         //Values 180?-270? = 0-90? inverted

        case 3:
            return _aSin[(((4 * SINUS_SAMPLE_DATA) - 1) - XVal)] * (-1); //Values 270?-360? = 90?-180? inverted

        default:
            return 0;
    }
}

void SineLUT(void)
{
    //
    // RTT 数据块结构体
    //
#pragma pack(push, 1) // 结构体必须保持 1 字节对齐
    struct
    {
#ifdef RTT_JSCOPE_TIMESTAMP_USED
        uint32_t Timestamp; // 如时间戳由 MCU 提供，则该时间戳必须以微秒 us 为单位
#endif
        uint8_t u8;
        float gTEMPSENSOR;
        int8_t i8;
        uint16_t u16;
        float gVREFINT;
        float flt;
        uint8_t boolean;

        int32_t Sine1;
        int32_t Sine2;
        int32_t Sine3;
    } acValBuffer;
#pragma pack(pop)

    static uint32_t XCnt;

#ifdef RTT_JSCOPE_TIMESTAMP_USED
    _Timestamp += 1000;
#endif

    Sine1 = _GetSinVal((XCnt + _SinAShift) % (4 * SINUS_SAMPLE_DATA));
    Sine2 = _GetSinVal((XCnt + _SinBShift) % (4 * SINUS_SAMPLE_DATA));
    Sine3 = _GetSinVal((XCnt + _SinCShift) % (4 * SINUS_SAMPLE_DATA));

#ifdef RTT_JSCOPE_TIMESTAMP_USED
    acValBuffer.Timestamp = _Timestamp;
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
    XCnt++;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    /* USER CODE BEGIN 1 */
    gVectors.begin = (uint32_t)&__Vectors;
    gVectors.end = (uint32_t)&__Vectors_End;
    gVectors.size = (uint32_t)&__Vectors_Size;
    gHSS_ValueTypeTest.u64 = 12345678987;
    gHSS_ValueTypeTest.i64 = -12345678987;
    gHSS_ValueTypeTest.u32 = 1234567898;
    gHSS_ValueTypeTest.i32 = -1234567898;
    gHSS_ValueTypeTest.u16[0] = 4321;
    gHSS_ValueTypeTest.i16[0] = -4321;
    gHSS_ValueTypeTest.u8[0] = 123;
    gHSS_ValueTypeTest.i8[0] = -123;
    gHSS_ValueTypeTest.flt = -789.123;
    gHSS_ValueTypeTest.dbl = -123.789;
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
    MX_DMA_Init();
    MX_ADC_Init();
    MX_USART1_UART_Init();
    /* USER CODE BEGIN 2 */
    HAL_ADC_Start_DMA(&hadc, (uint32_t *)&gAdcSmplData, NUMBER_OF_ADC_CHN);
#ifdef RTT_JSCOPE_TIMESTAMP_USED
    _Timestamp = 0;
    SEGGER_RTT_ConfigUpBuffer(JS_RTT_Channel, "JScope_T4U1F4I1U2F4F4B1I4I4I4", &JS_RTT_UpBuffer[0], sizeof(JS_RTT_UpBuffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
#else
    SEGGER_RTT_ConfigUpBuffer(JS_RTT_Channel, "JScope_U1F4I1U2F4F4B1I4I4I4", &JS_RTT_UpBuffer[0], sizeof(JS_RTT_UpBuffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
#endif
    _CalcSinusData(); // Init sinus lookup table
    Flight_Init();    // 初始化盘旋飞行模拟：相位归零并算出首帧输出
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        //SineLUT();

        if (gTickFlag.Delay1ms)
        {
            gTickFlag.Delay1ms = 0;
            sI8VarTest++;
            sI16VarTest--;
            sI32VarTest = sI8VarTest * sI16VarTest;
            sFltVarTest = sFltVarTest + 0.001f;
            staticFltVarTest = staticFltVarTest - 0.0001f;
            sDblVar = sDblVar + 0.01;
            gTEMPSENSORCH9 = gAdcSmplData[9];
            gTEMPSENSOR = (((int32_t) gAdcSmplData[9] * VDD_APPLI / VDD_CALIB) - (int32_t)(*TEMP30_CAL_ADDR));
            gTEMPSENSOR = gTEMPSENSOR * (int32_t)(110 - 30);
            gTEMPSENSOR = gTEMPSENSOR / (int32_t)((*TEMP110_CAL_ADDR) - (*TEMP30_CAL_ADDR));
            gTEMPSENSOR = gTEMPSENSOR + 30;
            gVREFINT = 1.23f * 1524 / gAdcSmplData[10];
            SineLUT();
            Flight_Update();  // 盘旋飞行模拟：推进相位并刷新姿态与位置
        }

        if (gTickFlag.Delay50ms)
        {
            gTickFlag.Delay50ms = 0;
        }

        if (gTickFlag.Delay200ms)
        {
            gTickFlag.Delay200ms = 0;
        }

        if (gTickFlag.Delay500ms)
        {
            gTickFlag.Delay500ms = 0;
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }

        if (gTickFlag.Delay1s)
        {
            gTickFlag.Delay1s = 0;
        }

        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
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
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
    /** Initializes the RCC Oscillators according to the specified parameters
    * in the RCC_OscInitTypeDef structure.
    */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSI14;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.HSI14CalibrationValue = 16;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
    RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
    */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                  | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
    {
        Error_Handler();
    }

    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;

    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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
