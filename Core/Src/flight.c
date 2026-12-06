/**
  ******************************************************************************
  * @file    flight.c
  * @brief   飞机盘旋飞行的姿态与位置模拟，供上位机姿态节点演示 姿态+轨迹
  ******************************************************************************
  * 运动模型：水平面上的匀速圆周（半径可调），高度叠加一个缓慢起伏，
  * 机头始终贴着速度方向（切线），机身恒定朝圆心倾斜。
  * 所有输出都以 度 / 世界单位 为单位，计算节拍由 FLIGHT_UPDATE_MS 决定。
  ******************************************************************************
  */
#include "flight.h"
#include <math.h>

/* Private define ------------------------------------------------------------*/
#define FLIGHT_PI       3.14159265f
#define FLIGHT_TWO_PI   6.28318531f
#define FLIGHT_RAD2DEG  57.2957795f

/* 参数合法区间：上位机可以任意写运行时参数，异常值一律回退默认值 */
#define FLIGHT_PERIOD_MIN_MS    100.0f
#define FLIGHT_PERIOD_MAX_MS    3600000.0f
#define FLIGHT_RADIUS_MAX       100.0f

/* Private variables ---------------------------------------------------------*/

/* 输出量：必须是非 static 全局变量，上位机才能从符号表按名字定位并采样 */
volatile float gFlightHeadingDeg = 0.0f;
volatile float gFlightBankDeg    = FLIGHT_DEFAULT_BANK_DEG;
volatile float gFlightPosX       = FLIGHT_DEFAULT_RADIUS;
volatile float gFlightPosY       = FLIGHT_DEFAULT_ALT_M;
volatile float gFlightPosZ       = 0.0f;

/* 运行时可写参数 */
volatile uint32_t gFlightEnable   = 1u;
volatile float    gFlightPeriodMs = FLIGHT_DEFAULT_PERIOD_MS;
volatile float    gFlightRadius   = FLIGHT_DEFAULT_RADIUS;

/* 内部状态 */
static float    sPhase;     /* 盘旋相位，0~1 表示一圈 */
static uint32_t sTickAcc;   /* 累加的毫秒数，用于把调用节拍分频到 FLIGHT_UPDATE_MS */

/* Private function prototypes -----------------------------------------------*/
static float _FlightPeriod(void);
static float _FlightRadius(void);
static void  _FlightApply(void);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  取合法的盘旋周期（毫秒）
  * @note   写成 !(v >= 下界) 的形式，NaN 也会被判为非法
  */
static float _FlightPeriod(void)
{
    float v = gFlightPeriodMs;

    if (!(v >= FLIGHT_PERIOD_MIN_MS) || !(v <= FLIGHT_PERIOD_MAX_MS)) {
        return FLIGHT_DEFAULT_PERIOD_MS;
    }
    return v;
}

/**
  * @brief  取合法的盘旋半径（世界单位）
  */
static float _FlightRadius(void)
{
    float v = gFlightRadius;

    if (!(v >= 0.0f) || !(v <= FLIGHT_RADIUS_MAX)) {
        return FLIGHT_DEFAULT_RADIUS;
    }
    return v;
}

/**
  * @brief  按当前相位算出一帧姿态与位置并写入输出变量
  *
  * 相位 theta = 0 时飞机位于 (+半径, 基准高度, 0)，机头朝 +Z，机身左倾。
  * 位置取 x = R*cos(theta)、z = R*sin(theta)，速度方向即切线 (-sin, 0, cos)；
  * 姿态节点中机头是模型局部 +Z，经绕 Y 轴转 heading 后指向 (sin, 0, cos)，
  * 因此 heading = -theta，直接由相位换算，不需要额外反算速度。
  */
static void _FlightApply(void)
{
    float theta;
    float s;
    float c;
    float radius;
    float heading;

    theta  = FLIGHT_TWO_PI * sPhase;
    s      = sinf(theta);
    c      = cosf(theta);
    radius = _FlightRadius();

    /* 水平匀速圆周：从 +X 侧出发，绕世界 +Y 轴逆时针（俯视）方向前进 */
    gFlightPosX = radius * c;
    gFlightPosZ = radius * s;

    /* 高度起伏取 sin(2*theta)，用 2*s*c 求值，省一次软浮点三角函数调用 */
    gFlightPosY = FLIGHT_DEFAULT_ALT_M + FLIGHT_ALT_WOBBLE_M * (2.0f * s * c);

    /* 航向归一到 0~360 度；倾斜角恒定，只有方向可配置 */
    heading = -theta * FLIGHT_RAD2DEG;
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    if (heading >= 360.0f) {
        heading -= 360.0f;
    }
    gFlightHeadingDeg = heading;
    gFlightBankDeg    = FLIGHT_BANK_SIGN * FLIGHT_DEFAULT_BANK_DEG;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  复位相位并算出第一帧输出
  */
void Flight_Init(void)
{
    sPhase   = 0.0f;
    sTickAcc = 0u;
    _FlightApply();
}

/**
  * @brief  推进一个调用节拍；暂停时保持上一帧输出，轨迹不再增长
  */
void Flight_Update(void)
{
    float periodMs;

    if (++sTickAcc < (uint32_t)FLIGHT_UPDATE_MS) {
        return;
    }
    sTickAcc = 0u;

    if (gFlightEnable == 0u) {
        return;
    }

    periodMs = _FlightPeriod();
    sPhase  += (float)FLIGHT_UPDATE_MS / periodMs;
    while (sPhase >= 1.0f) {
        sPhase -= 1.0f;
    }

    _FlightApply();
}
