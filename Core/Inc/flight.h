/**
  ******************************************************************************
  * @file    flight.h
  * @brief   飞机盘旋飞行的姿态与位置模拟，供上位机姿态节点演示 姿态+轨迹
  ******************************************************************************
  * 输出量（全局非 static 变量，上位机可从 .axf 符号表按名字选到并周期采样）：
  *   gFlightHeadingDeg : 航向角，0~360 度
  *   gFlightBankDeg    : 倾斜角，-90~90 度（左倾为正）
  *   gFlightPosX       : 世界坐标 X（水平）
  *   gFlightPosY       : 世界坐标 Y（高度，向上）
  *   gFlightPosZ       : 世界坐标 Z（水平）
  *
  * 上位机姿态节点的接线约定（输入模式：欧拉角；角度单位：度）：
  *   位置端口 x / y / z  <- gFlightPosX / gFlightPosY / gFlightPosZ
  *   欧拉角端口 pitch    <- gFlightHeadingDeg
  *   欧拉角端口 yaw      <- gFlightBankDeg
  *   欧拉角端口 roll     不接线（恒为 0）
  *
  * 航向接 pitch 的原因：上位机三维舞台是 Y 轴向上，绕竖直轴的转向就是绕 Y 轴的
  * 旋转；而姿态节点把 roll / pitch / yaw 分别当作绕世界 X / Y / Z 轴的旋转，
  * 并按 先绕 Z、再绕 Y、最后绕 X 的顺序合成。
  * roll 端口之所以留空：X 轴旋转排在最后一步，航向一旦转过 90 度，接在该端口的
  * 俯仰角就会变成绕世界 X 轴的翻滚，视觉上是错的；本夹具只做水平盘旋，不需要它。
  *
  * 运行时可写参数（可在上位机的输入节点里直接写）：
  *   gFlightEnable   : 0 暂停（保持上一帧输出）/ 1 运行，默认 1
  *   gFlightPeriodMs : 盘旋一圈的时长（毫秒），默认 12000
  *   gFlightRadius   : 盘旋半径（世界单位），默认 2.0
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __FLIGHT_H
#define __FLIGHT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/* Flight_Update() 的调用周期（毫秒）：主循环按此周期调用，内部按毫秒分频 */
#define FLIGHT_UPDATE_MS            1

/* 盘旋几何与节奏的默认值 */
#define FLIGHT_DEFAULT_PERIOD_MS    12000.0f    /* 一圈 12 秒，地速约 1 单位/秒 */
#define FLIGHT_DEFAULT_RADIUS       2.0f        /* 盘旋半径（世界单位） */
#define FLIGHT_DEFAULT_ALT_M        1.2f        /* 盘旋基准高度（世界单位） */
#define FLIGHT_DEFAULT_BANK_DEG     20.0f       /* 倾斜角（度） */
#define FLIGHT_ALT_WOBBLE_M         0.25f       /* 高度起伏峰值，周期为半圈 */
#define FLIGHT_BANK_SIGN            (+1.0f)     /* 倾斜方向：+1 左倾，-1 右倾 */

/* Exported variables --------------------------------------------------------*/

/* 姿态与位置输出：供上位机采样 */
extern volatile float gFlightHeadingDeg;
extern volatile float gFlightBankDeg;
extern volatile float gFlightPosX;
extern volatile float gFlightPosY;
extern volatile float gFlightPosZ;

/* 运行时可写参数 */
extern volatile uint32_t gFlightEnable;
extern volatile float gFlightPeriodMs;
extern volatile float gFlightRadius;

/* Exported functions --------------------------------------------------------*/

/* 复位相位并算出第一帧输出；放在外设初始化之后、进入主循环之前调用 */
void Flight_Init(void);

/* 按 FLIGHT_UPDATE_MS 周期调用一次，推进相位并刷新输出 */
void Flight_Update(void);

#ifdef __cplusplus
}
#endif

#endif /* __FLIGHT_H */
