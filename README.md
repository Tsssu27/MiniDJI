# Cyber Sentinel v3.0 — 两轴云台

STM32F103C8T6 + FreeRTOS 驱动的两轴稳定云台，MPU6050 姿态感知，双 SG90 舵机控制，OLED 实时显示。

## 硬件

| 模块 | 引脚 |
|------|------|
| MPU6050 | I2C2: PB10(SCL), PB11(SDA) |
| 舵机 X轴 | TIM2_CH1: PA0 |
| 舵机 Y轴 | TIM3_CH1: PA6 |
| OLED SSD1306 | I2C2: PB10(SCL), PB11(SDA) |

## 功能

- MPU6050 AccX/AccY → 双轴倾斜角实时读取
- 自适应 EMA 滤波（大幅运动快速响应，微小抖动平滑过滤）
- 死区控制（±2°），消除舵机抖动
- OLED 显示圆弧指针动画 + X/Y 角度数值
- FreeRTOS 双任务架构：Servo_Task(10ms) 与 UI_Task(50ms) 解耦

## 软件架构

```
Servo_Task (prio Normal, 10ms)
  └─ 读 MPU6050 AccX+AccY
  └─ 自适应EMA滤波
  └─ 更新 TIM2/TIM3 PWM

UI_Render_Task (prio BelowNormal, 50ms)
  └─ 读共享变量 g_angle_x/y
  └─ OLED 帧缓冲绘图 + Flush
```

## 编译环境

- STM32CubeIDE 1.16.1
- HAL + FreeRTOS (CMSIS-RTOS v2)
- arm-none-eabi-gcc 12.3
