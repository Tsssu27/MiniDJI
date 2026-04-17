#include "ui_render.h"
#include "oled.h"
#include "cmsis_os.h"
#include <stdio.h>

extern I2C_HandleTypeDef hi2c2;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern osMutexId_t I2C_MutexHandle;

#define MPU_ADDR     0xD0
#define ACCEL_XOUT_H 0x3B

static const int16_t sin_lut[181] = {
    0,2,3,5,7,9,10,12,14,16,17,19,21,22,24,26,28,29,31,33,
    34,36,37,39,41,42,44,45,47,48,50,51,53,54,56,57,58,60,61,63,
    64,65,67,68,69,71,72,73,74,75,77,78,79,80,81,82,83,84,85,86,
    87,88,89,90,91,92,93,93,94,95,96,96,97,97,98,98,99,99,100,100,
    100,100,100,100,100,100,99,99,98,98,97,97,96,96,95,94,93,93,92,91,
    90,89,88,87,86,85,84,83,82,81,80,79,78,77,75,74,73,72,71,69,
    68,67,65,64,63,61,60,58,57,56,54,53,51,50,48,47,45,44,42,41,
    39,37,36,34,33,31,29,28,26,24,22,21,19,17,16,14,12,10,9,7,
    5,3,2,0,-2,-3,-5,-7,-9,-10,-12,-14,-16,-17,-19,-21,-22,-24,-26,-28,
    -29
};

static const int16_t cos_lut[181] = {
    100,100,100,99,100,99,98,97,97,96,98,98,98,97,97,97,96,95,95,94,
    94,93,93,92,91,91,88,89,88,87,87,86,85,84,83,82,81,80,78,77,
    77,75,74,73,72,71,69,68,67,65,64,63,61,60,58,57,56,54,53,51,
    50,48,47,45,44,42,41,39,37,36,34,33,31,29,28,26,24,22,21,19,
    17,16,14,12,10,9,7,5,3,2,0,-2,-3,-5,-7,-9,-10,-12,-14,-16,
    -17,-19,-21,-22,-24,-26,-28,-29,-31,-33,-34,-36,-37,-39,-41,-42,-44,-45,-47,-48,
    -50,-51,-53,-54,-56,-57,-58,-60,-61,-63,-64,-65,-67,-68,-69,-71,-72,-73,-74,-75,
    -77,-78,-79,-80,-81,-82,-83,-84,-85,-86,-87,-88,-89,-90,-91,-92,-93,-93,-94,-95,
    -96,-96,-97,-97,-98,-98,-99,-99,-100,-100,-100,-100,-100,-100,-100,-100,-99,-99,-98,-98,
    -97
};

/* 共享角度，Servo任务写，OLED任务读 */
static volatile uint8_t g_angle_x = 90;
static volatile uint8_t g_angle_y = 90;
static volatile int32_t g_deg_x   = 0;
static volatile int32_t g_deg_y   = 0;

static uint8_t mpu_read_raw(int16_t *accx, int16_t *accy) {
    uint8_t reg = ACCEL_XOUT_H;
    uint8_t buf[4];
    if (HAL_I2C_Master_Transmit(&hi2c2, MPU_ADDR, &reg, 1, 10) != HAL_OK) return 0;
    if (HAL_I2C_Master_Receive(&hi2c2, MPU_ADDR, buf, 4, 10) != HAL_OK) return 0;
    *accx = (int16_t)((buf[0] << 8) | buf[1]);
    *accy = (int16_t)((buf[2] << 8) | buf[3]);
    return 1;
}

static void mpu_init(void) {
    uint8_t buf[2];
    buf[0] = 0x6B; buf[1] = 0x00;
    HAL_I2C_Master_Transmit(&hi2c2, MPU_ADDR, buf, 2, 10);
    buf[0] = 0x1C; buf[1] = 0x00;
    HAL_I2C_Master_Transmit(&hi2c2, MPU_ADDR, buf, 2, 10);
}

static void servo_set(uint8_t angle_x, uint8_t angle_y) {
    static uint8_t lx = 255, ly = 255;
    if (lx == 255 || (int8_t)(angle_x - lx) >= 2 || (int8_t)(angle_x - lx) <= -2) {
        lx = angle_x;
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 500 + (uint16_t)angle_x * 2000 / 180);
    }
    if (ly == 255 || (int8_t)(angle_y - ly) >= 2 || (int8_t)(angle_y - ly) <= -2) {
        ly = angle_y;
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 500 + (uint16_t)angle_y * 2000 / 180);
    }
}

/* 高优先级：MPU读取 + 舵机控制，10ms周期 */
void Servo_Task_Entry(void *argument) {
    osMutexAcquire(I2C_MutexHandle, osWaitForever);
    mpu_init();
    osMutexRelease(I2C_MutexHandle);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

    static int32_t fx = 0, fy = 0;
    for (;;) {
        int16_t accx = 0, accy = 0;
        osMutexAcquire(I2C_MutexHandle, osWaitForever);
        mpu_read_raw(&accx, &accy);
        osMutexRelease(I2C_MutexHandle);

        int32_t dx = accx - fx; if (dx < 0) dx = -dx;
        int32_t dy = accy - fy; if (dy < 0) dy = -dy;
        uint8_t sx = (dx > 2000) ? 1 : (dx > 500) ? 2 : 3;
        uint8_t sy = (dy > 2000) ? 1 : (dy > 500) ? 2 : 3;
        fx = fx - (fx >> sx) + ((int32_t)accx >> sx);
        fy = fy - (fy >> sy) + ((int32_t)accy >> sy);

        int32_t deg_x = fx * 90 / 16384;
        int32_t deg_y = fy * 90 / 16384;
        uint8_t ax = (uint8_t)(deg_x + 90);
        uint8_t ay = (uint8_t)(deg_y + 90);

        g_deg_x = deg_x; g_angle_x = ax;
        g_deg_y = deg_y; g_angle_y = ay;
        servo_set(ax, ay);

        osDelay(10);
    }
}

#define CX 64
#define CY 56
#define R  24

static void draw_scene(uint8_t angle) {
    OLED_ClearFB();
    for (uint8_t a = 0; a <= 180; a += 5) {
        int16_t x = CX + (int16_t)(R * cos_lut[a] / 100);
        int16_t y = CY - (int16_t)(R * sin_lut[a] / 100);
        if (x >= 0 && x < 128 && y >= 0 && y < 64)
            OLED_DrawPixel((uint8_t)x, (uint8_t)y, 1);
    }
    uint8_t a = angle > 180 ? 180 : angle;
    int16_t ex = CX + (int16_t)(R * cos_lut[a] / 100);
    int16_t ey = CY - (int16_t)(R * sin_lut[a] / 100);
    OLED_DrawLine(CX, CY, (uint8_t)ex, (uint8_t)ey);
    OLED_DrawPixel(CX, CY, 1);
    OLED_DrawPixel(CX+1, CY, 1);
    OLED_DrawPixel(CX, CY+1, 1);
}

/* 低优先级：OLED显示，50ms周期 */
void UI_Render_Task_Entry(void *argument) {
    osMutexAcquire(I2C_MutexHandle, osWaitForever);
    OLED_Init();
    osMutexRelease(I2C_MutexHandle);

    char buf[16];
    for (;;) {
        uint8_t ax = g_angle_x, ay = g_angle_y;
        int32_t dx = g_deg_x,   dy = g_deg_y;

        osMutexAcquire(I2C_MutexHandle, osWaitForever);
        draw_scene(ax);
        OLED_Flush();
        snprintf(buf, sizeof(buf), "X:%4d Y:%4d  ", (int)dx, (int)dy);
        OLED_ShowString(0, 7, buf);
        osMutexRelease(I2C_MutexHandle);

        osDelay(50);
    }
}
