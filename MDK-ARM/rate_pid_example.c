/**
  ******************************************************************************
  * @file    rate_pid_example.c
  * @brief   升温速率PID控制器使用示例
  *          本文件演示如何配置和使用升温速率PID控制器
  *          
  *          核心特性：微分先行PID（Derivative-on-Measurement）
  *          - 微分项只对测量值（当前温度）进行微分
  *          - 避免目标温度变化时对微分项造成冲击
  *          - 防止运行过程中修改目标温度引起的积分饱和
  ******************************************************************************
  * 
  * 使用说明:
  * 1. 复制本文件中的回调函数实现到您的项目中
  * 2. 根据实际硬件修改回调函数内容
  * 3. 调整PID参数以匹配您的系统特性
  * 4. 在定时任务中调用RatePID_Calculate函数
  *
  * 微分先行优势:
  * - 客户在运行过程中修改目标温度时，不会引起输出冲击
  * - 避免积分饱和现象，系统响应更平稳
  * - 减少超调，提高控制精度
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "rate_pid.h"
#include <stdio.h>

/* 示例：全局控制器实例 */
static RatePID_Controller_t g_heating_controller;

/**
  * @brief  示例：获取系统时间戳回调函数
  * @retval 当前时间（秒）
  * 
  * 移植说明:
  * - STM32 HAL库可使用: HAL_GetTick() / 1000.0f
  * - FreeRTOS可使用: xTaskGetTickCount() / configTICK_RATE_HZ
  * - 其他系统请使用对应的毫秒/秒计数函数
  */
static float Example_GetTimestamp(void)
{
    /* 示例：使用HAL_GetTick()获取毫秒时间戳，转换为秒 */
    /* 实际使用时请取消注释并修改为您的系统时间获取函数 */
    // return HAL_GetTick() / 1000.0f;
    
    /* 临时示例返回值 */
    return 0.0f;
}

/**
  * @brief  示例：设置输出功率回调函数
  * @param  output: 输出百分比 (0-100%)
  * @param  user_data: 用户自定义数据指针
  * 
  * 移植说明:
  * - 将output值映射到PWM占空比
  * - 或通过继电器控制加热器的通断时间
  * - 例如：output=50表示50%占空比的PWM信号
  */
static void Example_SetOutput(float output, void *user_data)
{
    /* 示例1：PWM控制方式 */
    /*
    uint16_t pwm_value = (uint16_t)(output * PWM_PERIOD / 100.0f);
    __HAL_TIM_SET_COMPARE(&htim, TIM_CHANNEL_1, pwm_value);
    */
    
    /* 示例2：时间比例控制方式（固态继电器） */
    /*
    if (output > 0) {
        // 根据output计算导通时间
        // 在定时器中断中实现通断控制
    }
    */
    
    /* 示例3：模拟量输出（DAC） */
    /*
    uint16_t dac_value = (uint16_t)(output * 4095 / 100.0f);
    HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_value);
    */
    
    /* 防止未使用参数警告 */
    (void)output;
    (void)user_data;
    
    /* 调试输出 */
    printf("Heating Output: %.1f%%\r\n", output);
}

/**
  * @brief  示例：调试打印回调函数
  * @param  controller: 控制器指针
  * @param  user_data: 用户自定义数据指针
  * 
  * 移植说明:
  * - 可使用printf、UART发送、LCD显示等方式
  * - 建议打印频率不要太快，避免影响系统性能
  */
static void Example_DebugPrint(void *controller, void *user_data)
{
    RatePID_Controller_t *ctrl = (RatePID_Controller_t *)controller;
    RatePID_Status_t status;
    
    if (ctrl == NULL) {
        return;
    }
    
    /* 获取状态信息 */
    RatePID_GetStatus(ctrl, &status);
    
    /* 打印调试信息 */
    printf("=== Rate PID Status ===\r\n");
    printf("State: %d\r\n", status.state);
    printf("Current Temp: %.2f °C\r\n", status.current_temp);
    printf("Target Temp: %.2f °C\r\n", status.target_temp);
    printf("Temp Error: %.2f °C\r\n", status.temp_error);
    printf("Actual Rate: %.2f °C/s\r\n", status.actual_rate);
    printf("Target Rate: %.2f °C/s\r\n", status.target_rate);
    printf("Rate Error: %.2f °C/s\r\n", status.rate_error);
    printf("Output: %.1f %%\r\n", status.output);
    printf("Temp PID Integral: %.2f\r\n", status.temp_pid_integral);
    printf("Rate PID Integral: %.2f\r\n", status.rate_pid_integral);
    printf("========================\r\n");
    
    /* 防止未使用参数警告 */
    (void)user_data;
}

/**
  * @brief  示例：初始化升温速率PID控制器
  * 
  * 配置说明:
  * 1. 温度PID参数：用于控制温度误差
  *    - Kp: 比例系数，响应速度
  *    - Ki: 积分系数，消除稳态误差
  *    - Kd: 微分系数，抑制超调
  * 
  * 2. 速率PID参数：用于限制升温速率
  *    - Kp: 速率偏差的比例响应
  *    - Ki: 速率偏差的积分响应
  *    - Kd: 通常可以设为0或较小值
  * 
  * 3. 控制参数：
  *    - sample_time: 采样周期，建议0.1-1秒
  *    - temp_deadband: 温度死区，通常0.5-2度
  *    - rate_filter_alpha: 速率滤波系数，0.1-0.5
  *    - rate_control_weight: 速率控制权重，0.5-1.0
  *    - output_rate_limit: 输出变化率限制，5-20%/s
  */
void Example_RatePID_Init(void)
{
    RatePID_Config_t config;
    
    /* 清零配置结构体 */
    memset(&config, 0, sizeof(RatePID_Config_t));
    
    /* ========== 温度PID参数配置 ========== */
    /* 根据实际系统特性调整这些参数 */
    config.temp_pid_params.kp = 2.0f;              /* 比例系数 */
    config.temp_pid_params.ki = 0.5f;              /* 积分系数 */
    config.temp_pid_params.kd = 0.1f;              /* 微分系数 */
    config.temp_pid_params.integral_limit = 50.0f; /* 积分限幅 */
    config.temp_pid_params.output_max = 100.0f;    /* 输出上限 */
    config.temp_pid_params.output_min = 0.0f;      /* 输出下限 */
    config.temp_pid_params.delta_output_max = 10.0f;
    config.temp_pid_params.delta_output_min = -10.0f;
    config.temp_pid_params.anti_windup = 1;        /* 启用抗积分饱和 */
    
    /* ========== 升温速率PID参数配置 ========== */
    /* 速率PID通常在升温过快时起作用，参数可以相对较大 */
    config.rate_pid_params.kp = 5.0f;              /* 比例系数（较大以快速响应） */
    config.rate_pid_params.ki = 1.0f;              /* 积分系数 */
    config.rate_pid_params.kd = 0.0f;              /* 微分系数 */
    config.rate_pid_params.integral_limit = 30.0f; /* 积分限幅 */
    config.rate_pid_params.output_max = 100.0f;    /* 输出上限 */
    config.rate_pid_params.output_min = 0.0f;      /* 输出下限 */
    config.rate_pid_params.delta_output_max = 10.0f;
    config.rate_pid_params.delta_output_min = -10.0f;
    config.rate_pid_params.anti_windup = 1;        /* 启用抗积分饱和 */
    
    /* ========== 控制参数配置 ========== */
    config.sample_time = 0.5f;             /* 采样周期：0.5秒 */
    config.temp_deadband = 1.0f;           /* 温度死区：1度 */
    config.rate_filter_alpha = 0.3f;       /* 速率滤波系数：0.3 */
    config.rate_control_weight = 0.8f;     /* 速率控制权重：0.8 */
    config.output_rate_limit = 10.0f;      /* 输出变化率限制：10%/秒 */
    
    /* ========== 回调函数配置 ========== */
    config.get_timestamp_cb = Example_GetTimestamp;
    config.set_output_cb = Example_SetOutput;
    config.debug_print_cb = Example_DebugPrint;
    config.user_data = NULL;               /* 可设置自定义数据指针 */
    
    /* ========== 初始化控制器 ========== */
    RatePID_Init(&g_heating_controller, &config);
    
    printf("Rate PID Controller Initialized\r\n");
}

/**
  * @brief  示例：启动升温控制
  * @param  target_temp: 目标温度（°C）
  * @param  target_rate: 目标升温速率（°C/秒）
  * 
  * 使用示例:
  * - 从室温加热到120°C，升温速率限制在2°C/秒
  *   Example_RatePID_Start(120.0f, 2.0f);
  * 
  * - 快速加热到80°C，升温速率限制在5°C/秒
  *   Example_RatePID_Start(80.0f, 5.0f);
  */
void Example_RatePID_Start(float target_temp, float target_rate)
{
    RatePID_SetTarget(&g_heating_controller, target_temp, target_rate);
    printf("Start Heating: Target=%.1f°C, Rate=%.2f°C/s\r\n", target_temp, target_rate);
}

/**
  * @brief  示例：停止升温控制
  */
void Example_RatePID_Stop(void)
{
    RatePID_Stop(&g_heating_controller);
    printf("Heating Stopped\r\n");
}

/**
  * @brief  示例：定时调用此函数执行PID计算
  * @param  current_temp: 当前温度（°C）
  * @retval 输出功率（0-100%）
  * 
  * 调用方式:
  * 1. 在定时器中断中调用（推荐）
  * 2. 在RTOS任务中周期性调用
  * 3. 在主循环中配合延时调用
  * 
  * 建议调用周期与config.sample_time一致
  */
float Example_RatePID_Update(float current_temp)
{
    return RatePID_Calculate(&g_heating_controller, current_temp);
}

/**
  * @brief  示例：在FreeRTOS任务中使用
  * 
  * 使用示例代码:
  * 
  * void HeatingTask(void *argument)
  * {
  *     float current_temp;
  *     float output;
  *     
  *     // 初始化控制器
  *     Example_RatePID_Init();
  *     
  *     // 启动升温：目标120°C，速率2°C/s
  *     Example_RatePID_Start(120.0f, 2.0f);
  *     
  *     while (1) {
  *         // 读取温度传感器
  *         current_temp = ReadTemperature();
  *         
  *         // 执行PID计算
  *         output = Example_RatePID_Update(current_temp);
  *         
  *         // 延时到下一个采样周期
  *         osDelay(pdMS_TO_TICKS(500));  // 500ms
  *     }
  * }
  */

/**
  * @brief  示例：参数整定建议
  * 
  * 温度PID参数整定步骤:
  * 1. 先将Ki和Kd设为0，只使用Kp
  * 2. 逐渐增大Kp，直到系统开始 oscillation（振荡）
  * 3. 将Kp设置为振荡值的60%
  * 4. 逐渐增大Ki，直到稳态误差消除
  * 5. 如果有超调，适当增大Kd
  * 
  * 速率PID参数整定步骤:
  * 1. 先将Ki和Kd设为0
  * 2. 设置较大的Kp（10-20），确保快速响应速率偏差
  * 3. 如果需要，适当增加Ki消除稳态速率误差
  * 4. Kd通常可以设为0
  * 
  * 常见系统参考参数:
  * 
  * 小功率加热系统（<1kW）:
  *   温度PID: Kp=3.0, Ki=0.8, Kd=0.2
  *   速率PID: Kp=8.0, Ki=2.0, Kd=0
  *   升温速率: 1-3°C/s
  * 
  * 中功率加热系统（1-5kW）:
  *   温度PID: Kp=2.0, Ki=0.5, Kd=0.1
  *   速率PID: Kp=5.0, Ki=1.0, Kd=0
  *   升温速率: 2-5°C/s
  * 
  * 大功率加热系统（>5kW）:
  *   温度PID: Kp=1.5, Ki=0.3, Kd=0.05
  *   速率PID: Kp=3.0, Ki=0.5, Kd=0
  *   升温速率: 3-10°C/s
  */

/**
  * @brief  示例：常见问题及解决方案
  * 
  * 问题1：升温速率控制不精确
  * 解决：
  *   - 增大速率PID的Kp值
  *   - 减小rate_filter_alpha使滤波更强
  *   - 提高采样频率（减小sample_time）
  * 
  * 问题2：到达目标温度后超调过大
  * 解决：
  *   - 增大温度PID的Kd值
  *   - 减小temp_deadband
  *   - 增大rate_control_weight
  * 
  * 问题3：升温过程中输出波动大
  * 解决：
  *   - 减小温度PID的Kp值
  *   - 增大output_rate_limit的限制
  *   - 检查温度传感器是否有噪声
  * 
  * 问题4：升温速率过慢
  * 解决：
  *   - 检查加热功率是否足够
  *   - 增大目标升温速率
  *   - 减小速率PID的介入强度
  */
