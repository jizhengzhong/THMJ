/**
  ******************************************************************************
  * @file    rate_pid.h
  * @brief   升温速率PID控制程序头文件
  *          本程序实现了一个带有升温速率控制的PID算法
  *          通过函数指针封装，提高代码的可移植性和复用性
  *          
  *          核心特性：微分先行PID（Derivative-on-Measurement）
  *          - 微分项只对测量值（当前温度）进行微分
  *          - 避免目标温度变化时对微分项造成冲击
  *          - 防止运行过程中修改目标温度引起的积分饱和
  ******************************************************************************
  * @attention
  *
  * 设计思路:
  * 1. 传统PID控制只考虑当前温度与目标温度的偏差
  * 2. 本程序增加了升温速率控制，可以限制温度上升的速度
  * 3. 采用双环控制：外环为温度PID，内环为升温速率PID
  * 4. 通过函数指针回调机制，实现与硬件的解耦
  * 5. 采用微分先行PID，微分项只对测量值微分，避免设定值变化的冲击
  *
  * 控制策略:
  * - 当实际升温速率 > 设定升温速率时，减小输出功率
  * - 当实际升温速率 < 设定升温速率时，正常PID计算
  * - 到达目标温度后，切换到恒温PID控制
  *
  * 微分先行优势:
  * - 客户运行过程中修改目标温度时，不会引起微分项突变
  * - 避免积分饱和现象，系统响应更平稳
  * - 减少超调，提高控制精度
  *
  ******************************************************************************
  */

#ifndef __RATE_PID_H__
#define __RATE_PID_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>

/* 控制器状态枚举 */
typedef enum {
    RATE_PID_STATE_IDLE = 0,      /**< 空闲状态 */
    RATE_PID_STATE_RUNNING,       /**< 升温运行状态 */
    RATE_PID_STATE_HOLDING        /**< 恒温保持状态 */
} RatePID_State_t;

/* PID类型枚举 */
typedef enum {
    RATE_PID_TYPE_TEMP = 0,       /**< 温度PID */
    RATE_PID_TYPE_RATE            /**< 升温速率PID */
} RatePID_Type_t;

/* PID参数结构体 */
typedef struct {
    float kp;                     /**< 比例系数 */
    float ki;                     /**< 积分系数 */
    float kd;                     /**< 微分系数 */
    float integral_limit;         /**< 积分限幅值（抗积分饱和） */
    float output_max;             /**< 输出最大值 */
    float output_min;             /**< 输出最小值 */
    float delta_output_max;       /**< 增量输出最大值 */
    float delta_output_min;       /**< 增量输出最小值 */
    uint8_t anti_windup;          /**< 是否启用抗积分饱和 (0或1) */
} PID_Params_t;

/* PID状态结构体 */
typedef struct {
    float prop_output;            /**< 比例输出 */
    float int_output;             /**< 积分输出 */
    float diff_output;            /**< 微分输出 */
    float integral;               /**< 积分累积值 */
    float prev_error;             /**< 上次误差（仅用于积分项） */
    float prev_measurement;       /**< 上次测量值（用于微分先行） */
    float prev_prev_error;        /**< 上上次误差 */
} PID_State_t;

/* 控制器配置结构体 */
typedef struct {
    /* PID参数 */
    PID_Params_t temp_pid_params;     /**< 温度PID参数 */
    PID_Params_t rate_pid_params;     /**< 升温速率PID参数 */
    
    /* 控制参数 */
    float sample_time;                /**< 采样时间（秒） */
    float temp_deadband;              /**< 温度死区（度） */
    float rate_filter_alpha;          /**< 速率滤波系数（0-1，越小滤波越强） */
    float rate_control_weight;        /**< 速率控制权重（0-1） */
    float output_rate_limit;          /**< 输出变化率限制（%/秒） */
    
    /* 回调函数指针 */
    /**
      * @brief  获取时间戳回调函数
      * @retval 当前时间戳（秒）
      */
    float (*get_timestamp_cb)(void);
    
    /**
      * @brief  设置输出回调函数
      * @param  output: 输出值（0-100%）
      * @param  user_data: 用户自定义数据
      */
    void (*set_output_cb)(float output, void *user_data);
    
    /**
      * @brief  调试打印回调函数（可选）
      * @param  controller: 控制器指针
      * @param  user_data: 用户自定义数据
      */
    void (*debug_print_cb)(void *controller, void *user_data);
    
    /* 用户自定义数据 */
    void *user_data;                /**< 用户自定义数据指针 */
} RatePID_Config_t;

/* 控制器状态信息结构体 */
typedef struct {
    RatePID_State_t state;          /**< 当前状态 */
    float current_temp;             /**< 当前温度 */
    float target_temp;              /**< 目标温度 */
    float temp_error;               /**< 温度误差 */
    float actual_rate;              /**< 实际升温速率 */
    float target_rate;              /**< 目标升温速率 */
    float rate_error;               /**< 速率误差 */
    float output;                   /**< 当前输出 */
    float temp_pid_integral;        /**< 温度PID积分值 */
    float rate_pid_integral;        /**< 速率PID积分值 */
} RatePID_Status_t;

/* 升温速率PID控制器结构体 */
typedef struct {
    RatePID_Config_t config;        /**< 配置参数 */
    RatePID_State_t state;          /**< 当前状态 */
    
    PID_State_t temp_pid;           /**< 温度PID状态 */
    PID_State_t rate_pid;           /**< 升温速率PID状态 */
    
    float target_temperature;       /**< 目标温度 */
    float target_heating_rate;      /**< 目标升温速率（度/秒） */
    
    float current_temperature;      /**< 当前温度 */
    float prev_temperature;         /**< 上次温度 */
    float actual_heating_rate;      /**< 实际升温速率 */
    
    float current_output;           /**< 当前输出 */
    float last_output;              /**< 上次输出 */
    
    float last_timestamp;           /**< 上次时间戳 */
    float prev_timestamp;           /**< 上上次时间戳 */
} RatePID_Controller_t;

/* 函数声明 */

/**
  * @brief  升温速率PID控制器初始化
  * @param  ctrl: 控制器指针
  * @param  config: 配置参数指针
  * @retval 无
  */
void RatePID_Init(RatePID_Controller_t *ctrl, const RatePID_Config_t *config);

/**
  * @brief  设置目标温度和升温速率
  * @param  ctrl: 控制器指针
  * @param  target_temp: 目标温度
  * @param  target_rate: 目标升温速率 (度/秒)
  * @retval 无
  */
void RatePID_SetTarget(RatePID_Controller_t *ctrl, float target_temp, float target_rate);

/**
  * @brief  停止PID控制
  * @param  ctrl: 控制器指针
  * @retval 无
  */
void RatePID_Stop(RatePID_Controller_t *ctrl);

/**
  * @brief  重置PID控制器
  * @param  ctrl: 控制器指针
  * @retval 无
  */
void RatePID_Reset(RatePID_Controller_t *ctrl);

/**
  * @brief  升温速率PID主计算函数
  * @param  ctrl: 控制器指针
  * @param  current_temp: 当前温度
  * @retval 控制输出 (0-100%)
  */
float RatePID_Calculate(RatePID_Controller_t *ctrl, float current_temp);

/**
  * @brief  更新PID参数
  * @param  ctrl: 控制器指针
  * @param  pid_type: PID类型 (温度PID或速率PID)
  * @param  params: 新的PID参数
  * @retval 无
  */
void RatePID_UpdateParams(RatePID_Controller_t *ctrl, RatePID_Type_t pid_type,
                           const PID_Params_t *params);

/**
  * @brief  获取控制器状态信息
  * @param  ctrl: 控制器指针
  * @param  status: 状态结构体指针
  * @retval 无
  */
void RatePID_GetStatus(RatePID_Controller_t *ctrl, RatePID_Status_t *status);

/**
  * @brief  调试信息打印
  * @param  ctrl: 控制器指针
  * @retval 无
  */
void RatePID_PrintDebug(RatePID_Controller_t *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* __RATE_PID_H__ */
