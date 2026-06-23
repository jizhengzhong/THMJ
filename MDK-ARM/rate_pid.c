/**
  ******************************************************************************
  * @file    rate_pid.c
  * @brief   升温速率PID控制程序实现文件
  *          本程序实现了一个带有升温速率控制的PID算法
  *          通过函数指针封装，提高代码的可移植性和复用性
  ******************************************************************************
  * @attention
  *
  * 设计思路:
  * 1. 传统PID控制只考虑当前温度与目标温度的偏差
  * 2. 本程序增加了升温速率控制，可以限制温度上升的速度
  * 3. 采用双环控制：外环为温度PID，内环为升温速率PID
  * 4. 通过函数指针回调机制，实现与硬件的解耦
  *
  * 控制策略:
  * - 当实际升温速率 > 设定升温速率时，减小输出功率
  * - 当实际升温速率 < 设定升温速率时，正常PID计算
  * - 到达目标温度后，切换到恒温PID控制
  *
  * 移植说明:
  * 1. 实现get_timestamp_cb回调函数，返回系统时间（秒）
  * 2. 实现set_output_cb回调函数，控制加热器功率（0-100%）
  * 3. 可选实现debug_print_cb回调函数，用于调试信息输出
  * 4. 根据实际系统调整PID参数和控制参数
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "rate_pid.h"
#include <string.h>
#include <math.h>

/**
  * @brief  升温速率PID控制器初始化
  * @param  ctrl: 控制器指针
  * @param  config: 配置参数指针
  * @retval 无
  */
void RatePID_Init(RatePID_Controller_t *ctrl, const RatePID_Config_t *config)
{
    /* 检查参数有效性 */
    if (ctrl == NULL || config == NULL) {
        return;
    }
    
    /* 清空控制器结构体 */
    memset(ctrl, 0, sizeof(RatePID_Controller_t));
    
    /* 复制配置参数 */
    ctrl->config = *config;
    
    /* 初始化状态 */
    ctrl->state = RATE_PID_STATE_IDLE;
    ctrl->last_output = 0.0f;
    
    /* 初始化时间戳 */
    if (ctrl->config.get_timestamp_cb != NULL) {
        ctrl->last_timestamp = ctrl->config.get_timestamp_cb();
        ctrl->prev_timestamp = ctrl->last_timestamp;
    }
    
    /* 初始化PID状态（微分先行需要初始化测量值历史） */
    /* prev_measurement初始化为0，第一次计算时会产生一个初始微分值 */
    /* 这是正常的，后续会迅速稳定 */
    ctrl->temp_pid.prev_measurement = 0.0f;
    ctrl->rate_pid.prev_measurement = 0.0f;
}

/**
  * @brief  设置目标温度和升温速率
  * @param  ctrl: 控制器指针
  * @param  target_temp: 目标温度
  * @param  target_rate: 目标升温速率 (度/秒)
  * @retval 无
  */
void RatePID_SetTarget(RatePID_Controller_t *ctrl, float target_temp, float target_rate)
{
    /* 检查参数有效性 */
    if (ctrl == NULL) {
        return;
    }
    
    /* 设置目标值 */
    ctrl->target_temperature = target_temp;
    ctrl->target_heating_rate = target_rate;
    
    /* 重置积分项，避免历史数据影响 */
    ctrl->temp_pid.integral = 0.0f;
    ctrl->rate_pid.integral = 0.0f;
    
    /* 切换状态到运行 */
    ctrl->state = RATE_PID_STATE_RUNNING;
}

/**
  * @brief  停止PID控制
  * @param  ctrl: 控制器指针
  * @retval 无
  */
void RatePID_Stop(RatePID_Controller_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }
    
    /* 设置状态为空闲 */
    ctrl->state = RATE_PID_STATE_IDLE;
    ctrl->last_output = 0.0f;
    
    /* 调用输出回调，关闭加热 */
    if (ctrl->config.set_output_cb != NULL) {
        ctrl->config.set_output_cb(0.0f, ctrl->config.user_data);
    }
}

/**
  * @brief  重置PID控制器
  * @param  ctrl: 控制器指针
  * @retval 无
  */
void RatePID_Reset(RatePID_Controller_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }
    
    /* 重置温度PID */
    ctrl->temp_pid.integral = 0.0f;
    ctrl->temp_pid.prev_error = 0.0f;
    ctrl->temp_pid.diff_output = 0.0f;
    ctrl->temp_pid.prev_measurement = 0.0f;  /* 重置测量值历史（微分先行） */
    
    /* 重置速率PID */
    ctrl->rate_pid.integral = 0.0f;
    ctrl->rate_pid.prev_error = 0.0f;
    ctrl->rate_pid.diff_output = 0.0f;
    ctrl->rate_pid.prev_measurement = 0.0f;  /* 重置测量值历史（微分先行） */
    
    /* 重置历史数据 */
    ctrl->prev_temperature = 0.0f;
    ctrl->actual_heating_rate = 0.0f;
    ctrl->last_output = 0.0f;
}

/**
  * @brief  位置式PID计算（微分先行 + 抗积分饱和）
  * @param  pid: PID状态结构体指针
  * @param  error: 当前误差（目标值 - 测量值）
  * @param  measurement: 当前测量值（用于微分先行）
  * @param  dt: 时间间隔（秒）
  * @param  params: PID参数指针
  * @retval PID输出值
  * 
  * 算法说明:
  * 微分先行PID（Derivative-on-Measurement）:
  * - 比例项: P = Kp * e(k)          [基于误差]
  * - 积分项: I = Ki * ∫e(t)dt       [基于误差]
  * - 微分项: D = -Kd * dy(k)/dt     [仅对测量值微分，负号表示负反馈]
  * 
  * 传统PID的问题:
  * - 微分项使用误差微分: D = Kd * de(k)/dt
  * - 当目标温度突变时，误差突变，导致微分项产生巨大冲击
  * - 可能引起积分饱和和系统振荡
  * 
  * 微分先行的优势:
  * - 微分项只对测量值（当前温度）进行微分: D = -Kd * dy(k)/dt
  * - 目标温度变化时，不会影响微分项
  * - 避免设定值变化引起的系统冲击
  * - 客户运行过程中修改目标温度时，系统响应更平稳
  * 
  * 抗积分饱和:
  * - 当输出饱和时停止积分累积，防止积分项过大导致超调
  */
static float PID_Positional_Calculate(PID_State_t *pid, float error, float measurement, 
                                       float dt, const PID_Params_t *params)
{
    float output;
    float measurement_derivative;
    
    /* 检查参数有效性 */
    if (pid == NULL || params == NULL || dt <= 0.0f) {
        return 0.0f;
    }
    
    /* ========== 比例项: P = Kp * e(k) ========== */
    /* 比例项基于误差，对目标值和测量值都有响应 */
    pid->prop_output = params->kp * error;
    
    /* ========== 积分项: I = Ki * ∫e(t)dt ========== */
    if (params->anti_windup) {
        /* 抗积分饱和策略：只在输出未饱和时累积积分 */
        /* 当输出未达上限或误差为负时，允许积分累积 */
        if ((pid->integral < params->integral_limit) || (error < 0)) {
            pid->integral += error * dt;
        }
        /* 当输出未达下限或误差为正时，允许积分累积 */
        if ((pid->integral > -params->integral_limit) || (error > 0)) {
            pid->integral += error * dt;
        }
    } else {
        /* 不使用抗积分饱和，直接累积 */
        pid->integral += error * dt;
    }
    
    /* 限制积分项范围 */
    if (pid->integral > params->integral_limit) {
        pid->integral = params->integral_limit;
    } else if (pid->integral < -params->integral_limit) {
        pid->integral = -params->integral_limit;
    }
    
    pid->int_output = params->ki * pid->integral;
    
    /* ========== 微分项（微分先行）: D = -Kd * dy(k)/dt ========== */
    /* 关键改进：微分项只对测量值进行微分，不使用误差微分 */
    /* 
     * 传统PID: D = Kd * (e(k) - e(k-1)) / dt
     *        = Kd * ((SP - PV(k)) - (SP - PV(k-1))) / dt
     *        = Kd * (PV(k-1) - PV(k)) / dt
     * 
     * 微分先行: D = -Kd * (PV(k) - PV(k-1)) / dt
     * 
     * 优势：目标温度SP变化时，不会影响微分项
     */
    if (dt > 0.0f) {
        /* 计算测量值的微分（变化率） */
        measurement_derivative = (measurement - pid->prev_measurement) / dt;
        
        /* 微分项：负号表示负反馈，温度升高时减小输出 */
        pid->diff_output = -params->kd * measurement_derivative;
    }
    
    /* 更新历史数据 */
    pid->prev_measurement = measurement;  /* 保存当前测量值，用于下次微分计算 */
    pid->prev_error = error;              /* 保存当前误差，用于积分项 */
    
    /* ========== 计算总输出: u(k) = P + I + D ========== */
    output = pid->prop_output + pid->int_output + pid->diff_output;
    
    /* 输出限幅 */
    if (output > params->output_max) {
        output = params->output_max;
    } else if (output < params->output_min) {
        output = params->output_min;
    }
    
    return output;
}

/**
  * @brief  计算实际升温速率
  * @param  ctrl: 控制器指针
  * @param  current_temp: 当前温度
  * @param  dt: 时间间隔（秒）
  * @retval 实际升温速率 (度/秒)
  * 
  * 算法说明:
  * 1. 基本公式: rate = (T(k) - T(k-1)) / dt
  * 2. 使用一阶低通滤波减少噪声影响: rate_filtered = α*rate + (1-α)*rate_prev
  */
static float Calculate_Heating_Rate(RatePID_Controller_t *ctrl, float current_temp, float dt)
{
    float rate;
    
    /* 检查参数有效性 */
    if (ctrl == NULL || dt <= 0.0f) {
        return 0.0f;
    }
    
    /* 计算升温速率: rate = ΔT / Δt */
    rate = (current_temp - ctrl->prev_temperature) / dt;
    
    /* 速率滤波（一阶低通滤波） */
    /* 滤波系数α越大，响应越快但噪声越大；α越小，响应越慢但噪声越小 */
    if (ctrl->config.rate_filter_alpha > 0.0f && ctrl->config.rate_filter_alpha < 1.0f) {
        rate = ctrl->config.rate_filter_alpha * rate + 
               (1.0f - ctrl->config.rate_filter_alpha) * ctrl->actual_heating_rate;
    }
    
    return rate;
}

/**
  * @brief  升温速率PID主计算函数
  * @param  ctrl: 控制器指针
  * @param  current_temp: 当前温度
  * @retval 控制输出 (0-100%)
  * 
  * 控制逻辑:
  * 1. 升温阶段（RUNNING状态）：
  *    - 外环：温度PID计算基础输出
  *    - 内环：升温速率PID在升温过快时介入，降低输出
  *    - 最终输出 = 温度PID输出 - 速率PID输出 × 权重
  * 
  * 2. 恒温阶段（HOLDING状态）：
  *    - 仅使用温度PID控制
  *    - 维持在目标温度附近
  * 
  * 3. 输出变化率限制：
  *    - 防止输出突变，保护加热设备
  *    - 限制每秒最大变化百分比
  */
float RatePID_Calculate(RatePID_Controller_t *ctrl, float current_temp)
{
    float temp_error, rate_error;
    float temp_output, rate_output, final_output;
    float dt = 0.0f;
    float current_time;
    
    /* 检查参数有效性 */
    if (ctrl == NULL) {
        return 0.0f;
    }
    
    /* 检查控制器状态 */
    if (ctrl->state != RATE_PID_STATE_RUNNING && ctrl->state != RATE_PID_STATE_HOLDING) {
        return ctrl->last_output;
    }
    
    /* 检查时间戳回调函数 */
    if (ctrl->config.get_timestamp_cb == NULL) {
        return ctrl->last_output;
    }
    
    /* 获取当前时间戳 */
    current_time = ctrl->config.get_timestamp_cb();
    dt = current_time - ctrl->last_timestamp;
    
    /* 防止时间异常（负值或过大） */
    if (dt <= 0.0f || dt > 10.0f) {
        dt = ctrl->config.sample_time;
    }
    
    /* 更新时间戳 */
    ctrl->last_timestamp = current_time;
    
    /* 更新当前温度 */
    ctrl->current_temperature = current_temp;
    
    /* 计算实际升温速率 */
    ctrl->actual_heating_rate = Calculate_Heating_Rate(ctrl, current_temp, dt);
    
    /* 保存当前温度作为下次计算的历史值 */
    ctrl->prev_temperature = current_temp;
    ctrl->prev_timestamp = current_time;
    
    /* 计算温度误差 */
    temp_error = ctrl->target_temperature - current_temp;
    
    /* 温度死区判断 */
    /* 当温度误差小于死区时，认为已到达目标温度，切换到恒温控制 */
    if (fabsf(temp_error) < ctrl->config.temp_deadband) {
        ctrl->state = RATE_PID_STATE_HOLDING;
    }
    
    /* 根据状态选择控制策略 */
    if (ctrl->state == RATE_PID_STATE_RUNNING) {
        /* 升温阶段：双环控制 */
        
        /* 外环：温度PID计算（微分先行） */
        /* 关键改进：传入current_temp作为测量值，用于微分先行计算 */
        temp_output = PID_Positional_Calculate(&ctrl->temp_pid, temp_error, current_temp, dt,
                                                &ctrl->config.temp_pid_params);
        
        /* 内环：升温速率PID计算（微分先行） */
        rate_error = ctrl->target_heating_rate - ctrl->actual_heating_rate;
        
        /* 只有在升温过快时才介入速率控制 */
        if (ctrl->actual_heating_rate > ctrl->target_heating_rate) {
            /* 计算速率PID输出（使用实际升温速率作为测量值） */
            rate_output = PID_Positional_Calculate(&ctrl->rate_pid, rate_error, 
                                                    ctrl->actual_heating_rate, dt,
                                                    &ctrl->config.rate_pid_params);
            
            /* 速率控制优先：如果升温过快，降低输出 */
            /* rate_control_weight控制速率控制的强度 */
            final_output = temp_output - rate_output * ctrl->config.rate_control_weight;
        } else {
            /* 升温未超标，使用温度PID输出 */
            final_output = temp_output;
        }
        
    } else if (ctrl->state == RATE_PID_STATE_HOLDING) {
        /* 恒温阶段：只用温度PID（微分先行） */
        final_output = PID_Positional_Calculate(&ctrl->temp_pid, temp_error, current_temp, dt,
                                                 &ctrl->config.temp_pid_params);
    } else {
        /* 其他状态，无输出 */
        final_output = 0.0f;
    }
    
    /* 输出变化率限制 */
    /* 防止输出突变，保护加热设备 */
    if (ctrl->config.output_rate_limit > 0.0f) {
        float max_change = ctrl->config.output_rate_limit * dt;
        float output_change = final_output - ctrl->last_output;
        
        if (output_change > max_change) {
            /* 输出增加过快，限制增加量 */
            final_output = ctrl->last_output + max_change;
        } else if (output_change < -max_change) {
            /* 输出减少过快，限制减少量 */
            final_output = ctrl->last_output - max_change;
        }
    }
    
    /* 输出限幅 (0-100%) */
    if (final_output > 100.0f) {
        final_output = 100.0f;
    } else if (final_output < 0.0f) {
        final_output = 0.0f;
    }
    
    /* 保存输出值 */
    ctrl->last_output = final_output;
    ctrl->current_output = final_output;
    
    /* 调用输出回调函数 */
    /* 这是与硬件交互的关键接口，用户需要实现此回调 */
    if (ctrl->config.set_output_cb != NULL) {
        ctrl->config.set_output_cb(final_output, ctrl->config.user_data);
    }
    
    return final_output;
}

/**
  * @brief  更新PID参数
  * @param  ctrl: 控制器指针
  * @param  pid_type: PID类型 (温度PID或速率PID)
  * @param  params: 新的PID参数指针
  * @retval 无
  * 
  * 使用场景:
  * - 系统运行过程中动态调整PID参数
  * - 不同温度段使用不同的PID参数
  * - 自适应PID控制
  */
void RatePID_UpdateParams(RatePID_Controller_t *ctrl, RatePID_Type_t pid_type,
                           const PID_Params_t *params)
{
    /* 检查参数有效性 */
    if (ctrl == NULL || params == NULL) {
        return;
    }
    
    /* 根据类型更新对应的PID参数 */
    if (pid_type == RATE_PID_TYPE_TEMP) {
        ctrl->config.temp_pid_params = *params;
    } else if (pid_type == RATE_PID_TYPE_RATE) {
        ctrl->config.rate_pid_params = *params;
    }
}

/**
  * @brief  获取控制器状态信息
  * @param  ctrl: 控制器指针
  * @param  status: 状态结构体指针
  * @retval 无
  * 
  * 用途:
  * - 监控系统运行状态
  * - 调试和故障诊断
  * - 上位机数据显示
  */
void RatePID_GetStatus(RatePID_Controller_t *ctrl, RatePID_Status_t *status)
{
    /* 检查参数有效性 */
    if (status == NULL || ctrl == NULL) {
        return;
    }
    
    /* 填充状态信息 */
    status->state = ctrl->state;
    status->current_temp = ctrl->current_temperature;
    status->target_temp = ctrl->target_temperature;
    status->temp_error = ctrl->target_temperature - ctrl->current_temperature;
    status->actual_rate = ctrl->actual_heating_rate;
    status->target_rate = ctrl->target_heating_rate;
    status->rate_error = ctrl->target_heating_rate - ctrl->actual_heating_rate;
    status->output = ctrl->current_output;
    status->temp_pid_integral = ctrl->temp_pid.integral;
    status->rate_pid_integral = ctrl->rate_pid.integral;
}

/**
  * @brief  调试信息打印
  * @param  ctrl: 控制器指针
  * @retval 无
  * 
  * 说明:
  * - 需要用户实现debug_print_cb回调函数
  * - 可用于串口打印、LCD显示、日志记录等
  */
void RatePID_PrintDebug(RatePID_Controller_t *ctrl)
{
    /* 检查参数有效性 */
    if (ctrl == NULL || ctrl->config.debug_print_cb == NULL) {
        return;
    }
    
    /* 调用用户的调试打印回调 */
    ctrl->config.debug_print_cb(ctrl, ctrl->config.user_data);
}
