#pragma once

#include <opencv2/opencv.hpp>

namespace vision {

// 参数结构体 - 用于配置卡尔曼滤波器

/**
 * @brief 小能量机关追踪器参数
 * 
 * 调参指南:
 * - process_noise: 值越大，KF越不相信"角度会严格按模型走"
 * - measurement_noise: 值越大，越不相信检测结果  
 * - max_lost_time: 连续丢太久就重置，单位秒
 * - max_match_angle: 观测和预测间允许的最大角差(弧度)
 * - prediction_dt: 额外向前预测时间，补偿延迟
 */
struct SmallTrackerParams {
    double process_noise_theta = 1e-3;    // 角度过程噪声
    double process_noise_omega = 1e-2   ;    // 角速度过程噪声
    double measurement_noise_theta = 1e-2; // 角度观测噪声
    double error_post = 1e-2;             // 初始后验误差协方差
    double max_lost_time = 0.2;          // 最长允许连续丢失时间(秒)
    double max_match_angle = 0.4;        // 观测和预测间允许的最大角差(弧度)
    bool enable_gating = true;            // 是否启用门限匹配
    double prediction_dt = 0.05;          // 额外向前预测时间(秒)
};

//=============================================================================
// 输入观测结构体 - 每帧传入的检测数据
//=============================================================================

/**
 * @brief 小能量机关追踪器输入
 * 
 * 使用说明:
 * - valid决定update()里是predict+correct还是predict only
 * - stamp统一用秒，KF非常依赖准确的dt
 * - center应该是经过补偿后的结果，尽量稳定
 */
struct SmallTrackerMeasurement {
    bool valid = false;        // 观测是否有效
    double stamp = 0.0;      // 时间戳(秒)
    cv::Point2f center = cv::Point2f(0.0, 0.0); // 机关圆心点(补偿后)
    cv::Point2f target = cv::Point2f(0.0, 0.0); // 目标扇叶中心点(补偿后)
};

//=============================================================================
// 输出状态结构体 - 追踪器输出的状态
//=============================================================================

/**
 * @brief 小能量机关追踪器输出
 * 
 * 核心输出:
 * - theta: 展开后的连续角度(不是简单限制在[-π, π])
 * - omega: 目标角速度
 * - predicted_theta: 向前预测后的角度(用于击打预测)
 */
struct SmallTrackerState {
    bool initialized = false;      // 是否已初始化
    bool tracking = false;         // 是否处于有效跟踪状态
    bool just_updated = false;     // 当前帧是否用了观测更新
    double stamp = 0.0;          // 时间戳
    double dt = 0.03;             // 帧间隔
    double theta = 0.0;          // 当前滤波后的角度
    double omega = 0.0;          // 当前滤波后的角速度
    double predicted_theta = 0.0; // 向前预测后的角度
    float radius = 0.0f ;          // 半径
    cv::Point2f center = cv::Point2f(0.0, 0.0);    // 当前圆心
    cv::Point2f target = cv::Point2f(0.0, 0.0);    // 平滑后的目标点
    cv::Point2f predicted_target = cv::Point2f(0.0, 0.0); // 预测目标点
    int lost_count = 0;        // 连续丢失次数
};

//=============================================================================
// 小能量机关追踪器类
//=============================================================================

/**
 * @brief 小能量机关追踪器
 * 
 * 使用卡尔曼滤波器追踪小能量机关
 * 
 * 状态定义: x = [theta, omega]^T (2维)
 * 观测定义: z = [theta]^T        (1维)
 */
class SmallTracker {
public:
    // 构造函数
    SmallTracker();                                    // 默认构造
    explicit SmallTracker(const SmallTrackerParams& params); // 带参数构造
    
    // 析构
    ~SmallTracker() = default;

    // 参数管理
    void setParams(const SmallTrackerParams& params);           // 设置参数
    const SmallTrackerParams& getParams() const;                // 获取参数

    // 状态管理
    void reset();                  // 重置整个追踪器
    bool isInitialized() const;   // 是否已初始化
    bool isTracking() const;      // 是否正在跟踪

    // 核心功能
    bool init(const SmallTrackerMeasurement& meas);        // 初始化(第一帧)
    SmallTrackerState update(const SmallTrackerMeasurement& meas);    // 主更新(每帧调用)
    SmallTrackerState predictOnly(double stamp);           // 纯预测(无观测时)
    SmallTrackerState getState() const;                    // 获取当前状态

private:
    //=============================================================================
    // 数学工具函数
    //=============================================================================
    
    // 由圆心和目标点计算角度(使用atan2)
    double computeAngle(const cv::Point2f& center, const cv::Point2f& target) const;
    
    // 计算半径(目标点到圆心距离)
    float computeRadius(const cv::Point2f& center, const cv::Point2f& target) const;
    
    // 角度归一化到[-π, π]
    double normalizeAngle(double angle) const;
    
    // 角度展开(解决atan2在±π处跳变问题)
    // raw_angle: atan2原始输出, reference_angle: 参考角度(上一帧)
    double unwrapAngle(double raw_angle, double reference_angle) const;
    
    // 由角度反算点坐标(用于计算平滑点和预测点)
    cv::Point2f pointFromAngle(const cv::Point2f& center, float radius, double angle) const;

    //=============================================================================
    // 卡尔曼滤波器相关函数
    //=============================================================================
    
    // 初始化KF(2状态: theta/omega, 1观测: theta)
    void initKalmanFilter();
    
    // 根据dt更新状态转移矩阵 A = [1 dt; 0 1]
    void updateTransitionMatrix(double dt);
    
    // 根据dt更新过程噪声矩阵Q
    void updateProcessNoise(double dt);
    
    // 读取后验角度(更新后的theta)
    double getThetaPost() const;
    
    // 读取后验角速度(更新后的omega)
    double getOmegaPost() const;
    
    // 读取先验角度(predict后的theta,用于门限判断和角度展开)
    double getThetaPre() const;
    
    // 封装KF输出为SmallTrackerState
    void fillStateFromFilter(double stamp, double dt, bool just_updated);

    //=============================================================================
    // 成员变量
    //=============================================================================
    
    SmallTrackerParams params;      // 参数配置
    cv::KalmanFilter kf;            // OpenCV卡尔曼滤波器
    bool initialized = false;       // 是否已初始化
    int lost_count = 0;             // 连续丢失计数
    double last_stamp = 0.0;        // 上一帧时间戳
    cv::Point2f center = cv::Point2f(0.0, 0.0);              // 当前圆心
    float radius = 0.0f;            // 当前半径
    double last_raw_angle = 0.0;    // 上一帧原始角度(atan2输出)
    double last_unwrapped_angle = 0.0; // 上一帧展开后角度
    SmallTrackerState state;        // 当前输出状态
                    };

}  // namespace vision
