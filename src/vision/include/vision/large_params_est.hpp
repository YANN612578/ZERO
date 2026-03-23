#pragma once
#include <cmath>
#include <deque>
#include <vector>

struct TimeAngle {
  double t = 0.0;                //时间戳
  double theta = 0.0;            //原始角度为0
  double theta_unwrapped = 0.0;  //原始展开角
};

//网格搜索结果
struct SearchResult {
  int direction = 0;
  double a = 0.0;
  double omega = 0.0;  //角速度sin（wt）的w
  double phi = 0.0;    //初始检测相位差
  double rmse = 1e9;   //均方根误差
  bool valid = false;  //结果是否有效
};
// ceres优化后的结果
struct RefineResult {
  int direction = 0;
  double a = 0.0;
  double omega = 0.0;      //角速度sin（wt）的w
  double phi = 0.0;        //初始检测相位差
  double rmse = 1e9;       //均方根误差
  bool converged = false;  //是否达到优化目标， 输入采用
  bool valid = false;
};
//平滑后的结果
struct StableParams {
  int direction = 0;
  double a = 0.0;
  double omega = 0.0;       //角速度sin（wt）的w
  double phi = 0.0;         //初始检测相位差
  double rmse = 1e9;        //均方根误差
  double confidence = 0.0;  //修正后的结果是否可用
  bool valid = true;
};

struct BigEnergyParamConfig {
  double window_sec = 1.0;  // 滑窗时长，单位：秒
  int min_points = 15;      // 最小点数

  // 模型约束
  double a_min = 0.780;
  double a_max = 1.045;
  double omega_min = 1.884;
  double omega_max = 2.000;

  // 粗搜参数
  int coarse_a_count = 5;
  int coarse_omega_count = 5;
  int coarse_phi_count = 16;

  // 细搜参数
  int fine_a_count = 5;
  int fine_omega_count = 5;
  int fine_phi_count = 9;

  // 拒绝参数更新的标准
  double max_rmse = 0.15;
  double max_rmse_ratio = 2.0;  // 与上一帧相比，RMSE 变化倍数

  // 参数变化的限制
  double max_delta_a = 0.03;
  double max_delta_omega = 0.02;
  double max_delta_phi = 0.35;

  // 平滑因子
  double alpha_a = 0.3;
  double alpha_omega = 0.3;
  double alpha_phi = 0.25;
};

class largeEnergyParamsEST {
 public:
  explicit largeEnergyParamsEST(const BigEnergyParamConfig& configuration);
  void reset();
  bool updateParams(double t, double originTheta);
  bool isReady() const;
  StableParams getParam() const;

 private:
  //角度变换
  double unwrapAngle(double originTheta);
  void addNewData(double t, double unwrappedTheta);  //加入新样本
  void pruneHistory();                               //修改历史数据

  //方向估计
  int estimateDirection() const;

  //粗搜
  SearchResult coarseSearch(int direction) const;

  //细搜
  SearchResult fineSearch(const SearchResult& coarse) const;

  // ceres最小二乘精修
  RefineResult ceresRefine(const SearchResult& init) const;

  //参数保护机制
  StableParams protectParamsAndStablize(const RefineResult& refine);

  //数学工具模块
  double predict(double t, double startTime, double theta, double startTheta,
                 int direction, double a, double omega, double phi) const;

  double computeRMSE(const std::vector<TimeAngle>& samples, int direction,
                     double a, double omega, double phi) const;
    //数值限制
    static double clamp(double x, double lo, double hi);
    static double wrapAngle(double x);
    static double angleDiff(double a, double b);
 private:
  BigEnergyParamConfig config;
  std::deque<TimeAngle> history;

  bool detect_last_raw_angle = false;
  bool ready = false;

  StableParams stable_params;

  double last_raw_angle = 0.0;
  double unwrap_offset = 0.0;
};
