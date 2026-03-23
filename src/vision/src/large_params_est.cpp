#include <ceres/ceres.h>

#include <cmath>
#include <deque>
#include <vector>
#include <vision/large_params_est.hpp>

largeEnergyParamsEST::largeEnergyParamsEST(
    const BigEnergyParamConfig& configuration)
    : config(configuration) {
  reset();
}
//对所有变量进行重置
void largeEnergyParamsEST::reset() {
  history.clear();
  detect_last_raw_angle = false;
  last_raw_angle = 0.0;
  unwrap_offset = 0.0;
  stable_params = StableParams{};
  ready = false;
}
//
bool largeEnergyParamsEST::updateParams(double t, double originTheta) {}

bool largeEnergyParamsEST::isReady() const { return ready; }

StableParams largeEnergyParamsEST::getParam() const { return stable_params; }

double largeEnergyParamsEST::unwrapAngle(double originTheta) {
  while (originTheta >= M_PI) {
    unwrap_offset = originTheta - 2 * M_PI;
  }
  while (originTheta <= -M_PI) {
    unwrap_offset = originTheta + 2 * M_PI;
  }
}

double largeEnergyParamsEST::unwrapAngle(double originTheta){};
void largeEnergyParamsEST::addNewData(double t, double unwrappedTheta){};  //加入新样本
void largeEnergyParamsEST::pruneHistory(){};                               //修改历史数据

//方向估计
int largeEnergyParamsEST::estimateDirection() const{};

//粗搜
SearchResult largeEnergyParamsEST::coarseSearch(int direction) const{};

//细搜
SearchResult largeEnergyParamsEST::fineSearch(const SearchResult& coarse) const{};

// ceres最小二乘精修
RefineResult largeEnergyParamsEST::ceresRefine(const SearchResult& init) const{};

//参数保护机制
StableParams largeEnergyParamsEST::protectParamsAndStablize(const RefineResult& refine){};

//数学工具模块
double largeEnergyParamsEST::predict(double t, double startTime, double theta, double startTheta,
               int direction, double a, double omega, double phi) const{};

double largeEnergyParamsEST::computeRMSE(const std::vector<TimeAngle>& samples, int direction,
                   double a, double omega, double phi) const{};
//数值限制
double largeEnergyParamsEST::clamp(double x, double lo, double hi){};
double largeEnergyParamsEST::wrapAngle(double x){};
double largeEnergyParamsEST::angleDiff(double a, double b){};
