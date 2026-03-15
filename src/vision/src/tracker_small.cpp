#include "vision/tracker_small.hpp"

namespace vision {
namespace {
constexpr int kStateDim = 2;  // [theta, omega]
constexpr int kMeasDim = 1;   // [theta]
constexpr double kMinDt = 1e-3;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

//=============================================================================
// 公共接口
//=============================================================================

SmallTracker::SmallTracker() { initKalmanFilter(); }

SmallTracker::SmallTracker(const SmallTrackerParams& params_)
    : params(params_) {
  initKalmanFilter();
}

void SmallTracker::setParams(const SmallTrackerParams& params_) {
  params = params_;
}

const SmallTrackerParams& SmallTracker::getParams() const { return params; }

void SmallTracker::reset() {
  initialized = false;
  lost_count = 0;
  accumulated_lost_time = 0.0;
  last_stamp = 0.0;
  initKalmanFilter();
}

bool SmallTracker::isInitialized() const { return initialized; }

bool SmallTracker::isTracking() const { return initialized; }

bool SmallTracker::init(const SmallTrackerMeasurement& meas) {
  if (!meas.valid) {
    return false;
  }

  reset();

  const double origin_theta = computeAngle(meas.center, meas.target);
  const double sim_radius = computeRadius(meas.center, meas.target);

  radius = sim_radius;
  center = meas.center;

  last_raw_angle = origin_theta;
  last_unwrapped_angle = origin_theta;

  kf.statePost.at<float>(0) = static_cast<float>(origin_theta);  //角度
  kf.statePost.at<float>(1) = static_cast<float>(M_PI/3.0f);                              //速度
  kf.statePre = kf.statePost.clone();

  last_stamp = meas.stamp;
  initialized = true;
  lost_count = 0;
  accumulated_lost_time = 0.0;

  fillStateFromFilter(last_stamp, 0.0, true);

  state.initialized = true;
  state.tracking = true;
  state.just_updated = true;
  state.predicted_theta =
      state
          .theta;  //因为是初始状态， 没办法给有效的信息， 无历史数据， 无角速度
  state.target = pointFromAngle(center, radius, state.theta);
  state.predicted_target = state.target;

  return true;
}

SmallTrackerState SmallTracker::update(const SmallTrackerMeasurement& meas) {
  // TODO:
  if (!initialized) {
    if (meas.valid) {
      init(meas);
      return state;
    }
    state = SmallTrackerState{};
    return state;
  }

  const double current_stamp =
      meas.valid ? meas.stamp : last_stamp + (1.0 / 30.0);
  double dt = current_stamp - last_stamp;

  if (dt <= 0.0) {
    dt = 1.0 / 30.0;
  }

  updateTransitionMatrix(dt);
  updateProcessNoise(dt);

  kf.predict();

  const double predict_theta = getThetaPre();
  bool accept_measure = false;
  if (meas.valid) {
    center = meas.center;
    const double new_radius = computeRadius(meas.center, meas.target);
    if (new_radius > 1e-3f) {
      radius = new_radius;
    }

    const double raw_theta = computeAngle(meas.center, meas.target);
    const double unwrapped_theta = unwrapAngle(raw_theta, predict_theta);

    bool pass_gate = true;
    if (params.enable_gating) {
      const double angle_err =
          std::abs(unwrapped_theta -
                   predict_theta);  //防止预测跟真实差太大，
                                    //把误检的值也放进去， 这样会导致滤波器发散
      pass_gate = (angle_err <= params.max_match_angle);
    }

    if (pass_gate) {
      cv::Mat measurementMatrix(kMeasDim, 1, CV_32F);
      measurementMatrix.at<float>(0) = static_cast<float>(unwrapped_theta);
      kf.correct(measurementMatrix);
      accept_measure = true;
      lost_count = 0;
      accumulated_lost_time = 0.0;

      last_raw_angle = raw_theta;
      last_unwrapped_angle = getThetaPost();

    }

    else {
      //门控不通过，使用预测值，累加丢失时间
      kf.statePost = kf.statePre.clone();
      lost_count++;
      accumulated_lost_time += dt;  // 累加实际丢失时间
      last_unwrapped_angle = getThetaPost();
    }
  } else {
    //无观测，使用预测值，累加丢失时间
    kf.statePost = kf.statePre.clone();
    lost_count++;
    accumulated_lost_time += dt;  // 累加实际丢失时间
    last_unwrapped_angle = getThetaPost();
  }

  last_stamp = current_stamp;
  fillStateFromFilter(last_stamp, dt, true);

  if (accumulated_lost_time >= params.max_lost_time) {
    reset();
  }
  return state;
}

SmallTrackerState SmallTracker::predictOnly(double stamp) {
  if (!initialized) {
    state = SmallTrackerState{};
    return state;
  }

  double dt = stamp - last_stamp;
  if (dt <= 0) {
    dt = kMinDt;
  }

  updateTransitionMatrix(dt);
  updateProcessNoise(dt);

  kf.predict();

  kf.statePost = kf.statePre.clone();
  lost_count++;
  last_stamp = stamp;
  last_unwrapped_angle = getThetaPost();
  fillStateFromFilter(stamp, dt, false);

  if (accumulated_lost_time >= params.max_lost_time) {
    reset();
  }
  return state;
}

SmallTrackerState SmallTracker::getState() const { return state; }

double SmallTracker::computeAngle(const cv::Point2f& center,
                                  const cv::Point2f& target) const {
  return std::atan2(static_cast<double>(target.y - center.y),
                    static_cast<double>(target.x - center.x));
}

float SmallTracker::computeRadius(const cv::Point2f& center,
                                  const cv::Point2f& target) const {
  const double dx = target.x - center.x;
  const double dy = target.y - center.y;
  return sqrt(dx * dx + dy * dy);
}

double SmallTracker::normalizeAngle(double angle) const {
  while (angle > kPi) {
    angle -= 2 * kPi;
  }
  while (angle < -kPi) {
    angle += 2 * kPi;
  }
  return angle;
}

double SmallTracker::unwrapAngle(double raw_angle,
                                 double reference_angle) const {
  const double delta = normalizeAngle(raw_angle - reference_angle);
  return reference_angle + delta;
}

cv::Point2f SmallTracker::pointFromAngle(const cv::Point2f& center,
                                         float radius, double angle) const {
  return cv::Point2f(center.x + radius * static_cast<float>(std::cos(angle)),
                     center.y + radius * static_cast<float>(std::sin(angle)));
}

// KF函数

void SmallTracker::initKalmanFilter() {
  // TODO:
  double init_dt = 1.0 / 30.0;
  kf = cv::KalmanFilter(2, 1, 0,
                        CV_32F);  // theta, speed, 只观察得到theta， 无控制矩阵
  kf.transitionMatrix = cv::Mat_<float>(2, 2) << 1, init_dt, 0,
  1;  //不知道的情况下先用默认dt来赋值
  kf.measurementMatrix = cv::Mat_<float>(1, 2) << 1, 0;

  kf.processNoiseCov = cv::Mat::zeros(kStateDim, kStateDim, CV_32F);
  kf.processNoiseCov.at<float>(0, 0) = params.process_noise_theta;
  kf.processNoiseCov.at<float>(1, 1) = params.process_noise_omega;
  // 5. measurementNoiseCov = R
  kf.measurementNoiseCov = cv::Mat::zeros(kMeasDim, kMeasDim, CV_32F) *
                           static_cast<float>(params.measurement_noise_theta);

  // 6. errorCovPost = P
  kf.errorCovPost = cv::Mat::eye(kStateDim, kStateDim, CV_32F) *
                    static_cast<float>(params.error_post);
  // 7. statePost = [0; 0]
  kf.statePre = cv::Mat::zeros(kStateDim, kStateDim, CV_32F);
  kf.statePost = cv::Mat::zeros(kStateDim, kStateDim, CV_32F);
}

void SmallTracker::updateTransitionMatrix(double dt) {
  kf.transitionMatrix.at<float>(0, 1) = dt;  //转移矩阵
}

void SmallTracker::updateProcessNoise(double dt) {
  // 假设加速度噪声为 process_noise_omega，对位置和速度的影响：
  // Q(0,0) = dt^4/4 * sigma_a^2 (位置累积噪声)
  // Q(0,1) = Q(1,0) = dt^3/2 * sigma_a^2 (位置-速度相关)
  // Q(1,1) = dt^2 * sigma_a^2 (速度累积噪声)
  double dt2 = dt * dt;
  double dt3 = dt2 * dt;
  double dt4 = dt3 * dt;

  kf.processNoiseCov.at<float>(0, 0) =
      static_cast<float>(params.process_noise_theta * dt4 * 0.25f);
  kf.processNoiseCov.at<float>(0, 1) =
      static_cast<float>(params.process_noise_omega * dt3 * 0.5f);
  kf.processNoiseCov.at<float>(1, 0) =
      static_cast<float>(params.process_noise_omega * dt3 * 0.5f);
  kf.processNoiseCov.at<float>(1, 1) =
      static_cast<float>(params.process_noise_omega * dt2);
}

double SmallTracker::getThetaPost() const {
  return kf.statePost.at<float>(
      0);  //返回更正后的最优估计， statePost是经过校正后的状态矩阵
}

double SmallTracker::getOmegaPost() const { return kf.statePost.at<float>(1); }

double SmallTracker::getThetaPre() const { return kf.statePre.at<float>(0); }

void SmallTracker::fillStateFromFilter(double stamp, double dt,
                                       bool just_updated) {
  // TODO:
  state.initialized = initialized;
  state.tracking = initialized;
  state.just_updated = just_updated;

  state.stamp = stamp;
  state.dt = dt;

  state.theta = getThetaPost();
  state.omega = getOmegaPost();
  double pred_theta_current = getThetaPost();
  state.predicted_theta = pred_theta_current + state.omega * dt;

  state.center = center;
  state.radius = radius;

  state.target = pointFromAngle(center, radius, state.theta);
  state.predicted_target =
      pointFromAngle(center, radius, state.predicted_theta);
  state.lost_count = lost_count;
}

}  // namespace vision
