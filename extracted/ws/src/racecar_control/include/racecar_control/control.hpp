#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace racecar_control {
constexpr double infinity = std::numeric_limits<double>::infinity();
enum class Source {Stopped, Navigation, Manual, Obstacle};
struct Command { double speed{0}; double steering{0}; Source source{Source::Stopped}; };
struct Limits {
  double wheelbase{0.33}, max_speed{0.30}, manual_speed{0.20}, reverse_speed{0.15};
  double max_steering{0.42}, acceleration{0.35}, steering_rate{0.8}, timeout{0.25};
  double stop_distance{0.25}, braking{0.5};
};
struct Input { double speed{0}, yaw_rate{0}, time{-infinity}; bool valid{false}; };

class CommandGate {
public:
  explicit CommandGate(Limits limits = {}) : limits_(limits) {
    const double values[] = {limits.wheelbase, limits.max_speed, limits.manual_speed,
      limits.reverse_speed, limits.max_steering, limits.acceleration,
      limits.steering_rate, limits.timeout, limits.stop_distance, limits.braking};
    for (double value : values) if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument("Control limits must be finite and positive");
    }
    if (limits.max_steering >= 1.5707963267948966) {
      throw std::invalid_argument("Steering must be below pi/2");
    }
  }
  bool receive(Source source, double speed, double omega, double now) {
    if (source != Source::Navigation && source != Source::Manual) return false;
    if (!std::isfinite(speed) || !std::isfinite(omega) || !std::isfinite(now)) {
      clear(); return false;
    }
    (source == Source::Manual ? manual_ : navigation_) = Input{speed, omega, now, true};
    return true;
  }
  void set_stop(bool stop) { stopped_ = stop; clear(); }
  bool stopped() const { return stopped_; }
  void clear() { manual_.valid = navigation_.valid = false; output_ = {}; }
  Command tick(double now, bool enabled, bool ready,
               double front = infinity, double rear = infinity) {
    if (!std::isfinite(now)) { clear(); return output_; }
    const double dt = std::isfinite(last_tick_) ? std::clamp(now-last_tick_, 0.0, 0.1) : 0.02;
    last_tick_ = now;
    if (stopped_ || !enabled || !ready) { clear(); return output_; }
    const Input * input = nullptr;
    Source source = Source::Stopped;
    if (fresh(manual_, now)) { input = &manual_; source = Source::Manual; }
    else if (fresh(navigation_, now)) { input = &navigation_; source = Source::Navigation; }
    if (!input) { output_ = {}; return output_; }
    const double limit = source == Source::Manual ? limits_.manual_speed : limits_.max_speed;
    const double lower = source == Source::Manual ? -limits_.reverse_speed : 0.0;
    const double target = std::clamp(input->speed, lower, limit);
    if (std::abs(target) < 1e-6) { output_ = {0, 0, source}; return output_; }
    const double angle = std::clamp(std::atan(limits_.wheelbase*input->yaw_rate/input->speed),
                                   -limits_.max_steering, limits_.max_steering);
    const double clearance = target > 0 ? front : rear;
    const double travel = std::max(std::abs(output_.speed), std::abs(target));
    const double distance = limits_.stop_distance + travel*limits_.timeout +
      travel*travel/(2*limits_.braking);
    if (std::isnan(clearance) || clearance <= distance) {
      output_ = {0, 0, Source::Obstacle}; return output_;
    }
    if (target*output_.speed < 0) { output_ = {0, 0, source}; return output_; }
    const double rate = std::abs(target) < std::abs(output_.speed) ? limits_.braking : limits_.acceleration;
    output_ = {std::clamp(target, output_.speed-rate*dt, output_.speed+rate*dt),
      std::clamp(angle, output_.steering-limits_.steering_rate*dt,
                       output_.steering+limits_.steering_rate*dt), source};
    return output_;
  }
private:
  bool fresh(const Input & input, double now) const {
    return input.valid && now >= input.time && now-input.time <= limits_.timeout;
  }
  Limits limits_;
  Input manual_, navigation_;
  Command output_;
  double last_tick_{-infinity};
  bool stopped_{false};
};

struct ScanResult { double front{infinity}, rear{infinity}; bool valid{false}; };
class ScanProjector {
public:
  // Trigonometry is recalculated only when the laser's angular geometry changes.
  ScanResult project(const float * ranges, std::size_t size, double angle_min,
    double increment, double range_min, double range_max, double sensor_x,
    double sensor_y, double sensor_yaw, double half_width, double front_extent,
    double rear_extent) {
    const double values[] = {angle_min, increment, range_min, range_max,
      sensor_x, sensor_y, sensor_yaw, half_width, front_extent, rear_extent};
    for (double value : values) if (!std::isfinite(value)) return {};
    if (!ranges || size == 0 || size > 32768 || increment == 0 ||
        range_min < 0 || range_max <= range_min || half_width <= 0 ||
        front_extent <= 0 || rear_extent <= 0) return {};
    if (cosines_.size() != size || angle_min_ != angle_min || increment_ != increment) {
      cosines_.resize(size); sines_.resize(size);
      for (std::size_t i=0; i<size; ++i) {
        const double angle = angle_min + static_cast<double>(i)*increment;
        cosines_[i] = std::cos(angle); sines_[i] = std::sin(angle);
      }
      angle_min_ = angle_min; increment_ = increment;
    }
    const double c = std::cos(sensor_yaw), s = std::sin(sensor_yaw);
    ScanResult result;
    for (std::size_t i=0; i<size; ++i) {
      const double r = ranges[i];
      if (r == infinity) { result.valid = true; continue; }
      if (!std::isfinite(r) || r < range_min || r > range_max) continue;
      result.valid = true;
      const double y = sensor_y + r*(sines_[i]*c + cosines_[i]*s);
      if (std::abs(y) > half_width) continue;
      const double x = sensor_x + r*(cosines_[i]*c - sines_[i]*s);
      if (x >= -rear_extent && x <= front_extent) continue;
      if (x >= 0) result.front = std::min(result.front, std::max(0.0, x-front_extent));
      else result.rear = std::min(result.rear, std::max(0.0, -x-rear_extent));
    }
    return result;
  }
private:
  std::vector<double> cosines_, sines_;
  double angle_min_{infinity}, increment_{infinity};
};
}  // namespace racecar_control
