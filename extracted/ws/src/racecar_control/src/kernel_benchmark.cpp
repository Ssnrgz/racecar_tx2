#include "racecar_control/control.hpp"
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <vector>

int main(int argc, char ** argv) {
  const int iterations = argc > 1 ? std::atoi(argv[1]) : 500;
  if (iterations < 1 || iterations > 100000) return 2;
  std::vector<float> ranges(8000);
  for (std::size_t i=0; i<ranges.size(); ++i) ranges[i] = static_cast<float>(1.0+(i%300)*0.01);
  racecar_control::ScanProjector projector;
  const double increment = 6.283185307179586/ranges.size();
  auto project = [&]() { return projector.project(ranges.data(),ranges.size(),
    -3.141592653589793,increment,.1,20,.15,0,3.141592653589793,.25,.44,.11); };
  project(); // Exclude one-time cache creation from the steady-state measurement.
  volatile double checksum = 0;
  const auto start = std::chrono::steady_clock::now();
  for (int i=0; i<iterations; ++i) {
    const auto result = project(); checksum += result.front+result.rear;
  }
  const double micros = std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
  std::cout << std::setprecision(12) << "{\"iterations\":" << iterations <<
    ",\"points\":8000,\"mean_us\":" << micros/iterations << ",\"checksum\":" << checksum << "}\n";
  return 0;
}
