#include "../gazebo/plugins/mid360_model.hpp"
#include <cmath>
#include <stdexcept>

int main() {
  auto equal = [](double actual, double expected) {
    if (std::abs(actual-expected)>1e-12) throw std::runtime_error("MID360 response mismatch");
  };
  equal(mid360::DetectionRange(0.1,70),40);
  equal(mid360::DetectionRange(0.8,70),70);
  equal(mid360::DetectionRange(0,70),0);
  equal(mid360::DetectionRange(1,100),70);
  equal(mid360::DetectionRange(0.8,20),20);
  equal(mid360::DetectionRange(0.45,70),55);
  equal(mid360::RangeStddev(0.2,0.02),0.03);
  equal(mid360::RangeStddev(0.1,0.02),0.03);
  equal(mid360::RangeStddev(10,0.02),0.02);
  equal(mid360::RangeStddev(70,0.02),0.02);
}
