#include "lslidar_driver/safe_scan_index.h"
#include <cassert>
#include <limits>
#include <vector>
int main() {
 for (int n : {1, 359, 360, 719, 720, 2000}) {
  std::vector<float> bins(n, 0.f);
  for (double angle : {0., 0.01, 0.1, 90., 180., 270., 359.999, 360., -0.001, 720.}) {
   int i=lslidar_driver::safe_scan_index(angle,n);assert(i>=0 && i<n);bins.at(i)=1.f;
  }
  assert(lslidar_driver::safe_scan_index(0,n)==0);
  assert(lslidar_driver::safe_scan_index(360,n)==0);
 }
 assert(lslidar_driver::safe_scan_index(0,0)==-1);
 assert(lslidar_driver::safe_scan_index(std::numeric_limits<double>::quiet_NaN(),360)==-1);
}
