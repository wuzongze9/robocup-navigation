#include "lslidar_driver/safe_scan_index.h"
#include "lslidar_driver/fixed_scan_grid.h"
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

 // Variable raw counts must keep identical angular geometry and physical walls.
 const int n=lslidar_driver::kN10PScanBins;
 const float increment=2.*std::acos(-1.)/n;
 const float maximum=(n-1)*increment;
 assert(std::lround(maximum/increment)+1==n);
 for (int raw : {526,527,528,529,530,531}) {
  std::vector<float> ranges(n,std::numeric_limits<float>::infinity()),intensities(n,0.f);
  for (int i=0;i<raw;++i) lslidar_driver::insert_nearest_return(ranges,intensities,i*360./raw,2.,20.,.2,20.);
  assert(ranges.size()==720 && ranges[0]==2.f);
  for (int i=0;i<raw;++i) assert(ranges.at(lslidar_driver::safe_scan_index(i*360./raw,n))==2.f);
  lslidar_driver::insert_nearest_return(ranges,intensities,360.,1.,10.,.2,20.);
  lslidar_driver::insert_nearest_return(ranges,intensities,0.,3.,30.,.2,20.);
  lslidar_driver::insert_nearest_return(ranges,intensities,0.,0.,30.,.2,20.);
  lslidar_driver::insert_nearest_return(ranges,intensities,0.,std::numeric_limits<double>::quiet_NaN(),30.,.2,20.);
  lslidar_driver::insert_nearest_return(ranges,intensities,0.,.1,30.,.2,20.);
  lslidar_driver::insert_nearest_return(ranges,intensities,0.,21.,30.,.2,20.);
  assert(ranges[0]==1.f && intensities[0]==10.f);
 }
}
