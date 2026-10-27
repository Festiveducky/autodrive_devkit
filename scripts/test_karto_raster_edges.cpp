// Native reproduction: two observed parallel walls must both enter the occupancy grid.
#include <karto_sdk/Karto.h>
#include <cmath>
#include <iostream>
#include <limits>

int main()
{
  const double pi = std::acos(-1.0);
  auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("raster_edge_reproduction"));
  laser->SetMinimumRange(.06);
  laser->SetMaximumRange(10.);
  laser->SetRangeThreshold(10.);
  laser->SetMinimumAngle(-3*pi/4);
  laser->SetMaximumAngle(3*pi/4);
  laser->SetAngularResolution(pi/720);
  karto::SensorManager::GetInstance()->RegisterSensor(laser);
  karto::RangeReadingsVector ranges;
  for (int i = 0; i <= 1080; ++i) {
    double sine = std::sin(-3*pi/4+i*pi/720);
    double range = std::abs(sine) > 1e-9 ? .7/std::abs(sine) : 1e6;
    ranges.push_back(range < 10. ? range : std::numeric_limits<double>::infinity());
  }
  karto::LocalizedRangeScan scan(laser->GetName(), ranges);
  scan.SetOdometricPose(karto::Pose2());
  scan.SetCorrectedPose(karto::Pose2());
  karto::LocalizedRangeScanVector scans{&scan};
  auto * grid = karto::OccupancyGrid::CreateFromScans(scans, .025, 2, .1);
  int positive = 0, negative = 0;
  for (int y = 0; y < grid->GetHeight(); ++y) {
    for (int x = 0; x < grid->GetWidth(); ++x) {
      karto::Vector2<kt_int32s> cell(x, y);
      if (grid->GetValue(cell) == karto::GridStates_Occupied) {
        if (grid->GridToWorld(cell).GetY() > 0) ++positive;
        else ++negative;
      }
    }
  }
  std::cout << "{\"width\":" << grid->GetWidth()
            << ",\"height\":" << grid->GetHeight()
            << ",\"positive_wall_cells\":" << positive
            << ",\"negative_wall_cells\":" << negative << "}" << std::endl;
  delete grid;
  return positive > 20 && negative > 20 ? 0 : 1;
}
