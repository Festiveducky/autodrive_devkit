// Export recorded sensor inputs for offline matcher audits. Never publishes/drives.
#include <karto_sdk/Karto.h>
#include <karto_sdk/Mapper.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>

int main(int argc, char ** argv)
{
  if (argc != 3) return 2;
  karto::Dataset dataset;
  dataset.LoadFromFile(std::string(argv[1])+".data");
  for (auto * object : dataset.GetLasers()) {
    auto * sensor = dynamic_cast<karto::Sensor *>(object);
    if (sensor) karto::SensorManager::GetInstance()->RegisterSensor(sensor, true);
  }
  std::ofstream output(argv[2]);
  output << std::setprecision(17);
  for (const auto & entry : dataset.GetData()) {
    auto * scan = dynamic_cast<karto::LocalizedRangeScan *>(entry.second);
    if (!scan) continue;
    auto pose = scan->GetSensorPose();
    auto odom = scan->GetSensorAt(scan->GetOdometricPose());
    auto * laser = scan->GetLaserRangeFinder();
    output << "{\"stamp_s\":" << scan->GetTime()
           << ",\"map\":[" << pose.GetX() << ',' << pose.GetY() << ',' << pose.GetHeading()
           << "],\"odom\":[" << odom.GetX() << ',' << odom.GetY() << ',' << odom.GetHeading()
           << "],\"points\":[";
    bool first = true;
    for (kt_int32u i = 0; i < scan->GetNumberOfRangeReadings(); i += 3) {
      double range = scan->GetRangeReadings()[i];
      if (!std::isfinite(range) || range <= laser->GetMinimumRange() ||
          range >= laser->GetRangeThreshold()) continue;
      double angle = laser->GetMinimumAngle()+i*laser->GetAngularResolution();
      if (!first) output << ',';
      output << '[' << range*std::cos(angle) << ',' << range*std::sin(angle) << ']';
      first = false;
    }
    output << "]}\n";
  }
}
