// Offline SLAM diagnosis from saved sensor data; never publishes or drives.
#include <karto_sdk/Karto.h>
#include <karto_sdk/Mapper.h>
#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char ** argv)
{
  if (argc < 4 || argc > 7) return 2;
  karto::Dataset dataset;
  dataset.LoadFromFile(std::string(argv[1])+".data");
  for (auto * object : dataset.GetLasers()) {
    auto * sensor = dynamic_cast<karto::Sensor *>(object);
    if (sensor) karto::SensorManager::GetInstance()->RegisterSensor(sensor, true);
  }
  karto::Mapper mapper;
  std::string mode(argv[3]);
  mapper.setParamUseScanBarycenter(mode == "barycenter");
  mapper.setParamDoLoopClosing(false); // Isolate local matching from loop aliases.
  mapper.setParamMinimumTravelDistance(.1);
  mapper.setParamMinimumTravelHeading(.1);
  mapper.setParamScanBufferSize(20);
  mapper.setParamScanBufferMaximumScanDistance(10.);
  mapper.setParamCorrelationSearchSpaceDimension(.5);
  mapper.setParamCorrelationSearchSpaceResolution(.01);
  mapper.setParamCorrelationSearchSpaceSmearDeviation(.05);
  karto::LocalizedRangeScanVector scans;
  double travel=0.;
  karto::Pose2 previous;
  bool have_previous=false;
  std::ofstream poses(std::string(argv[2])+".csv");
  poses << "time,odom_x,odom_y,odom_yaw,map_x,map_y,map_yaw\n";
  for (const auto & entry : dataset.GetData()) {
    auto * scan = dynamic_cast<karto::LocalizedRangeScan *>(entry.second);
    if (!scan) continue;
    auto position=scan->GetOdometricPose();
    if (have_previous) travel+=std::hypot(position.GetX()-previous.GetX(),
                                        position.GetY()-previous.GetY());
    previous=position; have_previous=true;
    if (argc >= 5 && travel > std::stod(argv[4])) break;
    if (mode != "stored") scan->SetCorrectedPose(scan->GetOdometricPose());
    if (mode != "odometry" && mode != "stored" && !mapper.Process(scan)) continue;
    scans.push_back(scan);
    auto a=scan->GetOdometricPose(), b=scan->GetCorrectedPose();
    poses << scan->GetTime() << ',' << a.GetX() << ',' << a.GetY() << ',' << a.GetHeading()
          << ',' << b.GetX() << ',' << b.GetY() << ',' << b.GetHeading() << '\n';
  }
  double resolution=argc >= 7 ? std::stod(argv[6]) : .025;
  auto * grid = karto::OccupancyGrid::CreateFromScans(
    scans,resolution,argc >= 6 ? std::stoi(argv[5]) : 2,.1);
  std::ofstream pgm(std::string(argv[2])+".pgm",std::ios::binary);
  pgm << "P5\n" << grid->GetWidth() << ' ' << grid->GetHeight() << "\n255\n";
  for (int y=grid->GetHeight()-1;y>=0;--y) for (int x=0;x<grid->GetWidth();++x) {
    auto value=grid->GetValue(karto::Vector2<kt_int32s>(x,y));
    unsigned char pixel=value == karto::GridStates_Occupied ? 0 :
      value == karto::GridStates_Free ? 254 : 205;
    pgm.write(reinterpret_cast<char *>(&pixel),1);
  }
  std::string name(argv[2]); name=name.substr(name.find_last_of('/')+1);
  auto offset=grid->GetCoordinateConverter()->GetOffset();
  std::ofstream yaml(std::string(argv[2])+".yaml");
  yaml << "image: " << name << ".pgm\nresolution: " << resolution << "\norigin: [" << offset.GetX()
       << ", " << offset.GetY() << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
  std::cout << "replayed " << scans.size() << " scans in " << mode << " mode\n";
  delete grid;
}
