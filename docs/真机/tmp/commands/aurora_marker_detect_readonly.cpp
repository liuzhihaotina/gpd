// Read-only marker detection, no pose/size assumptions or robot interfaces.
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iomanip>
#include <iostream>
#include <vector>
int main(int argc,char**argv){
 if(argc!=2){std::cerr<<"usage: marker_detect_readonly IMAGE\n";return 2;}
 auto im=cv::imread(argv[1],cv::IMREAD_GRAYSCALE);
 if(im.empty())return 3;
 const std::vector<std::pair<std::string,int>> dicts={
  {"APRILTAG_36h11",cv::aruco::DICT_APRILTAG_36h11},
  {"APRILTAG_36h10",cv::aruco::DICT_APRILTAG_36h10},
  {"APRILTAG_25h9",cv::aruco::DICT_APRILTAG_25h9},
  {"APRILTAG_16h5",cv::aruco::DICT_APRILTAG_16h5},
  {"ARUCO_4X4_1000",cv::aruco::DICT_4X4_1000},
  {"ARUCO_5X5_1000",cv::aruco::DICT_5X5_1000},
  {"ARUCO_6X6_1000",cv::aruco::DICT_6X6_1000},
  {"ARUCO_7X7_1000",cv::aruco::DICT_7X7_1000},
  {"ARUCO_ORIGINAL",cv::aruco::DICT_ARUCO_ORIGINAL}};
 std::cout<<std::setprecision(12)<<"{\"width\":"<<im.cols<<",\"height\":"<<im.rows<<",\"detections\":[";
 bool first=true;
 for(const auto& d:dicts){
  auto params=cv::aruco::DetectorParameters::create();
  params->cornerRefinementMethod=cv::aruco::CORNER_REFINE_SUBPIX;
  params->cornerRefinementWinSize=3;
  std::vector<std::vector<cv::Point2f>> corners,rejected;std::vector<int> ids;
  cv::aruco::detectMarkers(im,cv::aruco::getPredefinedDictionary(d.second),corners,ids,params,rejected);
  for(size_t i=0;i<ids.size();++i){
   if(!first)std::cout<<",";first=false;
   std::cout<<"{\"dictionary\":\""<<d.first<<"\",\"id\":"<<ids[i]<<",\"corners_px\":[";
   for(size_t j=0;j<4;++j){if(j)std::cout<<",";std::cout<<"["<<corners[i][j].x<<","<<corners[i][j].y<<"]";}
   std::cout<<"]}";
  }
 }
 std::cout<<"],\"pose_estimated\":false,\"servo_command_sent\":false}\n";
 return 0;
}
