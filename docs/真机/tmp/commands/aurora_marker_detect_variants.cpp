#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <vector>
#include <string>
int main(int argc,char**argv){
 if(argc!=2){std::cerr<<"usage: IMAGE\n";return 2;}
 cv::Mat src=cv::imread(argv[1],cv::IMREAD_GRAYSCALE);if(src.empty())return 3;
 std::vector<std::pair<std::string,cv::Mat>> imgs;
 imgs.push_back({"raw",src});
 cv::Mat eq;cv::equalizeHist(src,eq);imgs.push_back({"equalized",eq});
 cv::Mat blur,sharp;cv::GaussianBlur(src,blur,{0,0},1.0);sharp=src*1.7-blur*.7;imgs.push_back({"sharp",sharp});
 for(auto &item:imgs){
  auto par=cv::aruco::DetectorParameters::create();par->cornerRefinementMethod=cv::aruco::CORNER_REFINE_SUBPIX;par->cornerRefinementWinSize=5;par->cornerRefinementMaxIterations=100;par->cornerRefinementMinAccuracy=.01;par->adaptiveThreshWinSizeMin=3;par->adaptiveThreshWinSizeMax=101;par->adaptiveThreshWinSizeStep=4;
  std::vector<std::vector<cv::Point2f>> corners,rejected;std::vector<int> ids;auto dict=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);cv::aruco::detectMarkers(item.second,dict,corners,ids,par,rejected);
  std::cout<<item.first<<" ids=";for(int id:ids)std::cout<<id<<",";std::cout<<" corners="<<corners.size()<<" rejected="<<rejected.size()<<"\n";
 }
 return 0;
}
