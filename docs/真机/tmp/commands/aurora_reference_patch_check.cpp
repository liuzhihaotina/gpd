// Offline two-patch template repeatability, fixed ROIs for acrylic setup v1.
// No ROS, motion, metric coordinates, depth assumptions or calibration writes.
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
struct Patch{std::string name;cv::Rect box;};
static double sub(double l,double c,double r){
 double den=l-2*c+r;if(std::abs(den)<1e-9)return 0;
 return std::clamp(.5*(l-r)/den,-1.,1.);
}
int main(int argc,char**argv){try{
 if(argc!=4)throw std::runtime_error("usage: reference.png target.png output.json");
 cv::Mat ac=cv::imread(argv[1]),bc=cv::imread(argv[2]),a,b;
 if(ac.empty()||bc.empty()||ac.size()!=bc.size()||ac.cols!=640||ac.rows!=400)
  throw std::runtime_error("expected 640x400 equal images");
 cv::cvtColor(ac,a,cv::COLOR_BGR2GRAY);cv::cvtColor(bc,b,cv::COLOR_BGR2GRAY);
 Patch patches[]={{"upper_symbol",{355,28,78,50}}, {"lower_symbol",{277,132,51,57}}};
 cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
 if(!fs.isOpened())throw std::runtime_error("output unavailable");
 fs<<"schema"<<"aurora-acrylic-two-patch-static-v1"<<"patches"<<"[";
 for(auto p:patches){
  cv::Rect search(p.box.x-8,p.box.y-8,p.box.width+16,p.box.height+16);
  cv::Mat scores;cv::matchTemplate(b(search),a(p.box),scores,cv::TM_CCOEFF_NORMED);
  double minv,maxv;cv::Point peak;cv::minMaxLoc(scores,&minv,&maxv,nullptr,&peak);
  bool boundary=peak.x==0||peak.y==0||peak.x==scores.cols-1||peak.y==scores.rows-1;
  double sx=0,sy=0;
  if(!boundary){sx=sub(scores.at<float>(peak.y,peak.x-1),maxv,scores.at<float>(peak.y,peak.x+1));
   sy=sub(scores.at<float>(peak.y-1,peak.x),maxv,scores.at<float>(peak.y+1,peak.x));}
  double second=-1;
  for(int y=0;y<scores.rows;y++)for(int x=0;x<scores.cols;x++)
   if(std::hypot(x-peak.x,y-peak.y)>3)second=std::max(second,double(scores.at<float>(y,x)));
  cv::Scalar mean,sd;cv::meanStdDev(a(p.box),mean,sd);
  double dx=peak.x-8+sx,dy=peak.y-8+sy;
  bool available=!boundary&&maxv>=.95&&maxv-second>=.02&&sd[0]>=10;
  fs<<"{"<<"name"<<p.name<<"roi_xywh"<<"["<<p.box.x<<p.box.y<<p.box.width<<p.box.height<<"]"
    <<"correlation"<<maxv<<"other_peak_outside_3px"<<second<<"peak_margin"<<maxv-second
    <<"reference_gray_stddev"<<sd[0]<<"search_boundary_peak"<<int(boundary)
    <<"dx_px"<<dx<<"dy_px"<<dy<<"shift_norm_px"<<std::hypot(dx,dy)
    <<"measurement_available"<<int(available)<<"}";
 }
 fs<<"]"<<"roi_scene_specific"<<1<<"subpixel_estimate_is_metric_accuracy"<<0
   <<"motion_authorized"<<0<<"servo_command_sent"<<0;
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}}
