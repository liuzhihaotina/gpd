// Offline image return comparison. No ROS, network, or servo code.
// Spatial tiles avoid depending on historical marker/weight locations.
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
static double med(std::vector<double> a) {
  std::sort(a.begin(),a.end()); size_t n=a.size();
  return n%2?a[n/2]:(a[n/2-1]+a[n/2])/2.;
}
int main(int argc,char**argv) {
 try {
  if(argc!=4) throw std::runtime_error("usage: reference.png repeat.png output.json");
  cv::Mat a=cv::imread(argv[1],0),b=cv::imread(argv[2],0);
  if(a.empty()||b.empty()||a.size()!=b.size()||a.cols!=640||a.rows!=400)
   throw std::runtime_error("expected equal 640x400 images");
  cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
  if(!fs.isOpened()) throw std::runtime_error("cannot open output");
  fs<<"schema"<<"aurora-return-tiled-flow-v1"<<"tiles"<<"[";
  int good=0; std::vector<int> columns,rows;
  std::vector<double> shifts;
  for(int iy=0;iy<3;iy++) for(int ix=0;ix<4;ix++) {
   cv::Rect roi(16+ix*152,12+iy*124,148,120);
   cv::Mat mask=cv::Mat::zeros(a.size(),CV_8U);mask(roi).setTo(255);
   std::vector<cv::Point2f> p,q,back;
   cv::goodFeaturesToTrack(a,p,120,.01,5,mask,5);
   std::vector<uchar> ok,reverse;std::vector<float> err,errback;
   std::vector<double> dx,dy;
   if(!p.empty()) {
    cv::calcOpticalFlowPyrLK(a,b,p,q,ok,err,{21,21},3,
     {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
    cv::calcOpticalFlowPyrLK(b,a,q,back,reverse,errback,{21,21},3,
     {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
    for(size_t k=0;k<p.size();k++) {
     if(!ok[k]||!reverse[k]||cv::norm(p[k]-back[k])>.3||err[k]>20||cv::norm(q[k]-p[k])>12)continue;
     dx.push_back(q[k].x-p[k].x);dy.push_back(q[k].y-p[k].y);
    }
   }
   fs<<"{"<<"column"<<ix<<"row"<<iy<<"features"<<int(p.size())<<"tracks"<<int(dx.size());
   bool accepted=false;
   if(!dx.empty()) {
    double x=med(dx),y=med(dy);std::vector<double> res;
    for(size_t k=0;k<dx.size();k++)res.push_back(std::hypot(dx[k]-x,dy[k]-y));
    double residual=med(res);accepted=dx.size()>=12&&residual<=.35;
    fs<<"dx_px"<<x<<"dy_px"<<y<<"shift_norm_px"<<std::hypot(x,y)<<"spatial_residual_px"<<residual;
    if(accepted) {good++;columns.push_back(ix);rows.push_back(iy);shifts.push_back(std::hypot(x,y));}
   }
   fs<<"accepted"<<int(accepted)<<"}";
  }
  std::sort(columns.begin(),columns.end());std::sort(rows.begin(),rows.end());
  int nc=int(std::unique(columns.begin(),columns.end())-columns.begin());
  int nr=int(std::unique(rows.begin(),rows.end())-rows.begin());
  bool available=good>=3&&nc>=2&&nr>=2;
  fs<<"]"<<"accepted_tiles"<<good<<"distinct_columns"<<nc<<"distinct_rows"<<nr;
  fs<<"measurement_available"<<int(available);
  if(available) fs<<"accepted_tile_shift_median_px"<<med(shifts);
  fs<<"execution_allowed"<<0<<"servo_command_sent"<<0;
  return 0;
 } catch(const std::exception&e) {std::cerr<<e.what()<<"\n";return 2;}
}
