// Offline scene motion audit: forward/backward LK, ROI correlation, background
// homography. No ROS, robot connections or calibration writes.
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>

struct Region { std::string name; cv::Rect rect; bool background; };
const std::vector<Region> regions={
 {"marker_and_border",{330,165,100,85},false},
 {"white_weight",{170,65,170,275},true},
 {"purple_weight",{440,65,190,180},true},
 {"right_box",{475,250,165,150},true},
 {"paper_upper_line",{338,108,104,42},true},
 {"paper_lower_line",{337,285,130,55},true},
 {"upper_scene",{20,5,405,60},true},
 {"left_paper",{5,120,160,230},true}};

double median(std::vector<double> v){if(v.empty())return 0;std::sort(v.begin(),v.end());size_t k=v.size()/2;return v.size()%2?v[k]:(v[k-1]+v[k])/2;}
void point(cv::FileStorage& fs,cv::Point2f p){fs<<"["<<double(p.x)<<double(p.y)<<"]";}
int main(int argc,char**argv){
 try{
 if(argc!=4)throw std::runtime_error("usage: ref.png repeat.png report.json");
 cv::Mat a=cv::imread(argv[1],0),b=cv::imread(argv[2],0);
 if(a.empty()||b.empty()||a.size()!=b.size()||a.cols!=640||a.rows!=400)throw std::runtime_error("expected equal 640x400 images");
 cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
 std::vector<cv::Point2f> allsrc,alldst,weightsrc,weightdst;
 fs<<"regions"<<"[";
 for(auto region:regions){
  cv::Mat mask=cv::Mat::zeros(a.size(),CV_8U);mask(region.rect).setTo(255);
  std::vector<cv::Point2f> src,dst,back;cv::goodFeaturesToTrack(a,src,160,.008,5,mask,5);
  std::vector<uchar> status,reverse;std::vector<float> err,errback;
  if(!src.empty()){
   cv::calcOpticalFlowPyrLK(a,b,src,dst,status,err,{21,21},3,cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001));
   cv::calcOpticalFlowPyrLK(b,a,dst,back,reverse,errback,{21,21},3,cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001));
  }
  std::vector<double> dx,dy,fb;
  fs<<"{"<<"name"<<region.name<<"roi_xywh"<<"["<<region.rect.x<<region.rect.y<<region.rect.width<<region.rect.height<<"]"<<"detected_features"<<int(src.size())<<"tracks"<<"[";
  for(size_t i=0;i<src.size();i++){
   double e=cv::norm(src[i]-back[i]);
   if(!status[i]||!reverse[i]||e>.3||err[i]>20||cv::norm(dst[i]-src[i])>12)continue;
   dx.push_back(dst[i].x-src[i].x);dy.push_back(dst[i].y-src[i].y);fb.push_back(e);
   fs<<"{"<<"source_px";point(fs,src[i]);fs<<"repeat_px";point(fs,dst[i]);fs<<"fb_error_px"<<e<<"lk_patch_error"<<double(err[i])<<"}";
   if(region.background){allsrc.push_back(src[i]);alldst.push_back(dst[i]);}
   if(region.name=="white_weight"||region.name=="purple_weight"||region.name=="right_box"){
    weightsrc.push_back(src[i]);weightdst.push_back(dst[i]);
   }
  }
  fs<<"]"<<"accepted_features"<<int(dx.size());
  if(!dx.empty()){
   double mx=median(dx),my=median(dy);std::vector<double> residual;
   for(size_t i=0;i<dx.size();i++)residual.push_back(std::hypot(dx[i]-mx,dy[i]-my));
   fs<<"median_dx_px"<<mx<<"median_dy_px"<<my<<"median_residual_px"<<median(residual)<<"median_fb_error_px"<<median(fb);
  }
  // Independent translation-only ROI alignment. On weak/repetitive texture it
  // is diagnostic, not an accepted physical motion measurement.
  cv::Mat warp=cv::Mat::eye(2,3,CV_32F);
  try{
   cv::Mat ra,rb;a(region.rect).convertTo(ra,CV_32F,1./255);b(region.rect).convertTo(rb,CV_32F,1./255);
   double corr=cv::findTransformECC(ra,rb,warp,cv::MOTION_TRANSLATION,cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,100,1e-7));
   fs<<"ecc_translation_diagnostic"<<"{"<<"correlation"<<corr<<"dx_px"<<double(warp.at<float>(0,2))<<"dy_px"<<double(warp.at<float>(1,2))<<"}";
  }catch(const cv::Exception&){fs<<"ecc_failed"<<true;}
  fs<<"}";
 }
 fs<<"]"<<"background_track_count"<<int(allsrc.size());
 if(allsrc.size()>=12){
  cv::Mat inliers;cv::Mat H=cv::findHomography(allsrc,alldst,cv::RANSAC,.6,inliers,3000,.999);
  if(!H.empty()){
   fs<<"background_homography"<<H<<"homography_inliers"<<cv::countNonZero(inliers);
   std::vector<cv::Point2f> pred;cv::perspectiveTransform(allsrc,pred,H);std::vector<double> residual;
   for(size_t i=0;i<pred.size();i++)if(inliers.at<uchar>(int(i)))residual.push_back(cv::norm(pred[i]-alldst[i]));
   fs<<"homography_inlier_residual_median_px"<<median(residual);
  }
 }
 if(weightsrc.size()>=12){
  cv::Mat inliers;cv::Mat H=cv::findHomography(weightsrc,weightdst,cv::RANSAC,.6,inliers,3000,.999);
  if(!H.empty()){
   fs<<"weight_only_homography"<<H<<"weight_track_count"<<int(weightsrc.size())<<"weight_homography_inliers"<<cv::countNonZero(inliers);
   std::vector<cv::Point2f> pred;cv::perspectiveTransform(weightsrc,pred,H);std::vector<double> residual;
   for(size_t i=0;i<pred.size();i++)if(inliers.at<uchar>(int(i)))residual.push_back(cv::norm(pred[i]-weightdst[i]));
   fs<<"weight_homography_inlier_residual_median_px"<<median(residual);
  }
 }
 fs<<"servo_command_sent"<<false<<"execution_allowed"<<false;
 return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 2;}
}
