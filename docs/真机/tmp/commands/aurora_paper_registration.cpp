// Offline paper-background registration with held-out tracks. No robot access.
// Model fits exclude the red silhouette, robot tips and image margins.
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
#include <algorithm>
#include <cmath>
static double median(std::vector<double> a){
 if(a.empty())throw std::runtime_error("empty statistics");
 std::sort(a.begin(),a.end());size_t n=a.size();return n%2?a[n/2]:(a[n/2]+a[n/2-1])/2;
}
static cv::Mat redMask(const cv::Mat& bgr){
 cv::Mat m(bgr.size(),CV_8U,cv::Scalar(0));
 for(int y=0;y<bgr.rows;y++)for(int x=0;x<bgr.cols;x++){
  auto p=bgr.at<cv::Vec3b>(y,x);float r=p[2],g=p[1],b=p[0];
  if(r>90&&r>1.35*g&&r>1.35*b&&r-g>25)m.at<uchar>(y,x)=255;
 }
 cv::dilate(m,m,cv::getStructuringElement(cv::MORPH_ELLIPSE,{25,25}));return m;
}
static void point(cv::FileStorage& fs,const cv::Point2f&p){fs<<"["<<double(p.x)<<double(p.y)<<"]";}
int main(int argc,char**argv){try{
 if(argc!=4)throw std::runtime_error("usage: reference.png repeat.png report.json");
 cv::Mat ac=cv::imread(argv[1]),bc=cv::imread(argv[2]),a,b;
 if(ac.empty()||bc.empty()||ac.size()!=bc.size()||ac.cols!=640||ac.rows!=400)
  throw std::runtime_error("expected 640x400 RGB pair");
 cv::cvtColor(ac,a,cv::COLOR_BGR2GRAY);cv::cvtColor(bc,b,cv::COLOR_BGR2GRAY);
 cv::Mat redA=redMask(ac),redB=redMask(bc),mask=cv::Mat::zeros(a.size(),CV_8U);
 mask(cv::Rect(90,80,510,270)).setTo(255);mask.setTo(0,redA);
 std::vector<cv::Point2f> src,dst,back;std::vector<uchar> ok,rev;std::vector<float> err,errback;
 cv::goodFeaturesToTrack(a,src,1800,.01,6,mask,5);
 if(src.empty())throw std::runtime_error("no paper features");
 cv::calcOpticalFlowPyrLK(a,b,src,dst,ok,err,{21,21},3,{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
 cv::calcOpticalFlowPyrLK(b,a,dst,back,rev,errback,{21,21},3,{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
 std::vector<cv::Point2f> trainA,trainB,testA,testB;
 cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
 if(!fs.isOpened())throw std::runtime_error("cannot open output");
 fs<<"schema"<<"aurora-paper-registration-diagnostic-v1"<<"tracks"<<"[";
 for(size_t i=0;i<src.size();i++){
  if(!ok[i]||!rev[i]||cv::norm(src[i]-back[i])>.3||err[i]>20||cv::norm(dst[i]-src[i])>12)continue;
  auto q=dst[i];int x=cvRound(q.x),y=cvRound(q.y);
  if(x<90||x>=600||y<80||y>=350||redB.at<uchar>(y,x))continue;
  // Interleave train/test by spatial cells, not by movement residual.
  bool test=(int(src[i].x/24)+int(src[i].y/24))%3==0;
  if(test){testA.push_back(src[i]);testB.push_back(q);}
  else{trainA.push_back(src[i]);trainB.push_back(q);}
  fs<<"{"<<"source_px";point(fs,src[i]);fs<<"target_px";point(fs,q);
  fs<<"holdout"<<int(test)<<"fb_error_px"<<cv::norm(src[i]-back[i])<<"}";
 }
 fs<<"]"<<"train_count"<<int(trainA.size())<<"holdout_count"<<int(testA.size());
 bool enough=trainA.size()>=40&&testA.size()>=20;
 fs<<"measurement_available"<<int(enough);
 if(enough){
  cv::Mat inliers,H=cv::findHomography(trainA,trainB,cv::RANSAC,.4,inliers,3000,.999);
  if(H.empty())throw std::runtime_error("homography unavailable");
  std::vector<cv::Point2f> predictions;cv::perspectiveTransform(testA,predictions,H);
  std::vector<double> residuals,raw;
  for(size_t i=0;i<testA.size();i++){
   residuals.push_back(cv::norm(predictions[i]-testB[i]));raw.push_back(cv::norm(testA[i]-testB[i]));
  }
  std::sort(residuals.begin(),residuals.end());
  fs<<"homography_source_to_target"<<H<<"train_inliers"<<cv::countNonZero(inliers)
    <<"holdout_raw_shift_median_px"<<median(raw)
    <<"holdout_residual_median_px"<<median(residuals)
    <<"holdout_residual_p95_px"<<residuals[size_t(.95*(residuals.size()-1))];
 }
 fs<<"gripper_or_block_used_to_fit_model"<<0<<"physical_camera_motion_proved"<<0
   <<"execution_allowed"<<0<<"servo_command_sent"<<0;
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}}
