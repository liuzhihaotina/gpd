// Offline lighting sensitivity audit for acrylic two-patch scene v1.
// Three representations and thresholded shape centers; no ROS/network/motion.
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
struct Patch{std::string name;cv::Rect box;};
static double sub(double l,double c,double r){
 double d=l-2*c+r;return std::abs(d)<1e-9?0:std::clamp(.5*(l-r)/d,-1.,1.);
}
static cv::Mat representation(const cv::Mat& gray,int mode){
 cv::Mat f;gray.convertTo(f,CV_32F);
 if(mode==1){cv::Mat smooth;cv::GaussianBlur(f,smooth,{0,0},5);return f-smooth;}
 if(mode==2){cv::Mat gx,gy,mag;cv::GaussianBlur(f,f,{0,0},.7);
  cv::Sobel(f,gx,CV_32F,1,0,3);cv::Sobel(f,gy,CV_32F,0,1,3);cv::magnitude(gx,gy,mag);return mag;}
 return f;
}
static void shape(cv::FileStorage& fs,const cv::Mat& gray,const cv::Rect& box){
 cv::Mat patch=gray(box),binary;
 double threshold=cv::threshold(patch,binary,0,255,cv::THRESH_BINARY_INV|cv::THRESH_OTSU);
 fs<<"otsu_threshold"<<threshold<<"threshold_sensitivity"<<"[";
 for(int offset:{-10,0,10}){
  cv::threshold(patch,binary,std::clamp(threshold+offset,0.,255.),255,cv::THRESH_BINARY_INV);
  cv::Mat labels,stats,centroids;int n=cv::connectedComponentsWithStats(binary,labels,stats,centroids,8,CV_32S);
  int best=-1,area=0;
  for(int i=1;i<n;i++)if(stats.at<int>(i,cv::CC_STAT_AREA)>area){best=i;area=stats.at<int>(i,cv::CC_STAT_AREA);}
  fs<<"{"<<"threshold_offset"<<offset<<"component_pixels"<<area;
  if(best>=0)fs<<"centroid_image_px"<<"["<<centroids.at<double>(best,0)+box.x<<centroids.at<double>(best,1)+box.y<<"]";
  fs<<"}";
 }
 fs<<"]";
}
int main(int argc,char**argv){try{
 if(argc!=4)throw std::runtime_error("usage: reference.png target.png output.json");
 cv::Mat a=cv::imread(argv[1],0),b=cv::imread(argv[2],0);
 if(a.empty()||b.empty()||a.size()!=b.size()||a.cols!=640||a.rows!=400)
  throw std::runtime_error("expected equal 640x400 images");
 Patch patches[]={{"upper_symbol",{355,28,78,50}}, {"lower_symbol",{277,132,51,57}}};
 const char*names[]={"gray_ncc","highpass_ncc","gradient_magnitude_ncc"};
 cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
 if(!fs.isOpened())throw std::runtime_error("output unavailable");
 fs<<"schema"<<"aurora-patch-lighting-audit-v1"<<"patches"<<"[";
 for(auto p:patches){
  fs<<"{"<<"name"<<p.name<<"methods"<<"[";
  cv::Rect search(p.box.x-8,p.box.y-8,p.box.width+16,p.box.height+16);
  for(int mode=0;mode<3;mode++){
   cv::Mat x=representation(a,mode),y=representation(b,mode),scores;
   cv::matchTemplate(y(search),x(p.box),scores,cv::TM_CCOEFF_NORMED);
   double minv,maxv;cv::Point peak;cv::minMaxLoc(scores,&minv,&maxv,nullptr,&peak);
   bool boundary=peak.x==0||peak.y==0||peak.x==scores.cols-1||peak.y==scores.rows-1;
   double dx=peak.x-8,dy=peak.y-8,second=-1;
   if(!boundary){dx+=sub(scores.at<float>(peak.y,peak.x-1),maxv,scores.at<float>(peak.y,peak.x+1));
    dy+=sub(scores.at<float>(peak.y-1,peak.x),maxv,scores.at<float>(peak.y+1,peak.x));}
   for(int iy=0;iy<scores.rows;iy++)for(int ix=0;ix<scores.cols;ix++)
    if(std::hypot(ix-peak.x,iy-peak.y)>3)second=std::max(second,double(scores.at<float>(iy,ix)));
   cv::Scalar mean,sd;cv::meanStdDev(x(p.box),mean,sd);
   bool available=!boundary&&maxv>=.85&&maxv-second>=.02&&sd[0]>1;
   fs<<"{"<<"method"<<names[mode]<<"dx_px"<<dx<<"dy_px"<<dy<<"norm_px"<<std::hypot(dx,dy)
     <<"correlation"<<maxv<<"peak_margin"<<maxv-second<<"boundary_peak"<<int(boundary)
     <<"diagnostic_match_available"<<int(available)<<"}";
  }
  fs<<"]"<<"reference_shape"<<"{";shape(fs,a,p.box);fs<<"}";
  fs<<"target_shape"<<"{";shape(fs,b,p.box);fs<<"}"<<"}";
 }
 fs<<"]"<<"physical_motion_proved"<<0<<"lighting_effect_fully_excluded"<<0
   <<"motion_authorized"<<0<<"servo_command_sent"<<0;
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}}
