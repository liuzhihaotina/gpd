// Offline feasibility audit of bare-table texture in this archived 640x400 view.
// Conservative manually inspected ROIs exclude paper, block, tips and borders.
// Numeric image texture never proves the physical reference is fixed to base.
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <iostream>
#include <vector>
struct Region {std::string name;cv::Rect rect;};
int main(int argc,char**argv){try{
 if(argc!=5)throw std::runtime_error("usage: source.png target.png report.json annotated.png");
 cv::Mat ac=cv::imread(argv[1]),bc=cv::imread(argv[2]),a,b;
 if(ac.empty()||bc.empty()||ac.size()!=bc.size()||ac.cols!=640||ac.rows!=400)
  throw std::runtime_error("expected 640x400 image pair");
 cv::cvtColor(ac,a,cv::COLOR_BGR2GRAY);cv::cvtColor(bc,b,cv::COLOR_BGR2GRAY);
 // Image-specific conservative layout, not a general paper detector. 13px
 // inset protects full LK patch from paper edges and image boundaries.
 const std::vector<Region> regions={{"bare_table_top",{20,12,600,40}},
                                   {"bare_table_left",{10,85,45,135}}};
 cv::Mat marked=ac.clone();cv::FileStorage fs(argv[3],cv::FileStorage::WRITE|cv::FileStorage::FORMAT_JSON);
 if(!fs.isOpened())throw std::runtime_error("cannot open report");
 fs<<"schema"<<"aurora-external-reference-texture-inventory-v1"<<"regions"<<"[";
 int usable=0;
 for(const auto&r:regions){
  cv::Mat mask=cv::Mat::zeros(a.size(),CV_8U);
  cv::Rect inner(r.rect.x+13,r.rect.y+13,r.rect.width-26,r.rect.height-26);mask(inner).setTo(255);
  std::vector<cv::Point2f> src,dst,back;std::vector<uchar> ok,reverse;std::vector<float> err,errback;
  cv::goodFeaturesToTrack(a,src,150,.01,6,mask,5);
  int accepted=0;std::vector<double> dx,dy;
  if(!src.empty()){
   // Single pyramid level: higher levels could include paper pixels despite
   // an inset full-resolution patch. Large-motion matching is not attempted.
   cv::calcOpticalFlowPyrLK(a,b,src,dst,ok,err,{21,21},0,
     {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
   cv::calcOpticalFlowPyrLK(b,a,dst,back,reverse,errback,{21,21},0,
     {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,50,.001});
   for(size_t k=0;k<src.size();k++){
    cv::circle(marked,src[k],2,{0,255,255},-1);
    if(!ok[k]||!reverse[k]||!inner.contains(dst[k])||cv::norm(src[k]-back[k])>.3||
       err[k]>20||cv::norm(dst[k]-src[k])>4)continue;
    accepted++;dx.push_back(dst[k].x-src[k].x);dy.push_back(dst[k].y-src[k].y);
   }
  }
  bool candidate=accepted>=12;if(candidate)usable++;
  cv::rectangle(marked,r.rect,{0,255,0},1);
  cv::putText(marked,r.name+":"+std::to_string(accepted),{r.rect.x,r.rect.y+11},
              cv::FONT_HERSHEY_SIMPLEX,.32,{0,255,0},1);
  fs<<"{"<<"name"<<r.name<<"roi_xywh"<<"["<<r.rect.x<<r.rect.y<<r.rect.width<<r.rect.height<<"]"
    <<"detected_features"<<int(src.size())<<"accepted_tracks"<<accepted<<"candidate_texture_available"<<int(candidate);
  if(accepted){
   std::sort(dx.begin(),dx.end());std::sort(dy.begin(),dy.end());
   double mx=dx[dx.size()/2],my=dy[dy.size()/2];
   fs<<"dx_median_px"<<mx<<"dy_median_px"<<my;
   // Pairwise dx/dy order is lost above; report separate robust component
   // spreads rather than inventing a vector residual from sorted arrays.
   std::vector<double> ex,ey;
   for(double v:dx)ex.push_back(std::abs(v-mx));
   for(double v:dy)ey.push_back(std::abs(v-my));
   std::sort(ex.begin(),ex.end());std::sort(ey.begin(),ey.end());
   fs<<"dx_mad_px"<<ex[ex.size()/2]<<"dy_mad_px"<<ey[ey.size()/2];
  }
  fs<<"}";
 }
 fs<<"]"<<"usable_spatial_regions"<<usable<<"image_reference_measurable"<<int(usable>=2)
   <<"physical_reference_stationarity_verified"<<0<<"scene_specific_manual_ROIs"<<1
   <<"execution_allowed"<<0<<"servo_command_sent"<<0;
 if(!cv::imwrite(argv[4],marked))throw std::runtime_error("cannot save annotated image");
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}}
