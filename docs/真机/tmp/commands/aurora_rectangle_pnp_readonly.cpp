// Offline planar rectangle PnP diagnostic. No ROS, no calibration writes.
#include <opencv2/opencv.hpp>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <vector>

std::vector<cv::Point3d> rectangle(double edge01, double edge12) {
    if (!(edge01>0 && edge12>0)) throw std::runtime_error("invalid rectangle dimensions");
    return {{-edge01/2,edge12/2,0},{edge01/2,edge12/2,0},
            {edge01/2,-edge12/2,0},{-edge01/2,-edge12/2,0}};
}
struct Solution { cv::Vec3d r,t; double rms; bool forward; };
std::vector<Solution> solve(const std::vector<cv::Point3d>& obj,
                          const std::vector<cv::Point2d>& img,
                          const cv::Mat& K, const cv::Mat& D) {
    std::vector<cv::Mat> rv,tv;
    // IPPE supports a planar rectangle. IPPE_SQUARE is deliberately not used.
    cv::solvePnPGeneric(obj,img,K,D,rv,tv,false,cv::SOLVEPNP_IPPE);
    std::vector<Solution> out;
    for(size_t j=0;j<rv.size();++j) {
        cv::Vec3d r=rv[j],t=tv[j]; cv::Matx33d R; cv::Rodrigues(r,R);
        bool forward=true;
        for(const auto& p:obj) { auto q=R*cv::Vec3d(p.x,p.y,p.z)+t; forward &= q[2]>0; }
        std::vector<cv::Point2d> pr; cv::projectPoints(obj,r,t,K,D,pr);
        double e=0; for(size_t i=0;i<pr.size();++i)e+=cv::norm(pr[i]-img[i])*cv::norm(pr[i]-img[i]);
        out.push_back({r,t,std::sqrt(e/pr.size()),forward});
    }
    return out;
}
void vec(const cv::Vec3d& a) { std::cout<<"["<<a[0]<<","<<a[1]<<","<<a[2]<<"]"; }
void solution(const Solution& s) {
    std::cout<<"{\"rms_px\":"<<s.rms<<",\"all_corners_in_front\":"<<(s.forward?"true":"false")<<",\"rvec\":";
    vec(s.r); std::cout<<",\"tvec_m\":";vec(s.t);cv::Matx33d R;cv::Rodrigues(s.r,R);
    std::cout<<",\"normal_camera\":";vec({R(0,2),R(1,2),R(2,2)});std::cout<<"}";
}
int main(int argc,char**argv) {
 try {
    cv::Mat K=(cv::Mat_<double>(3,3)<<418.425,0,328.487,0,419.242,183.36,0,0,1);
    cv::Mat D=cv::Mat::zeros(1,5,CV_64F);
    if(argc==2 && std::string(argv[1])=="--self-test") {
        auto obj=rectangle(.0245,.0249);cv::Vec3d r(.25,-.18,.30),t(.01,.005,.25);
        std::vector<cv::Point2d> img;cv::projectPoints(obj,r,t,K,D,img);
        auto s=solve(obj,img,K,D);
        if(s.size()!=2 || !s[0].forward || s[0].rms>1e-5 || cv::norm(s[0].t-t)>1e-6)
            throw std::runtime_error("synthetic rectangle/IPPE test failed");
        auto scaled=solve(rectangle(.0245*1.01,.0249*1.01),img,K,D);
        if(cv::norm(scaled[0].t-t*1.01)>1e-6)throw std::runtime_error("scale sensitivity test failed");
        cv::Matx33d R;cv::Rodrigues(s[0].r,R);cv::Matx33d expected;cv::Rodrigues(r,expected);
        if(cv::norm(cv::Mat(R-expected))>1e-5)throw std::runtime_error("corner-order recovery test failed");
        std::cout<<"rectangle recovery, two solutions, cheirality, axis order and scale tests passed\n";return 0;
    }
    if(argc!=2)throw std::runtime_error("usage: aurora_rectangle_pnp_readonly CONFIG.json | --self-test");
    cv::FileStorage fs(argv[1],cv::FileStorage::READ);
    if(!fs.isOpened())throw std::runtime_error("cannot open input");
    std::vector<double> kval,dval;fs["K"]>>kval;fs["D"]>>dval;
    if(kval.size()!=9 || dval.size()!=5)throw std::runtime_error("expected RGB K9 D5");
    K=cv::Mat(kval).reshape(1,3).clone();D=cv::Mat(dval).reshape(1,1).clone();
    std::cout<<std::setprecision(14)<<"{\"solver\":\"SOLVEPNP_IPPE_rectangle\",\"frames\":[";
    bool firstframe=true;
    for(const auto& frame:fs["frames"]) {
        int index;frame["index"]>>index;std::vector<cv::Point2d> points;
        for(const auto& q:frame["corners_px"]) {std::vector<double> xy;q>>xy;if(xy.size()!=2)throw std::runtime_error("invalid image point");points.emplace_back(xy[0],xy[1]);}
        if(points.size()!=4)throw std::runtime_error("four points required");
        if(!firstframe)std::cout<<",";firstframe=false;
        std::cout<<"{\"index\":"<<index<<",\"axis_hypotheses\":[";
        for(int axis=0;axis<2;++axis) {
            double a=axis==0?.0245:.0249,b=axis==0?.0249:.0245;
            if(axis)std::cout<<",";
            std::cout<<"{\"edge_01_m\":"<<a<<",\"edge_12_m\":"<<b<<",\"solutions\":[";
            auto sols=solve(rectangle(a,b),points,K,D);
            for(size_t j=0;j<sols.size();++j){if(j)std::cout<<",";solution(sols[j]);}
            std::cout<<"]}";
        }
        std::cout<<"]}";
    }
    std::cout<<"],\"axis_mapping_verified\":false,\"planarity_verified\":false,\"servo_command_sent\":false,\"execution_allowed\":false}\n";
 } catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 2;}
 return 0;
}
