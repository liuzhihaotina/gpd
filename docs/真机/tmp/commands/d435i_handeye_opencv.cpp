#include <opencv2/calib3d.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

struct Row { cv::Mat Rg, tg, Rt, tt; };

static cv::Mat mat3(const std::vector<double>& v) {
    return (cv::Mat_<double>(3,3) << v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]);
}
static cv::Mat vec3(const std::vector<double>& v) {
    return (cv::Mat_<double>(3,1) << v[0],v[1],v[2]);
}
static std::vector<double> slice(const std::vector<double>& v, size_t a, size_t b) {
    return std::vector<double>(v.begin()+a, v.begin()+b);
}
static std::vector<double> parse_line(const std::string& line) {
    std::stringstream ss(line); std::vector<double> v; std::string x;
    while (std::getline(ss,x,',')) v.push_back(std::stod(x));
    return v;
}
int main(int argc,char**argv){
    if(argc!=4){std::cerr<<"usage: d435i_handeye_opencv INPUT.csv OUTPUT.txt METHOD(tsai|park|horaud)\n";return 2;}
    std::ifstream f(argv[1]); std::string line; std::vector<Row> rows;
    while(std::getline(f,line)){
        if(line.empty()||line[0]=='#')continue;
        auto v=parse_line(line); if(v.size()!=24){std::cerr<<"bad row size="<<v.size()<<"\n";return 3;}
        Row r; r.Rg=mat3(slice(v,0,9)); r.tg=vec3(slice(v,9,12));
        r.Rt=mat3(slice(v,12,21)); r.tt=vec3(slice(v,21,24)); rows.push_back(r);
    }
    if(rows.size()<3){std::cerr<<"too few rows\n";return 4;}
    std::vector<cv::Mat> Rg,tg,Rt,tt; for(auto&r:rows){Rg.push_back(r.Rg);tg.push_back(r.tg);Rt.push_back(r.Rt);tt.push_back(r.tt);}
    cv::HandEyeCalibrationMethod method=cv::CALIB_HAND_EYE_TSAI; std::string m=argv[3];
    if(m=="park")method=cv::CALIB_HAND_EYE_PARK; else if(m=="horaud")method=cv::CALIB_HAND_EYE_HORAUD;
    cv::Mat R,t; cv::calibrateHandEye(Rg,tg,Rt,tt,R,t,method);
    std::ofstream o(argv[2]); o<<std::setprecision(17);
    for(int i=0;i<3;i++){for(int j=0;j<3;j++){if(i||j)o<<",";o<<R.at<double>(i,j);}o<<"\n";}
    o<<t.at<double>(0)<<","<<t.at<double>(1)<<","<<t.at<double>(2)<<"\n";
    std::cout<<"method="<<m<<" samples="<<rows.size()<<"\n";
    std::cout<<R<<"\n"<<t<<"\n";
}
