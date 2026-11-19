#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    if (argc != 8) { std::cerr << "usage: IMAGE SIZE FX FY CX CY ORDER(0..7)\n"; return 2; }
    cv::Mat image=cv::imread(argv[1],cv::IMREAD_GRAYSCALE); if(image.empty())return 3;
    double size=std::stod(argv[2]),fx=std::stod(argv[3]),fy=std::stod(argv[4]),cx=std::stod(argv[5]),cy=std::stod(argv[6]); int order=std::stoi(argv[7]);
    cv::Mat K=(cv::Mat_<double>(3,3)<<fx,0,cx,0,fy,cy,0,0,1),D=cv::Mat::zeros(1,5,CV_64F);
    auto dict=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11); auto par=cv::aruco::DetectorParameters::create();
    std::vector<std::vector<cv::Point2f>> c,rej;cv::Mat ids;cv::aruco::detectMarkers(image,dict,c,ids,par,rej);int k=-1;for(int i=0;i<ids.rows;i++)if(ids.at<int>(i)==100){k=i;break;}if(k<0)return 4;
    double h=size/2;std::vector<cv::Point3f> base={{-float(h),float(h),0},{float(h),float(h),0},{float(h),-float(h),0},{-float(h),-float(h),0}};
    int orders[8][4]={{0,1,2,3},{1,2,3,0},{2,3,0,1},{3,0,1,2},{0,3,2,1},{3,2,1,0},{2,1,0,3},{1,0,3,2}};
    std::vector<cv::Point3f> obj(4);for(int i=0;i<4;i++)obj[i]=base[orders[order][i]];
    cv::Mat rv,tv;bool ok=cv::solvePnP(obj,c[k],K,D,rv,tv,false,cv::SOLVEPNP_IPPE_SQUARE);if(!ok)ok=cv::solvePnP(obj,c[k],K,D,rv,tv,false,cv::SOLVEPNP_ITERATIVE);if(!ok)return 5;
    std::vector<cv::Point2f> pr;cv::projectPoints(obj,rv,tv,K,D,pr);double e=0;for(int i=0;i<4;i++){auto d=pr[i]-c[k][i];e+=d.dot(d);}e=std::sqrt(e/4);
    std::cout<<std::setprecision(12)<<"{\"order\":"<<order<<",\"rms_px\":"<<e<<",\"rvec\":["<<rv.at<double>(0)<<","<<rv.at<double>(1)<<","<<rv.at<double>(2)<<"],\"tvec_m\":["<<tv.at<double>(0)<<","<<tv.at<double>(1)<<","<<tv.at<double>(2)<<"]}\n";
}
