#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    if (argc != 7) {
        std::cerr << "usage: d435i_marker_pose IMAGE MARKER_SIZE FX FY CX CY\n";
        return 2;
    }
    const std::string image_path = argv[1];
    const double marker_size = std::stod(argv[2]);
    const double fx = std::stod(argv[3]);
    const double fy = std::stod(argv[4]);
    const double cx = std::stod(argv[5]);
    const double cy = std::stod(argv[6]);

    cv::Mat image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        std::cerr << "image_read_failed\n";
        return 3;
    }
    cv::Mat camera = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
    auto params = cv::aruco::DetectorParameters::create();
    params->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    params->cornerRefinementWinSize = 5;
    params->cornerRefinementMaxIterations = 50;
    params->cornerRefinementMinAccuracy = 0.01;
    std::vector<std::vector<cv::Point2f>> corners, rejected;
    cv::Mat ids;
    cv::aruco::detectMarkers(image, dictionary, corners, ids, params, rejected);
    int index = -1;
    for (int i = 0; i < ids.rows; ++i) {
        if (ids.at<int>(i) == 100) { index = i; break; }
    }
    if (index < 0) {
        std::cerr << "marker_not_found ids=";
        for (int i = 0; i < ids.rows; ++i) std::cerr << ids.at<int>(i) << ",";
        std::cerr << "\n";
        return 4;
    }

    const double h = marker_size / 2.0;
    // Detector order for this AprilTag is BL, TL, TR, BR. IPPE_SQUARE
    // requires clockwise square order, so reorder image points to TL, TR,
    // BR, BL and use the same physical point order.
    std::vector<cv::Point2f> image_points = {
        corners[index][1], corners[index][2], corners[index][3], corners[index][0]
    };
    std::vector<cv::Point3f> object_points = {
        {-static_cast<float>(h),  static_cast<float>(h), 0.0f},
        { static_cast<float>(h),  static_cast<float>(h), 0.0f},
        { static_cast<float>(h), -static_cast<float>(h), 0.0f},
        {-static_cast<float>(h), -static_cast<float>(h), 0.0f}
    };
    cv::Mat rvec, tvec;
    bool ok = cv::solvePnP(object_points, image_points, camera, distortion,
                           rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
    if (!ok) ok = cv::solvePnP(object_points, corners[index], camera, distortion,
                                rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
    if (!ok) { std::cerr << "solvepnp_failed\n"; return 5; }
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points, rvec, tvec, camera, distortion, projected);
    double sum2 = 0.0;
    for (size_t i = 0; i < projected.size(); ++i) {
        cv::Point2f d = projected[i] - image_points[i];
        sum2 += d.dot(d);
    }
    const double rms = std::sqrt(sum2 / projected.size());
    std::cout << std::setprecision(12);
    std::cout << "{\"marker_id\":100,\"rms_px\":" << rms << ",\"rvec\":["
              << rvec.at<double>(0) << "," << rvec.at<double>(1) << "," << rvec.at<double>(2)
              << "],\"tvec_m\":[" << tvec.at<double>(0) << "," << tvec.at<double>(1) << "," << tvec.at<double>(2)
              << "],\"corners_px\":[";
    for (size_t i = 0; i < corners[index].size(); ++i) {
        if (i) std::cout << ",";
        std::cout << "[" << corners[index][i].x << "," << corners[index][i].y << "]";
    }
    std::cout << "]}\n";
    return 0;
}
