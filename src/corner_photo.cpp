#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>
#include <stdio.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <iostream>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <string>

#include "common.h"

using namespace std;

void writeData(const string filename, const float x, const float y, uint mode);

cv::Mat gray_img, src_img;
cv::RNG  random_number_generator;
string photo_path, output_name, intrinsic_path;

void writeData(const string filename, const float x, const float y, uint mode) {
    ofstream outfile(filename.c_str(), ios_base::app);
    if (!outfile) {
        cout << "Can not open the file: " << filename << endl;
        exit(0);
    }
    switch(mode) {
        case(0):
            outfile << "photo" << endl;
            outfile << "1" << endl;
            break;
        case(1):
            outfile << "2" << endl;
            break;
        case(2):
            outfile << "3" << endl;
            break;
        case(3):
            outfile << "4" << endl;
            break;
        default:
            cout << "[writeData] - Code error, unknown mode" << endl;
            exit(0);
    }
    outfile << float2str(x) << "        " << float2str(y) << endl;
}

void getParameters() {
    cout << "Get the parameters from the launch file" << endl;

    if (!ros::param::get("input_photo_path", photo_path)) {
        cout << "Can not get the value of input_photo_path" << endl;
        exit(1);
    }
    if (!ros::param::get("ouput_path", output_name)) {
        cout << "Can not get the value of ouput_path" << endl;
        exit(1);
    }
    if (!ros::param::get("intrinsic_path", intrinsic_path)) {
        cout << "Can not get the value of intrinsic_path" << endl;
        exit(1);
    }
}

// 全局鼠标坐标缓存
cv::Point mouse_pt(0,0);
// 存储鼠标点击的角点
std::vector<cv::Point2f> click_corners;

// 鼠标回调：移动更新坐标，左键点击采集角点
void mouseEvent(int event, int x, int y, int flags, void*)
{
    mouse_pt.x = x;
    mouse_pt.y = y;
    // 左键按下，记录当前点
    if (event == cv::EVENT_LBUTTONDOWN)
    {
        click_corners.emplace_back((float)x, (float)y);
        std::cout << "Clicked corner: " << x << " " << y << std::endl;
    }
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "cornerPhoto");
    getParameters();

    src_img = cv::imread(photo_path);

    if(src_img.empty()) {  // use the file name to search the photo
        cout << "No Picture found by filename: " << photo_path << endl;
        return 0;
    }

    vector<float> intrinsic;
    getIntrinsic(intrinsic_path, intrinsic);
    vector<float> distortion;
    getDistortion(intrinsic_path, distortion);

	// set intrinsic parameters of the camera
    cv::Mat cameraMatrix = cv::Mat::eye(3, 3, CV_64F);
    cameraMatrix.at<double>(0, 0) = intrinsic[0];
    cameraMatrix.at<double>(0, 2) = intrinsic[2];
    cameraMatrix.at<double>(1, 1) = intrinsic[4];
    cameraMatrix.at<double>(1, 2) = intrinsic[5];

	// set radial distortion and tangential distortion
    cv::Mat distCoeffs = cv::Mat::zeros(4, 1, CV_64F);
    distCoeffs.at<double>(0, 0) = distortion[0];
    distCoeffs.at<double>(1, 0) = distortion[1];
    distCoeffs.at<double>(2, 0) = distortion[2];
    distCoeffs.at<double>(3, 0) = distortion[3];
    // distCoeffs.at<double>(4, 0) = distortion[4];

    cv::Mat view, rview, map1, map2;
    cv::Size imageSize = src_img.size();
    cv::Mat R = cv::Mat::eye(3,3,CV_64F);
    // cv::initUndistortRectifyMap(cameraMatrix, distCoeffs, cv::Mat(),cv::getOptimalNewCameraMatrix(cameraMatrix, distCoeffs, imageSize, 1, imageSize, 0), imageSize, CV_16SC2, map1, map2);
    cv::fisheye::initUndistortRectifyMap(
        cameraMatrix, distCoeffs, R, cameraMatrix, // 新内参沿用原内参，如需裁切再改
        imageSize, CV_16SC2, map1, map2
    );
    cv::Mat raw_img = src_img.clone();
    cv::remap(src_img, src_img, map1, map2, cv::INTER_LINEAR);  // correct the distortion

    cout << "Please note the four corners, and then tap a random key to give the coordinate" << endl;
    // cv::namedWindow("source", CV_WINDOW_KEEPRATIO);
    cv::namedWindow("source");
    cv::setMouseCallback("source", mouseEvent);
    // cv::imshow("source", src_img);
    // cv::waitKey(0);
    while (true)
    {
        cv::Mat show = src_img.clone();
        // 绘制实时鼠标坐标
        std::string coord_text = "X:" + std::to_string(mouse_pt.x) + " Y:" + std::to_string(mouse_pt.y);
        cv::putText(show, coord_text, cv::Point(12, 32), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0,255,0), 2);
        // 绘制已点击的角点
        for (auto &pt : click_corners)
        {
            cv::circle(show, pt, 3, cv::Scalar(0,0,255), 2);
        }
        cv::imshow("source", show);
        int key = cv::waitKey(20);
        if (key >= 0) break; // 按任意键结束看图采点
    }
    cv::destroyWindow("source");
    vector<cv::Point2f> corners = click_corners;
    cout << "Give the corner coordinate, finish by 0 0" << endl;
    if (corners.empty())
    {
        cout << "未鼠标点击采集，请手动输入角点坐标，输入 0 0 结束" << endl;
        while(1) {
            cv::Point2f p;
            cin >> p.x >> p.y;
            if(p.x < 0.1 && p.y < 0.1) break;
            corners.push_back(p);
        }
    }
    if (!corners.size()) {
        cout << "No input corners, end process" << endl;
        return 0;
    }
    if (corners.size() > 4)
    {
        cout << "Warning: only first 4 corners will be saved!" << endl;
        corners.resize(4);
    }
    else if (corners.size() < 4)
    {
        cout << "Error: need at least 4 corners!" << endl;
        return 0;
    }
    cv::Size winSize = cv::Size(5, 5);
	cv::Size zerozone = cv::Size(-1, -1);
    cv::TermCriteria criteria = cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 40, 0.001);
    
    // cv::namedWindow("output", CV_WINDOW_KEEPRATIO);
    cv::namedWindow("output");
    cv::cvtColor(src_img, gray_img, cv::COLOR_BGR2GRAY);
    cv::cornerSubPix(gray_img, corners, winSize, zerozone, criteria);

    cv::Mat result_img = src_img.clone();
    for(uint t = 0; t < corners.size(); ++t) {
        cv::circle(result_img, corners[t], 3, cv::Scalar(random_number_generator.uniform(0, 255), random_number_generator.uniform(0, 255), random_number_generator.uniform(0, 255)), 1, 8, 0);
        printf("(%.3f %.3f)", corners[t].x, corners[t].y);
        writeData(output_name, corners[t].x, corners[t].y, t);
    }
    
    cout << endl << "Result saved, tap a random key to finish the process" << endl;
    cv::namedWindow("output");
    imshow("output", result_img);
    cv::waitKey(0);
    return 0;
}







