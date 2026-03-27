/**
 * @file locator.h
 * @author zmsbruce (zmsbruce@163.com)
 * @brief The file defines the `Locator` class, which performs robot
 * localization by processing point cloud data. It integrates depth images,
 * performs clustering, and searches for robots within the analyzed data using
 * sensor fusion techniques.
 * @date 2024-03-27
 *
 * @copyright (c) 2024 HITCRT
 * All rights reserved.
 *
 */

#pragma once

#define Ga 9.7883  
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>

#include <deque>
#include <functional>
#include <opencv2/opencv.hpp>
#include <unordered_map>
#include <utility>

#include "robot/robot.h"

 

namespace radar {

/**
 * @brief Hash function for `cv::Point2i`.
 *
 * This struct defines a hash function for `cv::Point2i` objects. It combines
 * the hash values of the point's x and y using the XOR (^) operator.
 */
struct CvPoint2iHash {
    std::size_t operator()(const cv::Point2i& pt) const {
        std::size_t hx = std::hash<int>{}(pt.x);
        std::size_t hy = std::hash<int>{}(pt.y);
        return hx ^ hy;
    }
};

/**
 * @brief Class for robot localization using sensor fusion of point cloud data.
 *
 * The Locator class performs robot localization by processing point cloud data.
 * It integrates depth images from the point cloud, performs clustering to
 * identify objects, and searches for robots within the analyzed data.
 */
class Locator {
   public:
    friend class Radar;

    Locator() = delete;

    // Locator(int image_width, int image_height, const cv::Matx33f& intrinsic,
    //         const cv::Matx44f& lidar_to_camera,
    //         const cv::Matx44f& world_to_camera, float zoom_factor = 0.5f,
    //         size_t queue_size = 3, float min_depth_diff = 1000,
    //         float max_depth_diff = 30000, float cluster_tolerance = 400,
    //         int min_cluster_size = 8, int max_cluster_size = 1000,
    //         float max_distance = 30000);
    Locator(int image_width, int image_height, const cv::Matx33f& intrinsic,
            const cv::Matx44f& lidar_to_camera,
            const cv::Matx44f& world_to_camera, float zoom_factor = 0.5f,
            size_t queue_size = 3, float min_depth_diff = 500,
            float max_depth_diff = 4000, float cluster_tolerance = 400,
            int min_cluster_size = 8, int max_cluster_size = 1000,
            float max_distance = 30000);    
    struct Bullet{
        double x;     // x 坐标
        double y;     // y 坐标
        double v;     // v_3 飞行速度绝对值
        double theta; // theta 飞行角度 水平为0度 垂直为90度
    };
    void update(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, const cv::Mat& image) noexcept;

    void showDepthImages(const cv::Mat& image) noexcept;

    void cluster() noexcept;

    void search(std::vector<Robot>& robot) noexcept;

    float get_angle() noexcept;

    double getAngle_RungeKutta4_Dichotomy(cv::Point3f xyz_world) noexcept;
    double getAngle_RungeKutta4_Dichotomy(double distance, double z) noexcept;
    Eigen::Vector2d RungeKutta4(double& theta, double& stop_iterate_x) noexcept;

    Eigen::Vector2d calcPitchYaw(Eigen::Vector3d &xyz)
    {
        Eigen::Vector2d angle;
        // Yaw(逆时针)
        // Pitch(目标在上方为正)
        angle << calcPitch(xyz), calcYaw(xyz);
        return angle;
    }
    double calcYaw(Eigen::Vector3d &xyz)
    {
        return atan2(xyz[1], xyz[0]) * 180 / CV_PI;
    }
    double calcPitch(Eigen::Vector3d &xyz)
    {
        return (atan2(xyz[2], sqrt(xyz[0] * xyz[0] + xyz[1] * xyz[1])) * 180 / CV_PI);
    }
    static void onMouse(int event, int x, int y, int flags, void* userdata) {
        if (event == cv::EVENT_LBUTTONDOWN) {
            Locator* locator = static_cast<Locator*>(userdata);
            locator->clicked_pixel_ = cv::Point(x, y);
            locator->is_clicked_ = true;

            // 记录点击标记（新增）
            ClickMarker marker;
            marker.point = cv::Point(x, y);
            marker.text = "(" + std::to_string(x) + ", " + std::to_string(y) + ")";
            // 计算文本位置（与原逻辑一致）
            marker.text_anchor = marker.point;
            if (marker.text_anchor.y < 30) {
                marker.text_anchor.y += 25;
            } else {
                marker.text_anchor.y -= 15;
            }
            marker.text_anchor.x += 5;
            marker.color = cv::Scalar(0, 255, 0);  // 绿色
            locator->click_markers_.push_back(marker);
        }
    }
    cv::Point3f robot_lidar_location, robot_world_location, hero_lidar_location;
   private:
    struct ClickMarker {
        cv::Point point;        // 点击坐标
        cv::Point text_anchor;  // 文本位置
        std::string text;       // 显示文本
        cv::Scalar color;       // 标记颜色
    };
    std::vector<ClickMarker> click_markers_;  // 所有点击标记
    cv::Point clicked_pixel_;   // 存储点击的像素坐标
    bool is_clicked_ = false;   // 点击标志位
    cv::Point3f cameraToLidar(const cv::Point3f& point) const noexcept;
    cv::Point3f lidarToWorld(const cv::Point3f& point) const noexcept;
    cv::Point3f lidarToCamera(const cv::Point3f& point) const noexcept;
    void search(Robot& robot) noexcept;
    cv::Rect zoom(const cv::Rect& rect) const noexcept;
    int image_width_, image_height_;
    float zoom_factor_;
    int image_width_zoomed_, image_height_zoomed_;
    size_t queue_size_;
    cv::Matx33f intrinsic_, intrinsic_inv_;
    cv::Matx44f lidar_to_camera_transform_;
    cv::Matx31f camera_to_lidar_translate_;
    cv::Matx33f camera_to_lidar_rotate_;
    cv::Matx44f camera_to_world_transform_;
    float min_depth_diff_, max_depth_diff_;
    float max_distance_;
    cv::Mat depth_image_, background_depth_image_, diff_depth_image_;
    std::deque<cv::Mat> depth_images_;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> cluster_extractor_;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree_;
    std::unordered_map<cv::Point2i, int, CvPoint2iHash> point_index_map_;
    std::map<int, int> index_cluster_map_;
    std::vector<pcl::PointIndices> clusters_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_foreground_;

    double bullet_speed = 15.7; 
    double delay_time = 0.019; // 发弹延迟、通信延迟等较为固定延迟 
};

}  // namespace radar