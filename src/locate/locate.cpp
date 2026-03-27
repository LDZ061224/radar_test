/**
 * @file locate.cpp
 * @author zmsbruce (zmsbruce@163.com)
 * @brief The file implements the `Locator` class, which performs robot
 * localization by processing point cloud data. It integrates depth images,
 * performs clustering, and searches for robots within the analyzed data using
 * sensor fusion techniques.
 * @date 2024-03-27
 *
 * @copyright (c) 2024 HITCRT
 * All rights reserved.
 *
 */

#include <algorithm>
#include <cmath>
#include <execution>
#include <iostream>
#include <map>
#include <unordered_set>
#include <opencv2/opencv.hpp>
#include <ranges>
#include "pcl/range_image/range_image.h"
#include "pcl/visualization/range_image_visualizer.h"

#include "locator.h"

namespace radar {

/**
 * @brief Converts a point from the Lidar coordinate system to the world
 * coordinate system.
 *
 * This function takes a point in the Lidar coordinate system and applies the
 * appropriate transformations to convert it to the world coordinate system.
 *
 * @param point The point in the Lidar coordinate system to be converted.
 * @return The corresponding point in the world coordinate system.
 */
cv::Point3f Locator::lidarToWorld(const cv::Point3f& point) const noexcept {
    // 创建一个临时变量来存储转换后的坐标
    cv::Point3f transformed_point;

    // 将临时变量转换为齐次坐标
    cv::Matx41f lidar_coor{point.x, point.y, point.z, 1.0f};

    // 应用变换矩阵
    cv::Matx41f world_coor = camera_to_world_transform_ * lidar_to_camera_transform_ * lidar_coor;
    

    // 将前X、右Y、上Z -> 右X、下Y、前Z
    float x = world_coor(2);   // 原世界Z变为相机X
    float y = world_coor(0);  // 原世界X变为相机Y（符号根据下Y调整）
    float z = -world_coor(1);   // 原世界Y变为相机Z
    transformed_point = cv::Point3f(x, y, z);
    // 返回转换后的坐标
    return cv::Point3f(world_coor(0), world_coor(1), world_coor(2));
}

/**
 * @brief Converts a point from the camera coordinate system to the Lidar
 * coordinate system.
 *
 * This function takes a point in the camera coordinate system and applies the
 * necessary transformations to convert it to the Lidar coordinate system.
 *
 * @param point The point in the camera coordinate system to be converted.
 * @return The corresponding point in the Lidar coordinate system.
 */
cv::Point3f Locator::cameraToLidar(const cv::Point3f& point) const noexcept {
    cv::Matx31f camera_coor{point.x / zoom_factor_, point.y / zoom_factor_,
                            1.0f};
    cv::Matx31f lidar_coor =
        camera_to_lidar_rotate_ *
        (intrinsic_inv_ * point.z * camera_coor + camera_to_lidar_translate_);
    return cv::Point3f(lidar_coor(0), lidar_coor(1), lidar_coor(2));
}

/**
 * @brief Converts a point from the Lidar coordinate system to the camera
 * coordinate system.
 *
 * This function takes a point in the Lidar coordinate system and applies the
 * necessary transformations to convert it to the camera coordinate system.
 *
 * @param point The point in the Lidar coordinate system to be converted.
 * @return The corresponding point in the camera coordinate system.
 */
cv::Point3f Locator::lidarToCamera(const cv::Point3f& point) const noexcept {
    // 将雷达坐标系下的三维点转换为齐次坐标
    cv::Matx41f lidar_coor{point.x, point.y, point.z, 1.0f};
    // 将雷达坐标系下的点转换为相机坐标系下的点
    cv::Matx31f camera_coor =
        intrinsic_ *
        (lidar_to_camera_transform_ * lidar_coor).get_minor<3, 1>(0, 0);
    // 进行透视投影和缩放操作
    // camera_coor(0) 和 camera_coor(1) 分别是相机坐标系下点的 x 和 y 坐标
    // camera_coor(2) 是相机坐标系下点的 z 坐标（深度值）
    // zoom_factor_ 是缩放因子，用于调整图像的缩放比例
    return cv::Point3f(camera_coor(0) * zoom_factor_ / camera_coor(2),
                       camera_coor(1) * zoom_factor_ / camera_coor(2),
                       camera_coor(2));
}

/**
 * @brief Constructs a Locator object with the specified parameters.
 *
 * This constructor initializes a Locator object with the given parameters,
 * including image dimensions, camera intrinsic matrix, Lidar-to-camera
 * transformation matrix, world-to-camera transformation matrix, zoom factor,
 * scale factor, queue size, depth difference thresholds, cluster tolerance,
 * minimum and maximum cluster sizes, and maximum distance.
 *
 * @param image_width The width of the image.
 * @param image_height The height of the image.
 * @param intrinsic The camera intrinsic matrix.
 * @param lidar_to_camera The transformation matrix from Lidar to camera
 * coordinates.
 * @param world_to_camera The transformation matrix from world to camera
 * coordinates.
 * @param zoom_factor The zoom factor to apply to the image, which is used to
 * shrink the size of depth image in order to accelerate speed of processing.
 * @param queue_size The size of the queue of depth images.
 * @param min_depth_diff The minimum depth difference for point cloud
 * differencing.
 * @param max_depth_diff The maximum depth difference for point cloud
 * differencing.
 * @param cluster_tolerance The cluster tolerance for point cloud clustering.
 * @param min_cluster_size The minimum cluster size for point cloud clustering.
 * @param max_cluster_size The maximum cluster size for point cloud clustering.
 * @param max_distance The maximum distance threshold of x-coordinate for point
 * cloud processing.
 */
Locator::Locator(int image_width, int image_height,
                 const cv::Matx33f& intrinsic,
                 const cv::Matx44f& lidar_to_camera,
                 const cv::Matx44f& world_to_camera, float zoom_factor,
                 size_t queue_size, float min_depth_diff, float max_depth_diff,
                 float cluster_tolerance, int min_cluster_size,
                 int max_cluster_size, float max_distance)
    : image_width_{image_width},
      image_height_{image_height},
      zoom_factor_{zoom_factor},
      image_width_zoomed_{static_cast<int>(image_width * zoom_factor)},
      image_height_zoomed_{static_cast<int>(image_height * zoom_factor)},
      queue_size_{queue_size},
      intrinsic_{intrinsic},
      lidar_to_camera_transform_{lidar_to_camera},
      min_depth_diff_{min_depth_diff},
      max_depth_diff_{max_depth_diff},
      max_distance_{max_distance},
      kdtree_{new pcl::search::KdTree<pcl::PointXYZ>()},
      cloud_foreground_{new pcl::PointCloud<pcl::PointXYZ>()} {
    intrinsic_inv_ = intrinsic.inv();
    cv::Matx44f camera_to_lidar = lidar_to_camera.inv();
    camera_to_lidar_rotate_ = camera_to_lidar.get_minor<3, 3>(0, 0);
    camera_to_lidar_translate_ = camera_to_lidar.get_minor<3, 1>(0, 3);
    camera_to_world_transform_ = world_to_camera.inv();
    depth_image_.create(image_height_zoomed_, image_width_zoomed_, CV_32F);
    background_depth_image_.create(image_height_zoomed_, image_width_zoomed_,
                                   CV_32F);
    diff_depth_image_.create(image_height_zoomed_, image_width_zoomed_, CV_32F);

    cluster_extractor_.setClusterTolerance(cluster_tolerance);
    cluster_extractor_.setMinClusterSize(min_cluster_size);
    cluster_extractor_.setMaxClusterSize(max_cluster_size);
    cluster_extractor_.setSearchMethod(kdtree_);
}


/**
 * @brief Updates the Locator with a new point cloud.
 *
 * This method updates the Locator with a new point cloud. It processes the
 * input point cloud to generate depth images, perform differencing with the
 * background depth image, and updates the depth image of difference between the
 * background image and current images stored in a queue.
 *
 * @param cloud The input point cloud.
 */
void Locator::update(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, const cv::Mat& image) noexcept {
    
    // 存储当前帧的深度图像
    depth_image_.setTo(0);
    // 存储深度差异图像
    diff_depth_image_.setTo(0);
    if (!cloud) {
        std::cerr << "cloud is null." << std::endl;
        return;
    }

    if (cloud->empty()) {
        std::cerr << "cloud is empty." << std::endl;
        return;
    }
    std::for_each(
        std::execution::par_unseq, cloud->begin(), cloud->end(),
        [this](const pcl::PointXYZ& point) {
            if (iszero(point.x) && iszero(point.y) && iszero(point.z)) {
                return;
            }
            if (point.x > max_distance_) {
                return;
            }
            //将当前点的三维坐标转换为相机坐标系下的二维图像坐标 (u, v) 和深度值 d
            auto uvd = lidarToCamera(cv::Point3f(point.x, point.y, point.z));
            float &u = uvd.x, &v = uvd.y, &d = uvd.z;
            // 检查转换后的图像坐标 (u, v) 是否在有效范围内
            if (u < 0 || u > image_width_zoomed_ || v < 0 ||
                v > image_height_zoomed_) {
                return;     
            }
            float& background_depth = background_depth_image_.at<float>(v, u);
            // 如果当前点的深度值 d 大于背景深度值，则更新背景深度值。
            if (d > background_depth) {
                background_depth = d;
            }
            // 将当前点的深度值 d 存储到 depth_image_ 中对应位置 (v, u)
            depth_image_.at<float>(v, u) = d;
        });
    // cv::namedWindow("raw_image", cv::WINDOW_NORMAL);
    // cv::setMouseCallback("raw_image", onMouse, this);

    // // 处理点击事件
    // if (is_clicked_) 
    // {
    //     auto depth = depth_image_.at<float>(clicked_pixel_.y, clicked_pixel_.x);
    //     cout << "depth: " << depth << endl;
    //     auto xyz = cameraToLidar(cv::Point3f(clicked_pixel_.y, clicked_pixel_.x, depth));
    //     cout << "Clicked at (" << clicked_pixel_.x << ", " << clicked_pixel_.y << ")" << endl;
    //     cout << "lidar coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")" << endl;
    //     is_clicked_ = false;
    // }
    // cv::resizeWindow("raw_image", 1200, 800);
    // cv::imshow("raw_image", image);
    depth_images_.push_back(depth_image_.clone());
    if (depth_images_.size() > queue_size_) {
        depth_images_.pop_front();
    }

    std::for_each(
        std::execution::par_unseq, depth_images_.begin(), depth_images_.end(),
        [this](const cv::Mat& image) {
            for (int i = 0; i < image.rows; ++i) {
                const float* depth_row = image.ptr<float>(i);
                const float* background_row =
                    background_depth_image_.ptr<float>(i);
                float* diff_row = diff_depth_image_.ptr<float>(i);
                for (int j = 0; j < image.cols; ++j) {
                    const float value = depth_row[j];
                    // if (iszero(value)) {
                    //     continue;
                    // }
                    float diff = background_row[j] - value;
                    if (diff >= min_depth_diff_ && diff <= max_depth_diff_) {
                        diff_row[j] = value;
                    }
                }
            }
        });
    showDepthImages(image);
}
// void Locator::update(
//     const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, const cv::Mat& image) noexcept {
//     // 存储当前帧的深度图像
//     depth_image_.setTo(0);
//     // 存储深度差异图像
//     diff_depth_image_.setTo(0);
//     if (!cloud) {
//         // std::cerr << "cloud is null." << std::endl;
//         return;
//     }

//     if (cloud->empty()) {
//         std::cerr << "cloud is empty." << std::endl;
//         return;
//     }

//     std::for_each(
//         std::execution::par_unseq, cloud->begin(), cloud->end(),
//         [this](const pcl::PointXYZ& point) {
//             if (iszero(point.x) && iszero(point.y) && iszero(point.z)) {
//                 return;
//             }
//             if (point.x > max_distance_) {
//                 return;
//             }
//             //将当前点的三维坐标转换为相机坐标系下的二维图像坐标 (u, v) 和深度值 d
//             auto uvd = lidarToCamera(cv::Point3f(point.x, point.y, point.z));
//             float &u = uvd.x, &v = uvd.y, &d = uvd.z;
//             // 检查转换后的图像坐标 (u, v) 是否在有效范围内
//             if (u < 0 || u > image_width_zoomed_ || v < 0 ||
//                 v > image_height_zoomed_) {
//                 return;     
//             }
//             float& background_depth = background_depth_image_.at<float>(v, u);
//             // 如果当前点的深度值 d 大于背景深度值，则更新背景深度值。
//             if (d > background_depth) {
//                 background_depth = d;
//             }
//             // 将当前点的深度值 d 存储到 depth_image_ 中对应位置 (v, u)
//             depth_image_.at<float>(v, u) = d;
//         });

//     depth_images_.push_back(depth_image_.clone());
//     if (depth_images_.size() > queue_size_) {
//         depth_images_.pop_front();
//     }

//     std::for_each(
//         std::execution::par_unseq, depth_images_.begin(), depth_images_.end(),
//         [this](const cv::Mat& image) {
//             for (int i = 0; i < image.rows; ++i) {
//                 const float* depth_row = image.ptr<float>(i);
//                 const float* background_row =
//                     background_depth_image_.ptr<float>(i);
//                 float* diff_row = diff_depth_image_.ptr<float>(i);
//                 for (int j = 0; j < image.cols; ++j) {
//                     const float value = depth_row[j];
//                     if (iszero(value)) {
//                         continue;
//                     }
//                     float diff = background_row[j] - value;
//                     if (diff >= min_depth_diff_ && diff <= max_depth_diff_) {
//                         diff_row[j] = value;
//                     }
//                 }
//             }
//         });
//         showDepthImages(image);
// }
void Locator::showDepthImages(const cv::Mat& image) noexcept {

    if (depth_image_.empty()) {
        std::cerr << "depth_image_ is empty." << std::endl;
        return;
    }

    if (diff_depth_image_.empty()) {
        std::cerr << "diff_depth_image_ is empty." << std::endl;
        return;
    }

    // 显示原始图
    cv::Mat depth_display_;
    background_depth_image_.copyTo(depth_display_);

    // 归一化和颜色映射
    cv::normalize(depth_display_, depth_display_, 0, 150, cv::NORM_MINMAX, CV_8U);
    cv::applyColorMap(depth_display_, depth_display_, cv::COLORMAP_HOT);

    // 处理点击事件
   if (is_clicked_) {
        auto depth = background_depth_image_.at<float>(clicked_pixel_.y, clicked_pixel_.x);
        std::cout << "depth: " << depth << std::endl;
        if (depth > 0) {
            // 坐标转换逻辑（保持原样）
            auto xyz = cameraToLidar(cv::Point3f(clicked_pixel_.x, clicked_pixel_.y, depth));
            auto point_world_location = lidarToWorld(xyz);

            // 在已进行颜色映射的图像上绘制绿色标记点
            cv::circle(depth_display_, 
                    clicked_pixel_,        // 点击坐标
                    5,                     // 半径（网页6建议5像素）
                    cv::Scalar(0, 255, 0), // BGR绿色
                    -1);                   // 实心填充（网页6推荐-1）

            // 动态调整文字位置（网页3的防边界溢出策略）
            cv::Point text_anchor = clicked_pixel_;
            if (text_anchor.y < 30) {
                text_anchor.y += 25;         // Y坐标过低时下移文字
            } else {
                text_anchor.y -= 15;         // 常规情况文字在点上侧
            }
            text_anchor.x += 5;              // X坐标右移避免重叠

            // 构建坐标字符串（网页8的格式化建议）
            std::stringstream coord_text;
            //coord_text << "lidar coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")" << std::endl;
            coord_text << "(" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")";

            // 绘制抗锯齿文字（网页7建议LINE_AA）
            cv::putText(depth_display_,
                    coord_text.str(),
                    text_anchor,
                    cv::FONT_HERSHEY_SIMPLEX, // 字体类型（网页6推荐）
                    0.5,                      // 字体大小
                    cv::Scalar(0, 255, 0),    // 绿色文字
                    1,                        // 线宽
                    cv::LINE_AA);             // 抗锯齿（网页7建议）

            // 将点击的坐标和深度信息保存到文件
            {
                std::ofstream file("/home/lzc/tromac_detect_test/src/locate/click_data.txt", std::ios::trunc);
                if (file.is_open()) {
                    file << "Clicked Pixel: (" << clicked_pixel_.x << ", " << clicked_pixel_.y << ")\n";
                    file << "Depth: " << depth << "\n";
                    file << "Lidar Coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")\n";
                    file << "World Coordinates: (" << point_world_location.x << ", " << point_world_location.y << ", " << point_world_location.z << ")\n";
                    file.close();
                    std::cout << "Data saved to click_data.txt" << std::endl;
                } else {
                    std::cerr << "Failed to open file for writing." << std::endl;
                }
            }

            // 控制台输出（保持原样）
            std::cout << "Clicked at (" << clicked_pixel_.x << ", " << clicked_pixel_.y << ")" << std::endl;
            std::cout << "lidar coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")" << std::endl;
            std::cout << "world coordinates: (" << point_world_location.x << ", " << point_world_location.y << ", " << point_world_location.z << ")" << std::endl;
            is_clicked_ = false;
        }
        
    }

    //cv::namedWindow("Depth Image", cv::WINDOW_NORMAL);
    cv::Mat depth_show;

    cv::resize(depth_display_, depth_show, image.size());
    cv::Mat blended;
    cv::addWeighted(image, 0.3, depth_show, 0.7, 0, blended);
    cv::resize(blended, blended, background_depth_image_.size());
    // cv::imshow("Fused View", blended);//gggggggggggggggg

    cv::setMouseCallback("Fused View", Locator::onMouse, this);

    // 显示原始深度图
    cv::Mat depth_display;
    diff_depth_image_.copyTo(depth_display);

    // 归一化和颜色映射
    cv::normalize(depth_display, depth_display, 0, 255, cv::NORM_MINMAX, CV_8U);
    cv::applyColorMap(depth_display, depth_display, cv::COLORMAP_HOT);

    // 创建已聚类索引集合
    std::unordered_set<int> clustered_indices;
    for (const auto& cluster : clusters_) {
        clustered_indices.insert(cluster.indices.begin(), cluster.indices.end());
    }

    // 绘制未聚类点（白圈）
    for (const auto& [point_coord, index] : point_index_map_) {
        // 若索引不在聚类集合中
        if (!clustered_indices.contains(index)) {
            cv::circle(blended, point_coord, 3, cv::Scalar(255, 255, 255), -1);
        }
    }

    // 标记聚类结果
    for (const auto& cluster : clusters_) {
        cv::Scalar color = cv::Scalar(rand() % 256, rand() % 256, rand() % 256);
        for (int index : cluster.indices) {
            auto it = std::find_if(point_index_map_.begin(), point_index_map_.end(), [index](const auto& pair) {
                return pair.second == index;
            });
            if (it != point_index_map_.end()) {
                cv::Point2i point = it->first;
                cv::circle(blended, point, 2, color, -1);
            }
        }
    }

    // cv::namedWindow("Depth Image with Clusters", cv::WINDOW_NORMAL);
    // cv::resizeWindow("Depth Image with Clusters", 600, 320);
    // cv::imshow("Depth Image with Clusters", blended);//gggggggggggggg
}
// void Locator::showDepthImages(const cv::Mat& image) noexcept {

    
//       if (depth_image_.empty()) {
//             std::cerr << "depth_image_ is empty." << std::endl;
//             return;
//         }

//         if (diff_depth_image_.empty()) {
//             std::cerr << "diff_depth_image_ is empty." << std::endl;
//             return;
//         }

//         // 显示原始深度图
//         cv::Mat depth_display;
//         cv::normalize(diff_depth_image_, depth_display, 0, 255, cv::NORM_MINMAX, CV_8U);
//         cv::applyColorMap(depth_display, depth_display, cv::COLORMAP_HOT);

//         // 标记聚类结果
//         for (const auto& cluster : clusters_) {
//             cv::Scalar color = cv::Scalar(rand() % 256, rand() % 256, rand() % 256);
//             for (int index : cluster.indices) {
//                 auto it = std::find_if(point_index_map_.begin(), point_index_map_.end(), [index](const auto& pair) {
//                     return pair.second == index;
//                 });
//                 if (it != point_index_map_.end()) {
//                     cv::Point2i point = it->first;
//                     cv::circle(depth_display, point, 2, color, -1);
//                 }
//             }
//         }
        
//         cv::imshow("Depth Image with Clusters", depth_display);
    
        
// }
// void Locator::showDepthImages(const cv::Mat& image) noexcept {

//     if (depth_image_.empty()) {
//         std::cerr << "depth_image_ is empty." << std::endl;
//         return;
//     }

//     if (diff_depth_image_.empty()) {

//         std::cerr << "diff_depth_image_ is empty." << std::endl;
//         return;
//     }

//     // 显示原始图
//     cv::Mat depth_display; // 创建一个新的图像用于显示
//     background_depth_image_.convertTo(depth_display, CV_8UC1); // 转换为8位单通道图像

//     // 归一化和颜色映射
//     cv::normalize(depth_display, depth_display, 0, 255, cv::NORM_MINMAX, CV_8U);
//     cv::applyColorMap(depth_display, depth_display, cv::COLORMAP_HOT);

//     // 处理点击事件
//     if (is_clicked_) {
//         auto depth = background_depth_image_.at<float>(clicked_pixel_.y, clicked_pixel_.x);
//         std::cout << "depth: " << depth << std::endl;
//         if (depth > 0) {
//             // 坐标转换逻辑（保持原样）
//             auto xyz = cameraToLidar(cv::Point3f(clicked_pixel_.x, clicked_pixel_.y, depth));
//             auto point_world_location = lidarToWorld(xyz);

//             // 在已进行颜色映射的图像上绘制绿色标记点
//             cv::circle(depth_display, 
//                     clicked_pixel_,        // 点击坐标
//                     5,                     // 半径（网页6建议5像素）
//                     cv::Scalar(0, 255, 0), // BGR绿色
//                     -1);                   // 实心填充（网页6推荐-1）

//             // 动态调整文字位置（网页3的防边界溢出策略）
//             cv::Point text_anchor = clicked_pixel_;
//             if (text_anchor.y < 30) {
//                 text_anchor.y += 25;         // Y坐标过低时下移文字
//             } else {
//                 text_anchor.y -= 15;         // 常规情况文字在点上侧
//             }
//             text_anchor.x += 5;              // X坐标右移避免重叠

//             // 构建坐标字符串（网页8的格式化建议）
//             std::stringstream coord_text;
//             coord_text << "lidar coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")" << std::endl;
//             coord_text << "world coordinates: (" << point_world_location.x << ", " << point_world_location.y << ", " << point_world_location.z << ")";

//             // 绘制抗锯齿文字（网页7建议LINE_AA）
//             cv::putText(depth_display,
//                     coord_text.str(),
//                     text_anchor,
//                     cv::FONT_HERSHEY_SIMPLEX, // 字体类型（网页6推荐）
//                     0.5,                      // 字体大小
//                     cv::Scalar(0, 255, 0),    // 绿色文字
//                     1,                        // 线宽
//                     cv::LINE_AA);             // 抗锯齿（网页7建议）

//             // 将点击的坐标和深度信息保存到文件
//             {
//                 std::ofstream file("/home/lzc/tromac_detect_test/src/locate/click_data.txt", std::ios::trunc);
//                 if (file.is_open()) {
//                     file << "Clicked Pixel: (" << clicked_pixel_.x << ", " << clicked_pixel_.y << ")\n";
//                     file << "Depth: " << depth << "\n";
//                     file << "Lidar Coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")\n";
//                     file << "World Coordinates: (" << point_world_location.x << ", " << point_world_location.y << ", " << point_world_location.z << ")\n";
//                     file.close();
//                     std::cout << "Data saved to click_data.txt" << std::endl;
//                 } else {
//                     std::cerr << "Failed to open file for writing." << std::endl;
//                 }
//             }

//             // 控制台输出（保持原样）
//             std::cout << "Clicked at (" << clicked_pixel_.x << ", " << clicked_pixel_.y << ")" << std::endl;
//             std::cout << "lidar coordinates: (" << xyz.x << ", " << xyz.y << ", " << xyz.z << ")" << std::endl;
//             std::cout << "world coordinates: (" << point_world_location.x << ", " << point_world_location.y << ", " << point_world_location.z << ")" << std::endl;
//             is_clicked_ = false;
//         }
//     }

//     cv::namedWindow("Depth Image", cv::WINDOW_NORMAL);
//     cv::Mat depth_show;

//     cv::resize(depth_display, depth_show, image.size());
//     cv::Mat blended;
//     cv::addWeighted(image, 0.3, depth_show, 0.7, 0, blended);
//     cv::resize(blended, blended, background_depth_image_.size());
//     // 混合图像
//     cv::imshow("Fused View", blended);

//     cv::setMouseCallback("Fused View", Locator::onMouse, this);

//     // 显示原始深度图
//     cv::Mat depth_display_diff; // 创建一个新的图像用于显示
//     diff_depth_image_.convertTo(depth_display_diff, CV_8UC1); // 转换为8位单通道图像

//     // 归一化和颜色映射
//     cv::normalize(depth_display_diff, depth_display_diff, 0, 255, cv::NORM_MINMAX, CV_8U);
//     cv::applyColorMap(depth_display_diff, depth_display_diff, cv::COLORMAP_HOT);

//     // 创建已聚类索引集合
//     std::unordered_set<int> clustered_indices;
//     for (const auto& cluster : clusters_) {
//         clustered_indices.insert(cluster.indices.begin(), cluster.indices.end());
//     }

//     // 绘制未聚类点（白圈）
//     for (const auto& [point_coord, index] : point_index_map_) {
//         // 若索引不在聚类集合中
//         if (!clustered_indices.contains(index)) {
//             cv::circle(blended, point_coord, 3, cv::Scalar(255, 255, 255), -1);
//         }
//     }

//     // 标记聚类结果
//     for (const auto& cluster : clusters_) {
//         cv::Scalar color = cv::Scalar(rand() % 256, rand() % 256, rand() % 256);
//         for (int index : cluster.indices) {
//             auto it = std::find_if(point_index_map_.begin(), point_index_map_.end(), [index](const auto& pair) {
//                 return pair.second == index;
//             });
//             if (it != point_index_map_.end()) {
//                 cv::Point2i point = it->first;
//                 cv::circle(blended, point, 2, color, -1);
//             }
//         }
//     }

//     cv::namedWindow("Depth Image with Clusters", cv::WINDOW_NORMAL);
//     cv::resizeWindow("Depth Image with Clusters", 600, 320);
//     cv::imshow("Depth Image with Clusters", blended);
// }
/**
 * @brief Clusters points based on depth values from a differential depth image.
 *
 * This method iterates over the differential depth image stored in
 * `diff_depth_image_` and collects non-zero points into a vector. Each point
 * contains the column (x), the row (y), and the depth value (z) from the depth
 * image. These points are then clustered using the DBSCAN algorithm and then
 * stored in an image.
 */
void Locator::cluster() noexcept {
    // 清空存储点索引映射的容器
    point_index_map_.clear();
    // 清空存储索引到聚类映射的容器
    index_cluster_map_.clear();
    // 清空存储聚类结果的容器
    clusters_.clear();
    // 清空前景点云数据 
    cloud_foreground_->clear();
    for (int i = 0; i < diff_depth_image_.rows; ++i) {
        // 存储深度图像数据（cv::Mat 类型），表示每个像素的深度值
        const float* image_row = diff_depth_image_.ptr<float>(i);
        for (int j = 0; j < diff_depth_image_.cols; ++j) {
            float value = image_row[j];
            if (iszero(value)) {
                continue;
            }
            cv::Point3f lidar_point = cameraToLidar(cv::Point3f(j, i, value));
            cloud_foreground_->emplace_back(lidar_point.x, lidar_point.y,
                                            lidar_point.z);
            point_index_map_.emplace(cv::Point2i(j, i),
                                     cloud_foreground_->size() - 1);
        }
    }
    
    if (cloud_foreground_->empty()) {
        return;
    }
    kdtree_->setInputCloud(cloud_foreground_);
    cluster_extractor_.setInputCloud(cloud_foreground_);
    cluster_extractor_.extract(clusters_);
    // cout << "Number of clusters: " << clusters_.size() << endl;
    for (size_t i = 0; i < clusters_.size(); ++i) {
        for (int index : clusters_[i].indices) {
            index_cluster_map_.emplace(index, i);
        }
    }
    
}

//  void Locator::drawAllRobots() const {
//         // 1. 生成显示图像
//         cv::Mat display_image;
//         cv::normalize(diff_depth_image_, display_image, 0, 255, cv::NORM_MINMAX, CV_8UC1);
//         cv::cvtColor(display_image, display_image, cv::COLOR_GRAY2BGR);

//         // 2. 绘制每个机器人位置
//         std::lock_guard<std::mutex> lock(positions_mutex_);
//         for (const auto& location : robot_positions_) {
//             // 坐标转换逻辑
//             cv::Point3f camera_coord = lidarToCamera(location);
//             cv::Point2i image_coord(
//                 static_cast<int>(camera_coord.x / zoom_factor_), 
//                 static_cast<int>(camera_coord.y / zoom_factor_)
//             );

//             // 绘制标记
//             if (image_coord.x >= 0 && image_coord.x < display_image.cols &&
//                 image_coord.y >= 0 && image_coord.y < display_image.rows) 
//             {
//                 cv::circle(display_image, image_coord, 8, cv::Scalar(0, 0, 255), 2);
//                 std::string text = cv::format("ID:%d", &robot - robots.data()); // 假设Robot有id成员
//                 cv::putText(display_image, text, image_coord + cv::Point2i(10, -10),
//                             cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
//             }
//         }

//         // 3. 显示结果
//         cv::imshow("Multi-Robot Tracking", display_image);

//     }

/**
 * @brief Searches for the robot within the specified region of interest.
 *
 * This method searches for the robot within the specified region of interest
 * (ROI) by analyzing the differencing depth image. It identifies candidate
 * points within the ROI, associates them with clusters, and determines the
 * location of the robot based on the largest cluster of points.
 *
 * @param robot The robot object.
 */
void Locator::search(Robot& robot) noexcept {
    // 检查robot的矩形区域
    if (!robot.rect().has_value()) {
        return;
    }

    std::map<int, std::vector<cv::Point3f>> candidates;

    auto rect{zoom(robot.rect().value())};
    for (int v = rect.y; v < rect.y + rect.height; ++v) {
        const float* image_row = diff_depth_image_.ptr<float>(v);
        for (int u = rect.x; u < rect.x + rect.width; ++u) {
            float depth = image_row[u];
            if (iszero(depth)) {
                continue;
            }
            int index = point_index_map_.at(cv::Point2i(u, v));
            int cluster_id = index_cluster_map_.contains(index)
                                 ? index_cluster_map_.at(index)
                                 : -1;
            candidates[cluster_id].emplace_back(
                cameraToLidar(cv::Point3f(u, v, depth)));
        }
    }

    if (candidates.empty()) {
        return;
    }
    auto& points =
        std::ranges::max_element(candidates, [](auto&& pair_a, auto&& pair_b) {
            return pair_a.second.size() < pair_b.second.size();
        })->second;
    robot_lidar_location = std::accumulate(points.begin(), points.end(),
                                    cv::Point3f(0.0f, 0.0f, 0.0f)) /
                    static_cast<float>(points.size());

    // 输出 location
    // std::cout << "Location (in Lidar coordinates): "
    //           << "x = " << robot_lidar_location.x
    //           << ", y = " << robot_lidar_location.y
    //           << ", z = " << robot_lidar_location.z << std::endl;
    // 转换为世界坐标
    robot_world_location = lidarToWorld(robot_lidar_location);

    // 输出 world_location
    // std::cout << "Location (in World coordinates): "
    //           << "x = " << world_location.x
    //           << ", y = " << world_location.y
    //           << ", z = " << world_location.z << std::endl;

    //robot.setLocation(lidarToWorld(robot_lidar_location));
    robot.setLidarLocation(robot_lidar_location);
    robot.setLocation(robot_world_location);
    //cout << "robot_lidar_location: " << robot.lidar_location_.value() << endl;


}

/**
 * @brief Searches for robots within the specified vector of robots.
 *
 * This method searches for robots within the specified vector of Robot objects
 * by invoking the `search` method for each individual robot in parallel. It
 * updates the location of each robot based on the analysis of the differencing
 * depth image.
 *
 * @param robots The vector of Robot objects to search for.
 */
void Locator::search(std::vector<Robot>& robots) noexcept {
    std::for_each(std::execution::par_unseq, robots.begin(), robots.end(),
                  [this](Robot& robot) { search(robot); });
}

/**
 * @brief Applies zoom transformations to the input rectangle.
 *
 * @param rect The input rectangle to be transformed.
 * @return The transformed rectangle after applying zoom transform.
 *
 * @note The `zoom` factor is used to shrink the size of depth image in order to
 * accelerate processing.
 */
cv::Rect Locator::zoom(const cv::Rect& rect) const noexcept {
    const cv::Rect image_rect(0, 0, image_width_zoomed_, image_height_zoomed_);
    auto center_x = rect.x * zoom_factor_ + rect.width * zoom_factor_ * 0.5f;
    auto center_y = rect.y * zoom_factor_ + rect.height * zoom_factor_ * 0.5f;

    int ret_width = rect.width * zoom_factor_;
    int ret_height = rect.height * zoom_factor_;
    int ret_x = center_x - ret_width * 0.5f;
    int ret_y = center_y - ret_height * 0.5f;

    cv::Rect ret(ret_x, ret_y, ret_width, ret_height);
    ret &= image_rect;
    return ret;
}

float Locator::get_angle() noexcept {
    std::ifstream file("/home/lzc/tromac_detect_test/src/locate/click_data.txt");
    if (!file.is_open()) {
        std::cerr << "Failed to open file for reading." << std::endl;
        return -1;
    }

    cv::Point3f base_world_point, base_lidar_point;
    bool found_world = false, found_lidar = false;

    std::string line;
    while (std::getline(file, line)) {
        // 解析 World 坐标
        if (line.find("World Coordinates: ") != std::string::npos) {
            std::stringstream ss(line.substr(line.find(": ") + 2));
            char ch;
            float x, y, z;

            // 跳过 '('
            ss >> ch;
            if (ch != '(') {
                std::cerr << "World坐标格式错误: " << line << std::endl;
                continue;
            }

            // 解析 x, y, z
            if (ss >> x >> ch >> y >> ch >> z >> ch && ch == ')') {
                base_world_point = cv::Point3f(x, y, z);
                found_world = true;
            } else {
                std::cerr << "World坐标解析失败: " << line << std::endl;
            }
        }
        // 解析 Lidar 坐标
        else if (line.find("Lidar Coordinates: ") != std::string::npos) {
            std::stringstream ss(line.substr(line.find(": ") + 2));
            char ch;
            float x, y, z;

            // 跳过 '('
            ss >> ch;
            if (ch != '(') {
                std::cerr << "Lidar坐标格式错误: " << line << std::endl;
                continue;
            }

            // 解析 x, y, z
            if (ss >> x >> ch >> y >> ch >> z >> ch && ch == ')') {
                base_lidar_point = cv::Point3f(x, y, z);
                found_lidar = true;
            } else {
                std::cerr << "Lidar坐标解析失败: " << line << std::endl;
            }
        }

        // 已找到两个坐标则提前退出
        if (found_world && found_lidar) break;
    }

    file.close();
    bool use_world = false;
    robot_world_location.z = 0;
    std::cout << "robot_world_location: (" << robot_world_location.x << ", " << robot_world_location.y << ", " << robot_world_location.z << ")" << std::endl;
    std::cout << "base_world_point: (" << base_world_point.x << ", " << base_world_point.y << ", " << base_world_point.z << ")" << std::endl;
    std::cout << "base_lidar_point: (" << base_lidar_point.x << ", " << base_lidar_point.y << ", " << base_lidar_point.z << ")" << std::endl;
    std::cout << "robot_lidar_location: (" << robot_lidar_location.x << ", " << robot_lidar_location.y << ", " << robot_lidar_location.z << ")" << std::endl;
    double angle;
    cv::Point3f difference =(base_lidar_point - robot_lidar_location) / 1000;
    double distance = sqrt(difference.x * difference.x + difference.y * difference.y + difference.z * difference.z);
    double z = 1.1 - 0.27;
    double level_distance = sqrt(distance * distance - z * z) -0.1;
    cout << "level_distance = " << level_distance << endl;
    cout << "z = " << z << endl;
    if(level_distance > 8 && level_distance < 30)
        angle = getAngle_RungeKutta4_Dichotomy(level_distance, z);
    std::cout << "Angle: " << angle  << std::endl;
    return angle ;

    if(robot_world_location.x != 0 && robot_world_location.y != 0 && robot_world_location.z != 0)
    {
        
        if(use_world)
        {
            cv::Point3f difference =(base_world_point - robot_world_location) / 1000;
            std::cout << "Difference: (" << difference.x << ", " << difference.y << ", " << difference.z << ")" << std::endl;
            double level_distance = sqrt(difference.x * difference.x + difference.y * difference.y );
            angle = getAngle_RungeKutta4_Dichotomy(difference);
            //double angle = getAngle_RungeKutta4_Dichotomy(cv::Point3f(28.1974, 0.0, 0.9));
            std::cout << "Angle: " << angle << std::endl;
            return angle;
        }
        else
        {

        }
        
        
    }
    else
    {
        std::cout << "坐标获取失败" << std::endl;
        return -1;
    }

}
double Locator::getAngle_RungeKutta4_Dichotomy(cv::Point3f xyz_world) noexcept {
    // 将 cv::Point3f 转换为 Eigen::Vector3d
    Eigen::Vector3d eigen_xyz_world(xyz_world.x, xyz_world.y, xyz_world.z);

    // 检查 eigen_xyz_world 是否有效
    if (eigen_xyz_world.array().isNaN().any()) {
        std::cerr << "Invalid coordinates in xyz_world." << std::endl;
        return -1;
    }

    double distance = sqrt(eigen_xyz_world.x() * eigen_xyz_world.x() + eigen_xyz_world.y() * eigen_xyz_world.y());

    int iterations = 0;
    double y_termination_accuracy = 0.005; // 目标 y 坐标的迭代终止精度
    int dichotomy_max_iterations = 1200;     // 保护作用，防止程序在特殊数值下跑死
    double last_max = 50 * M_PI / 180.0;   // 迭代的最大角度
    double last_min =  -50 * M_PI / 180.0;  // 迭代的最小角度

    double mid_theta = 0;
    double compute_y = 0;
    double t_sum = 0;

    while (iterations <= dichotomy_max_iterations) {
        mid_theta = (last_max + last_min) / 2;
        auto o = RungeKutta4(mid_theta, distance);
        cout << "o[0] = " << o[0] << " o[1] = " << o[1] << endl;
        if (o[0] != -1) {
            compute_y = o[0];
            t_sum = o[1];
        } else {
            std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
            return -1;
        }
        cout << "compute_y = " << compute_y << endl;
        cout << "eigen_xyz_world.z() = " << eigen_xyz_world.z() << endl;
        cout << "abs = " << std::fabs(compute_y - eigen_xyz_world.z()) << endl;
        if (std::fabs(compute_y - eigen_xyz_world.z()) <= y_termination_accuracy) {
            break;
        } else {
            if (compute_y > eigen_xyz_world.z()) {
                last_max = mid_theta;
            } else {
                last_min = mid_theta;
            }
        }
        iterations++;
    }

    if (iterations <= dichotomy_max_iterations) {
        auto angle_world = calcPitchYaw(eigen_xyz_world);
        double pitch_offset = mid_theta * 180 / M_PI - angle_world[0];
        std::cout << "pitch_offset1 = " << pitch_offset << std::endl;
        double pitch_absolute_angle = mid_theta * 180 / M_PI;
        std::cout << "pitch_absolute_angle: " << pitch_absolute_angle << std::endl;
        return pitch_absolute_angle;
    } else {
        std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
        return -1;
    }
}

double Locator::getAngle_RungeKutta4_Dichotomy(double distance, double z) noexcept {
    int iterations = 0;
    double y_termination_accuracy = 0.01; // 目标 y 坐标的迭代终止精度
    int dichotomy_max_iterations = 1200;     // 保护作用，防止程序在特殊数值下跑死
    double last_max = 80* M_PI / 180.0;   // 迭代的最大角度
    double last_min =  0 * M_PI / 180.0;  // 迭代的最小角度

    double mid_theta = 0;
    double compute_y = 0;
    double t_sum = 0;

    while (iterations <= dichotomy_max_iterations) {
        mid_theta = (last_max + last_min) / 2;
        auto o = RungeKutta4(mid_theta, distance);
        cout << "o[0] = " << o[0] << " o[1] = " << o[1] << endl;
        if (o[0] != -1) {
            compute_y = o[0];
            t_sum = o[1];
        } else {
            std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
            return -1;
        }
        cout << "compute_y = " << compute_y << endl;
        cout << "eigen_xyz_world.z() = " << z << endl;
        cout << "abs = " << std::fabs(compute_y - z) << endl;
        if (std::fabs(compute_y - z) <= y_termination_accuracy) {
            break;
        } else {
            if (compute_y > z) {
                last_max = mid_theta;
            } else {
                last_min = mid_theta;
            }
        }
        iterations++;
    }

    if (iterations <= dichotomy_max_iterations) {
        // auto angle_world = calcPitchYaw(eigen_xyz_world);
        // double pitch_offset = mid_theta * 180 / M_PI - angle_world[0];
        // std::cout << "pitch_offset1 = " << pitch_offset << std::endl;
        double pitch_absolute_angle = mid_theta * 180 / M_PI;
        std::cout << "pitch_absolute_angle: " << pitch_absolute_angle << std::endl;
        return pitch_absolute_angle;
    } else {
        std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
        return -1;
    }
}

Eigen::Vector2d Locator::RungeKutta4(double& theta, double& stop_iterate_x) noexcept
{
    //大弹丸参数
    // double rongo_kuta_max_iterations = 3000;
    // const double m = 0.0445;
    // const double f_coefficient = 0.00055;
    // const double t_h = 0.003;
    double rongo_kuta_max_iterations = 3000;
    const double m = 0.0445;
    const double f_coefficient = 0.00055;
    const double t_h = 0.03;
    //小弹丸参数
    // const double m = 0.0032;
    // const double f_coefficient = 0.00001903;
    // const double t_h = 0.001;

    std::array<Bullet, 4> k_array;
    Bullet last_bullet;
    // 赋初始值
    last_bullet.theta = theta;
    last_bullet.x = 0;
    last_bullet.y = 0;
    last_bullet.v = bullet_speed;

    auto f = [f_coefficient,m]([[maybe_unused]] double x, [[maybe_unused]] double y, double v, double theta) -> Bullet {
        Bullet bullet;
        double D = f_coefficient * v * v;

        bullet.x = v * cos(theta);
        bullet.y = v * sin(theta);
        bullet.v = (-D) / m - Ga * sin(theta);
        bullet.theta = -(Ga * cos(theta)) / v;

        return bullet;
    };

    double t_sum = 0;
    int iterations = 0;
    while (last_bullet.x <= stop_iterate_x && iterations <= rongo_kuta_max_iterations) {
        k_array.at(0) = f(last_bullet.x, last_bullet.y, last_bullet.v, last_bullet.theta);
        k_array.at(1) =
            f(last_bullet.x + 0.5 * t_h * k_array[0].x, last_bullet.y + 0.5 * t_h * k_array[0].y,
            last_bullet.v + 0.5 * t_h * k_array[0].v, last_bullet.theta + 0.5 * t_h * k_array[0].theta);
        k_array.at(2) =
            f(last_bullet.x + 0.5 * t_h * k_array[1].x, last_bullet.y + 0.5 * t_h * k_array[1].y,
            last_bullet.v + 0.5 * t_h * k_array[1].v, last_bullet.theta + 0.5 * t_h * k_array[1].theta);
        k_array.at(3) = f(last_bullet.x + t_h * k_array[2].x, last_bullet.y + t_h * k_array[2].y,
                        last_bullet.v + t_h * k_array[2].v, last_bullet.theta + t_h * k_array[2].theta);

        last_bullet.x =
            last_bullet.x + t_h * (k_array[0].x + 2 * k_array[1].x + 2 * k_array[2].x + k_array[3].x) / 6;
        last_bullet.y =
            last_bullet.y + t_h * (k_array[0].y + 2 * k_array[1].y + 2 * k_array[2].y + k_array[3].y) / 6;
        last_bullet.v =
            last_bullet.v + t_h * (k_array[0].v + 2 * k_array[1].v + 2 * k_array[2].v + k_array[3].v) / 6;
        last_bullet.theta =
            last_bullet.theta +
            t_h * (k_array[0].theta + 2 * k_array[1].theta + 2 * k_array[2].theta + k_array[3].theta) / 6;

        t_sum += t_h;
        iterations++;
    }
    if (iterations <= rongo_kuta_max_iterations) {
        return Eigen::Vector2d(last_bullet.y, t_sum);
    } else {
        std::cout << "四阶龙阁库塔————计算错误" << std::endl;
        return Eigen::Vector2d(-1, -1);
    }

}
}  // namespace radar