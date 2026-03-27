#include "sample_radar.h"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/visualization/cloud_viewer.h>
#include <chrono>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include "cnpy.h"
#include "hikvision_camera/hikvisioncamera.h"
#include <SerialStream.h>
#include <cstdint>
#include <cstring>
#include <open3d/geometry/PointCloud.h>
#include <open3d/visualization/visualizer/Visualizer.h>
#include <yaml-cpp/yaml.h> 
#include <opencv2/core/types.hpp>

using namespace std;

#ifdef USING_SERIAL
// 创建 SerialStream 对象
LibSerial::SerialStream serialPort("/dev/ttyUSB0", LibSerial::BaudRate::BAUD_115200);
#endif
uint8_t vulnerability_chance, vulnerability_opponent, vulnerability_sub, last_vulnerability_chance, chance_flag = 0, flyer_flag = 0;
uint8_t radar_cmd = 0;
// 格式化日期时间字符串（包含年月日时分秒）
char datetime_str[32];
// 地图上机器人位置
MapRobotPosition map_robot_position;
SendSentry send_sentry;
InteractionFigureT interaction_figure;
float send_hero_pitch;
vector<bool> progress_list = {false, false, false, false, false};
uint8_t double_vulnerability_chance, opponent_double_vulnerability;
const cv::Size image_size(3072, 2048); 
// bool ishome = true;
std::vector<Point3f> pnp_points;
// const cv::Matx33f intrinsic(2851.221656733387, 0, 1524.564620008696,
//  0, 2854.150330669333, 1042.172507447754,
//  0, 0, 1);

// const cv::Matx33f intrinsic(2979.6, 0, 1504.9,
// 0, 2984.5, 1021.8,
// 0, 0, 1);
const cv::Matx33f intrinsic = {
        2985.912878074321f, 0.0f,            1560.0f,
        0.0f,              2987.229824922117f, 1024.0f,
        0.0f,              0.0f,             1.0f
    };
// const cv::Matx33f intrinsic = {
//         3100.423f,          0.0f,            1522.077f,
//         0.0f,              3102.597f,        1058.209f,
//         0.0f,              0.0f,             1.0f
//     };

const cv::Vec<double, 5> distortion(-0.08, 
                            0.1934, 
                            0.0,  // p1
                            0.0,  // p2 
                            -0.0597);
// const cv::Matx33f intrinsic(2987.9, 0, 1502.0,
// 0, 2989.0, 1064.0,
// 0, 0, 1);
// const cv::Matx44f lidar_to_camera(0.0146158,-0.00338251,0.999887,0.207987,
//                                 -0.999334,0.0333789,0.0147206,0.117309,
//                                     -0.0334249,-0.999437,-0.0028924,0.0048182,
//                                     0,0,0,1);
// const cv::Matx44f lidar_to_camera(0.00978374,0.0350369,0.999338,-0.0935584,
//                                -0.9999,0.0105855,0.00941811,-0.0284026,
//                                      -0.0102485,-0.99933,0.0351369,-0.0888187,
//                                      0,0,0,1); 
// const cv::Matx44f lidar_to_camera(0.0113817,-0.99987,0.0114466,0.0831491,
//                                0.0169189,-0.0112531,-0.999794,0.031357,
//                                      0.999792,0.011573,0.0167886,0.0104204,
//                                      0,0,0,1);
const cv::Matx44f lidar_to_camera(0.02,-0.99,-0.028,60.0,
                               0.003,0.028,-0.999,-40,
                                0.99,0.02,0.0037,-500,
                                     0,0,0,1);
// const cv::Matx44f world_to_camera(0, 0, 0,
//                                   0, 0, 0,
//                                   0, 0, 0,
//                                   0, 0, 0, 0.0,
//                                   0.0, 0.0, 0.0);
// const cv::Matx33f intrinsic(1685.51538398561, 0, 1278.99324114319, 0,
//                             1685.26471848220, 1037.21273138299, 0, 0, 1);
// const cv::Matx44f lidar_to_camera(0, -1, 0, 0.85443, 0, 0, -1, -37.6845, 1, 0,
//                                   0, 12.2631, 0.0, 0.0, 0.0, 1.0);
cv::Matx44f world_to_camera(0.05975021, 0.99807031, 0.01689906,-7179.65399136, 
                            0.28962566, -0.00113262,-0.95713933, -4671.34956587, 
                            -0.9552732,0.06208368, -0.28913445, 28286.8920291, 
                            0.0,0.0, 0.0, 1.0);

const cv::Point3f lidar_noise(0.4, 0.4, 0.4);
string camera_mode = "camera";
cv::Mat  img0; 
HaiKangCamera camera;

//open3d可视化
// using namespace open3d;
// void VisualizePointCloud(const std::vector<Eigen::Matrix<double, 3, 1>>& points) {
//     // 创建点云对象
//     open3d::geometry::PointCloud pcd;
//     for (const auto& point : points) {
//         pcd.points_.push_back(point);
//     }

//     // 创建可视化窗口
//     open3d::visualization::Visualizer vis;
//     if (!vis.CreateVisualizerWindow("Open3D Point Cloud", 800, 600)) {
//         std::cerr << "Failed to create visualizer window." << std::endl;
//         return;
//     }

//     // 添加点云到可视化窗口
//     auto pcd_ptr = std::make_shared<open3d::geometry::PointCloud>(pcd);
//     vis.AddGeometry(pcd_ptr);

//     // 运行可视化窗口
//     vis.Run();

//     // // 关闭可视化窗口
//     // vis.DestroyVisualizerWindow();
// }

pcl::PointCloud<pcl::PointXYZ>::Ptr loadPCDFile(const string& file_path) 
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_path, *cloud) == -1) 
    {
        throw runtime_error("Failed to load PCD file: " + file_path);
    }
    cout << "Loaded " << cloud->size() << " points from: " << file_path << endl;
    return cloud;
}
// 读取世界坐标点
void Processer::ReadWorldYAMLFile(const string& filename, vector<Point3f>& pnp_points)
{
    YAML::Node config = YAML::LoadFile(filename);

    // 读取 3D 点
    for (const auto& point : config["pnp_points"])
    {
        pnp_points.push_back(Point3f(point[0].as<float>(), point[1].as<float>(), point[2].as<float>()));
    }

}

// 读取二维坐标点
std::vector<Point2f> Processer::readPointsFromFile(const std::string& filename) 
{
    std::vector<Point2f> points;
    std::ifstream file(filename);
    
    if (!file.is_open()) 
    {  
        std::cerr << "Error: Failed to open file " << filename << std::endl;
        return points;
    }

    std::string line;
    int count = 0;
    while (std::getline(file, line) && count < 4) {  // 限制最多读取4行
        std::istringstream ss(line);
        Point2f point;
        char comma;
        if (ss >> point.x >> comma >> point.y && comma == ',') 
        {  // 验证逗号分隔符格式
            points.push_back(point);
            ++count;
        } 
        else 
        {
            std::cerr << "Warning: Invalid line format: " << line << std::endl;
        }
    }
    
    return points;
}

//将雷达系下的点转到相机坐标系下
// cv::Point2f projectPointToImage(const pcl::PointXYZ& pt) {
//     // 从YAML文件加载变换矩阵
//     static cv::Matx44f lidar_to_cam_ = [](){
//             YAML::Node config = YAML::LoadFile("/home/deternal/tromac_detect_test/samples/lidar_to_camera.yaml");
//             double x = config["lidar_to_camera"]["x"].as<double>();
//             double y = config["lidar_to_camera"]["y"].as<double>();
//             double z = config["lidar_to_camera"]["z"].as<double>();
            
//             return cv::Matx44f(
//                 0.02, -0.99,  -0.028, x,
//                 0.003,  0.028, -0.999, y,
//                 0.99,  0.02, 0.0037, z,
//                 0.0,  0.0, 0.0, 1.0
//             );
//     }();
//     // 雷达坐标转相机坐标
//     cv::Matx41f pt_lidar(pt.x, pt.y, pt.z, 1.0f);
//     cv::Matx41f pt_cam = lidar_to_cam_ * pt_lidar;

//     // 归一化平面坐标
//     const float x = pt_cam(0) / pt_cam(2);
//     const float y = pt_cam(1) / pt_cam(2);

//     // 应用径向畸变校正 (Matlab参数顺序k1,k2,k3)
//     const float r2 = x*x + y*y;
//     const float r4 = r2 * r2;
//     const float r6 = r4 * r2;
//     const float radial_factor = 1.0f + distortion[0]*r2 + distortion[1]*r4 + distortion[4]*r6;
    
//     // 切向畸变校正 (参数为0可跳过)
//     const float x_distorted = x * radial_factor; 
//     const float y_distorted = y * radial_factor;

//     // 像素坐标映射 (匹配蓝绿色主色调的显示需求)
//     return {
//         x_distorted * intrinsic(0,0) + intrinsic(0,2),
//         y_distorted * intrinsic(1,1) + intrinsic(1,2)
//     };    
// }

//发给裁判系统的数据
std::vector<uint8_t> Processer::build_data_radar(MapRobotPosition &mapRobotPosition) {
    std::vector<uint8_t> data_radar;
    // 将每个 uint16_t 坐标拆分为两个 uint8_t 字节（高位在前）
    auto push_u16 = [&](uint16_t value) {
        data_radar.push_back(static_cast<uint8_t>(value & 0xFF)); // 低字节
        data_radar.push_back(static_cast<uint8_t>(value >> 8));  // 高字节
        
    };
    // 按顺序添加所有坐标（每个坐标拆分为高字节和低字节）
    push_u16(mapRobotPosition.hero_position_x);
    push_u16(mapRobotPosition.hero_position_y);
    push_u16(mapRobotPosition.engineer_position_x);
    push_u16(mapRobotPosition.engineer_position_y);
    push_u16(mapRobotPosition.infantry_3_position_x);
    push_u16(mapRobotPosition.infantry_3_position_y);
    push_u16(mapRobotPosition.infantry_4_position_x);
    push_u16(mapRobotPosition.infantry_4_position_y);
    push_u16(mapRobotPosition.infantry_5_position_x);
    push_u16(mapRobotPosition.infantry_5_position_y);
    push_u16(mapRobotPosition.sentry_position_x);
    push_u16(mapRobotPosition.sentry_position_y);
    return data_radar;
}

//发给英雄的数据
std::vector<uint8_t> Processer::build_data_hero(Eigen::Vector2d& aiming_pitch_yaw, std::string state) 
{
    std::vector<uint8_t> data_hero;
    data_hero.push_back(static_cast<uint8_t>(0x03));
    data_hero.push_back(static_cast<uint8_t>(0x02));
    // 将每个 uint16_t 坐标拆分为两个 uint8_t 字节（高位在前）
    auto push_u16 = [&](uint16_t value) {
        data_hero.push_back(static_cast<uint8_t>(value & 0xFF)); // 低字节
        data_hero.push_back(static_cast<uint8_t>(value >> 8));  // 高字节
        
    };
     // 将每个 float 值拆分为四个 uint8_t 字节
    auto push_float = [&](float value) {
        // 将 float 转换为 uint32_t
        uint32_t* ptr = reinterpret_cast<uint32_t*>(&value);
        uint32_t int_value = *ptr;
        
        // 拆分为四个字节
        data_hero.push_back(static_cast<uint8_t>(int_value & 0xFF));       // 第1字节（最低有效字节）
        data_hero.push_back(static_cast<uint8_t>((int_value >> 8) & 0xFF));  // 第2字节
        data_hero.push_back(static_cast<uint8_t>((int_value >> 16) & 0xFF)); // 第3字节
        data_hero.push_back(static_cast<uint8_t>((int_value >> 24) & 0xFF)); // 第4字节（最高有效字节）
    };
    // 按顺序添加所有坐标（每个坐标拆分为高字节和低字节）
    // push_u16(203);
    if(state == "B")
    {
        push_u16(109);
        push_u16(101);
    }
    else
    {
        push_u16(9);
        push_u16(1);
    }
    push_float(aiming_pitch_yaw[0]);
    push_float(aiming_pitch_yaw[1]);
    return data_hero;
}

std::vector<uint8_t> Processer::build_data_vulnerability(uint8_t radar_cmd)
{
    std::vector<uint8_t> data_vulnerability;
    data_vulnerability.push_back(static_cast<uint8_t>(radar_cmd));
    return data_vulnerability;
}

std::vector<uint8_t> Processer::build_data_sentry(SendSentry send_sentry, std::string state) 
{
    std::vector<uint8_t> data_sentry;
    data_sentry.push_back(static_cast<uint8_t>(0x04));
    data_sentry.push_back(static_cast<uint8_t>(0x02));
    // 将每个 uint16_t 坐标拆分为两个 uint8_t 字节（高位在前）
    auto push_u16 = [&](uint16_t value) {
        data_sentry.push_back(static_cast<uint8_t>(value & 0xFF)); // 低字节
        data_sentry.push_back(static_cast<uint8_t>(value >> 8));  // 高字节
        
    };
     // 将每个 float 值拆分为四个 uint8_t 字节
    auto push_float = [&](float value) {
        // 将 float 转换为 uint32_t
        uint32_t* ptr = reinterpret_cast<uint32_t*>(&value);
        uint32_t int_value = *ptr;
        
        // 拆分为四个字节
        data_sentry.push_back(static_cast<uint8_t>(int_value & 0xFF));       // 第1字节（最低有效字节）
        data_sentry.push_back(static_cast<uint8_t>((int_value >> 8) & 0xFF));  // 第2字节
        data_sentry.push_back(static_cast<uint8_t>((int_value >> 16) & 0xFF)); // 第3字节
        data_sentry.push_back(static_cast<uint8_t>((int_value >> 24) & 0xFF)); // 第4字节（最高有效字节）
    };
    auto push_bool = [&](bool value) {
        data_sentry.push_back(value ? 0x01 : 0x00); // true=1, false=0
    };
    // 按顺序添加所有坐标（每个坐标拆分为高字节和低字节）
    // push_u16(203);
    if(state == "B")
    {
        push_u16(109);
        push_u16(107);
    }
    else
    {
        push_u16(9);
        push_u16(7);
    }
    push_float(send_sentry.angle);
    data_sentry.push_back(send_sentry.warning);
    // push_float(20.0);
    // data_sentry.push_back(1);
    return data_sentry;
}

std::vector<uint8_t> Processer::build_data_figure(InteractionFigureT interaction_figure, std::string state) 
{
    std::vector<uint8_t> data_figure;
    data_figure.push_back(static_cast<uint8_t>(0x01));
    data_figure.push_back(static_cast<uint8_t>(0x01));
    // 将每个 uint16_t 坐标拆分为两个 uint8_t 字节（高位在前）
    auto push_u16 = [&](uint16_t value) {
        data_figure.push_back(static_cast<uint8_t>(value & 0xFF)); // 低字节
        data_figure.push_back(static_cast<uint8_t>(value >> 8));  // 高字节        
    };    
    auto push_u32 = [&](uint32_t value) {
        data_figure.push_back(static_cast<uint8_t>(value >> 24));
        data_figure.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
        data_figure.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
        data_figure.push_back(static_cast<uint8_t>(value & 0xFF));
    };
    if(state == "B")
    {
        push_u16(109);
        push_u16(0x0167);
        // data_figure.push_back(static_cast<uint8_t>(0x65));
        // data_figure.push_back(static_cast<uint8_t>(0x01));

    }
    else
    {
        push_u16(9);
        push_u16(0x0101);
        // data_figure.push_back(static_cast<uint8_t>(0x01));
        // data_figure.push_back(static_cast<uint8_t>(0x01));
    }    
    data_figure.push_back(interaction_figure.figure_name[0]);  // 图形名（3字节）
    data_figure.push_back(interaction_figure.figure_name[1]);
    data_figure.push_back(interaction_figure.figure_name[2]);

    // 4.2 图形配置1（操作类型+图形类型+图层+颜色）
    uint32_t config1 = (interaction_figure.operate_tpye & 0x07) |
                      ((interaction_figure.figure_tpye & 0x07) << 3) |
                      ((interaction_figure.layer & 0x0F) << 6) |
                      ((interaction_figure.color & 0x0F) << 10) |
                      ((interaction_figure.details_a & 0x1FF) << 14) |
                      ((interaction_figure.details_b & 0x1FF) << 23);
    push_u32(config1);

    // 4.3 图形配置2（线宽+起点坐标）
    uint32_t config2 = (interaction_figure.width & 0x3FF) |
                      ((interaction_figure.start_x & 0x7FF) << 10) |
                      ((interaction_figure.start_y & 0x7FF) << 21);
    push_u32(config2);

    // 4.4 图形配置3（根据图形类型处理）
    uint32_t config3 = (interaction_figure.details_c & 0x3FF) |
                      ((interaction_figure.details_d & 0x7FF) << 10) |
                      ((interaction_figure.details_e & 0x7FF) << 21);
    push_u32(config3);


    return data_figure;
}
std::vector<cv::Mat> readImages(std::string_view folder_path) {
    if (!std::filesystem::exists(folder_path)) {
        throw std::runtime_error(std::string(folder_path) + " does not exist");
    }

    std::vector<cv::Mat> images;
    for (int i = 0; i < 13; ++i) {
        std::string filename =
            std::filesystem::path(folder_path) / (std::to_string(i) + ".jpg");
        if (!std::filesystem::exists(filename)) {
            throw std::runtime_error(filename + " does not exist");
        }
        cv::Mat image = cv::imread(filename);
        images.emplace_back(image);
    }
    return images;
}

auto readClouds(std::string_view folder_path)
    -> std::pair<pcl::PointCloud<pcl::PointXYZ>::Ptr,
                 std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>> {
    if (!std::filesystem::exists(folder_path)) {
        throw std::runtime_error(std::string(folder_path) + " does not exist");
    }

    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clouds;
    for (int i = 0; i < 10; ++i) {
        std::string filename =
            std::filesystem::path(folder_path) / (std::to_string(i) + ".pcd");
        if (!std::filesystem::exists(filename)) {
            throw std::runtime_error(filename + " does not exist");
        }
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
            new pcl::PointCloud<pcl::PointXYZ>());
        pcl::io::loadPCDFile(filename, *cloud);
        clouds.emplace_back(cloud);
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr background_cloud(
        new pcl::PointCloud<pcl::PointXYZ>());
    std::string filename =
        std::filesystem::path(folder_path) / "background.pcd";
    if (!std::filesystem::exists(filename)) {
        throw std::runtime_error(filename + " does not exist");
    }
    pcl::io::loadPCDFile(filename, *background_cloud);

    return std::make_pair(background_cloud, clouds);
}

// 录制点云到PCD文件
void savePointCloudToPCD(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, 
                        const std::string& filename) {
    try {
        // 保存为二进制PCD文件
        pcl::io::savePCDFileBinary(filename, *cloud);
        std::cout << "Saved " << cloud->points.size() << " points to " << filename << std::endl;
    } catch (const pcl::IOException& e) {
        std::cerr << "Failed to save PCD file: " << e.what() << std::endl;
    }
}

// Processer.cpp 构造函数修正
Processer::Processer()
    : 
      // 1. 加载雷达到相机的变换矩阵
      lidar_to_camera([]() -> cv::Matx44f {
          try {
              YAML::Node config = YAML::LoadFile("/home/deternal/tromac_detect_test/samples/lidar_to_camera.yaml");
              const auto& node = config["lidar_to_camera"];
              
              // 正确解析参数
              const double x = node["x"].as<double>();
              const double y = node["y"].as<double>();
              const double z = node["z"].as<double>();

              // 返回初始化矩阵
              return cv::Matx44f(
                  0.02,  -0.99,  -0.028, x,
                  0.003,  0.028, -0.999, y,
                  0.99,   0.02,   0.0037, z,
                  0.0,    0.0,    0.0,    1.0
              );
          } catch (const YAML::Exception& e) {
              std::cerr << "加载 lidar_to_camera 失败: " << e.what() << std::endl;
              return cv::Matx44f::eye(); // 返回单位矩阵
          }
      }()),
      
      // 2. 加载畸变参数
      distortion([]() -> cv::Vec<double, 5> {
          try {
              YAML::Node config = YAML::LoadFile("/home/deternal/tromac_detect_test/samples/lidar_to_camera.yaml");
              const auto& node = config["distortion"];
              return cv::Vec<double, 5>{
                  node["k1"].as<double>(),
                  node["k2"].as<double>(),
                  node["p1"].as<double>(),
                  node["p2"].as<double>(),
                  node["k3"].as<double>()
              };
          } catch (const YAML::Exception& e) {
              std::cerr << "加载 distortion 失败: " << e.what() << std::endl;
              return cv::Vec<double, 5>(0, 0, 0, 0, 0);
          }
      }()),
      
      // 3. 加载内参矩阵
      intrinsic([]() -> cv::Matx33f {
          try {
              YAML::Node config = YAML::LoadFile("/home/deternal/tromac_detect_test/samples/lidar_to_camera.yaml");
              const auto& node = config["intrinsic_matrix"];
              
              // 正确解析参数
              const double fx = node["fx"].as<double>();
              const double fy = node["fy"].as<double>();
              const double cx = node["cx"].as<double>();
              const double cy = node["cy"].as<double>();

              // 正确构造3x3矩阵（行优先）
              return cv::Matx33f{
                  static_cast<float>(fx), 0.0f,                static_cast<float>(cx),
                  0.0f,               static_cast<float>(fy), static_cast<float>(cy),
                  0.0f,               0.0f,                1.0f
              };
          } catch (const YAML::Exception& e) {
              std::cerr << "加载 intrinsic 失败: " << e.what() << std::endl;
              return cv::Matx33f::eye();
          }
      }()),
      
      // 4. 初始化雷达模块（使用已加载参数）
      radar(
          "../models/car.engine",
          "../models/armor.engine",
          cv::Size(3072, 2048), // 图像尺寸
          intrinsic,            // 使用已初始化的内参
          lidar_to_camera,      // 使用已初始化的雷达到相机矩阵
          world_to_camera,      // 初始值（后续通过PNP更新）
          cv::Point3f(0.4, 0.4, 0.4) // 雷达噪声
      ),
      
      // 5. 计算世界到相机变换矩阵（依赖PNP解算）
      world_to_camera([this]() -> cv::Matx44f {
          // 加载PNP点
          std::vector<cv::Point2f> pnp_image_points = readPointsFromFile(
              "/home/deternal/tromac_detect_test/test_1.0.txt"
          );
          
          //世界系下的点
          std::vector<cv::Point3f> pnp_points;
        // if(radar.state == "B")
        // {
        //     ReadWorldYAMLFile("../config/B_pnp_world_points.yaml", pnp_points);       
        // }
        // else if(radar.state == "R")
        // {
        //     ReadWorldYAMLFile("../config/R_pnp_world_points.yaml", pnp_points);
        // }
        ReadWorldYAMLFile("/home/deternal/tromac_detect_test/samples/points.yaml", pnp_points);
          
          // 坐标系转换（原世界坐标转相机坐标）
        //   for (auto& pt : pnp_points) {
        //       float x = pt.y;   
        //       float y = -pt.z;  
        //       float z = pt.x;   
        //       pt = cv::Point3f(x, y, z);
        //   }

          // 解算PNP
          cv::Mat rvec, tvec;
          bool success = cv::solvePnP(
              pnp_points, pnp_image_points, 
              intrinsic, distortion, 
              rvec, tvec, 
              false, cv::SOLVEPNP_P3P
          );
          this -> rvec = rvec;
          this -> tvec = tvec;
          this -> intrinsic = intrinsic;
          this -> distortion = distortion;
          if (!success) {
              std::cerr << "PNP解算失败!" << std::endl;
              return cv::Matx44f::eye();
          }
        cv::Mat tf_mat = (cv::Mat_<double>(3, 3) << 0,  1,  0.0,
                                                0,  0,  -1,
                                                1, 0,  0.0);
        // cv::Mat tf_mat = (cv::Mat_<double>(3, 3) << 0,  1,  0.0,
        //                                         0,  0,  -1,
        //                                         -1, 0,  0.0);
        
        // 转换为旋转矩阵    
        cv::Mat tf_tvec = tf_mat * tvec;
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        // R = tf_mat * R;
          
        cv::Matx44f world_to_cam = cv::Matx44f::eye();
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                world_to_cam(i, j) = R.at<double>(i, j);
            }
            // world_to_cam(i, 3) = tf_tvec.at<double>(i) * 1000; // 单位转换为毫米
            // world_to_cam(0, 3) = tvec.at<double>(0) * 1000; // 单位转换为毫米
            // world_to_cam(1, 3) = -tvec.at<double>(1) * 1000; // 单位转换为毫米
            // world_to_cam(2, 3) = tvec.at<double>(2) * 1000; // 单位转换为毫米
            world_to_cam(0, 3) = tvec.at<double>(0) * 1000; // 单位转换为毫米
            world_to_cam(1, 3) = tvec.at<double>(1) * 1000; // 单位转换为毫米
            world_to_cam(2, 3) = tvec.at<double>(2) * 1000; // 单位转换为毫米
        }
          
          return world_to_cam;
      }())
{
    // 获取当前时间
    auto now = std::chrono::system_clock::now();
    auto now_time = std::chrono::system_clock::to_time_t(now);

    // 线程安全的时间转换
    std::tm tm;
    #ifdef _WIN32
        localtime_s(&tm, &now_time);
    #else
        localtime_r(&now_time, &tm);
    #endif
    strftime(datetime_str, sizeof(datetime_str), "%Y%m%d_%H%M%S", &tm);  // 格式如：20240530_143022
    // 打印验证参数
    std::cout << "Intrinsic Matrix:\n" << intrinsic << std::endl;
    std::cout << "Lidar to Camera:\n" << lidar_to_camera << std::endl;
    std::cout << "World to Camera:\n" << world_to_camera << std::endl;
    std::cout << "Distortion: " << distortion << std::endl;
    
}

Processer::~Processer()
{
}
void Processer::MainThread(Factory<cv::Mat> &imgFactory)
{
#ifdef RECORD_VIDEO
    // 生成文件名
    std::string filename_record = "/home/deternal/video/imshow_video/" + std::string(datetime_str) + ".avi";
    std::string filename_orginal = "/home/deternal/video/org_video/" + std::string(datetime_str) + "_org.avi";

    // 初始化VideoWriter
    radar.wri_1.open(filename_record, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 10, cv::Size(1024,683), true);
    radar.wri_2.open(filename_orginal, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 10, cv::Size(3072,2048), true);
#endif
    if(radar.state == "B")
    {
        //SampleRadar::Area r_huangao;
        radar.r_huangao.points = {cv::Point(550, 0), cv::Point(1220, 0), cv::Point(1220, 115), cv::Point(1070, 242), cv::Point(1022, 196), cv::Point(550, 196)};
        radar.r_huangao.name = "r_huangao";
        radar.NormalAreas.push_back(radar.r_huangao);
        
        //SampleRadar::Area r_diaoshe;
        radar.r_diaoshe.points = {cv::Point(596, 217), cv::Point(1008, 217), cv::Point(1037, 249), cv::Point(896, 386), cv::Point(596, 386)};
        radar.r_diaoshe.name = "r_diaoshe";
        radar.NormalAreas.push_back(radar.r_diaoshe);

        //SampleRadar::Area r_baolei;
        radar.r_baolei.points = {cv::Point(624, 694), cv::Point(699, 694), cv::Point(732, 744), cv::Point(699, 810), cv::Point(624, 810), cv::Point(596, 744)};
        radar.r_baolei.name = "r_baolei";
        radar.NormalAreas.push_back(radar.r_baolei);

        //SampleRadar::Area r_gonglu;
        radar.r_gonglu.points = {cv::Point(960, 1296), cv::Point(960, 1500), cv::Point(1493, 1500), cv::Point(1493, 1296)};
        radar.r_gonglu.name = "r_gonglu";
        radar.NormalAreas.push_back(radar.r_gonglu);

        // SampleRadar::Area r_feipo;
        // r_feipo.points = {cv::Point(988, 1388), cv::Point(1493, 1388), cv::Point(1493, 1500), cv::Point(988, 1500)};
        // r_feipo.name = "r_feipo";
        // radar.NormalAreas.push_back(r_feipo);    

        //SampleRadar::Area r_goudong;
        radar.r_goudong.points = {cv::Point(1020, 1007), cv::Point(1136, 947), cv::Point(1172, 1015), cv::Point(1049, 1065)};
        radar.r_goudong.name = "r_goudong";
        radar.NormalAreas.push_back(radar.r_goudong);  
        
        //SampleRadar::Area r_suidao;
        radar.r_suidao.points = {cv::Point(1229, 116), cv::Point(1418, 116), cv::Point(1418, 181), cv::Point(1316, 181), cv::Point(1236, 210), cv::Point(1008, 554), cv::Point(921, 453)};
        radar.r_suidao.name = "r_suidao";
        radar.NormalAreas.push_back(radar.r_suidao);    

        radar.b_base_1.points = {cv::Point(1319, 188), cv::Point(1823, 188), cv::Point(1683, 362), cv::Point(1780, 512), cv::Point(1780, 942),cv::Point(1545, 1277), 
                           cv::Point(1481, 1312), cv::Point(977, 1312), cv::Point(1117, 1138), cv::Point(1020, 988), cv::Point(1020, 558), cv::Point(1255, 223)
        };
        radar.b_base_1.name = "b_base_1";
        radar.NormalAreas.push_back(radar.b_base_1);   

        // b_sentry_5（对称r_sentry_5）
        radar.b_sentry_5.points = {
            cv::Point(1109,421), cv::Point(600,421), cv::Point(600,0), cv::Point(1241,7),
            cv::Point(1241,117), cv::Point(1496,117), cv::Point(1496,179), cv::Point(1328,179)
        };
        radar.b_sentry_5.name = "b_sentry_5";
        radar.SentryAreas.push_back(radar.b_sentry_5);

        // b_sentry_6（对称r_sentry_6）
        radar.b_sentry_6.points = {
            cv::Point(1210,1500), cv::Point(820,1500), cv::Point(820,455), cv::Point(1210,455)
        };
        radar.b_sentry_6.name = "b_sentry_6";
        radar.SentryAreas.push_back(radar.b_sentry_6);

        // b_sentry_7（对称r_sentry_7）
        radar.b_sentry_7.points = {
            cv::Point(1460,1500), cv::Point(820,1500), cv::Point(820,860), cv::Point(1460,860)
        };
        radar.b_sentry_7.name = "b_sentry_7";
        radar.SentryAreas.push_back(radar.b_sentry_7);

        radar.b_sentry_1_3.points = {cv::Point(1400, 0), cv::Point(2800, 0), cv::Point(2800, 1500), cv::Point(1400, 1500)};
        radar.b_sentry_1_3.name = "b_sentry_1_3";
        radar.SentryAreas.push_back(radar.b_sentry_1_3);  
    }
    else if(radar.state == "R")
    {
        //SampleRadar::Area b_huangao;
        radar.b_huangao.points = {cv::Point(2250, 1500), 
                            cv::Point(2250, 1304), cv::Point(1778, 1304), cv::Point(1730, 1258), 
                            cv::Point(1580, 1385), cv::Point(1580, 1500)};
        radar.b_huangao.name = "b_huangao";
        radar.NormalAreas.push_back(radar.b_huangao);
        
        //SampleRadar::Area b_diaoshe;
        radar.b_diaoshe.points = {cv::Point(2204, 1283), cv::Point(2204, 1114), cv::Point(1904, 1114), 
                            cv::Point(1763, 1251), cv::Point(1792, 1283)};
        radar.b_diaoshe.name = "b_diaoshe";
        radar.NormalAreas.push_back(radar.b_diaoshe);

        //SampleRadar::Area b_baolei;
        radar.b_baolei.points = {cv::Point(2176, 806), cv::Point(2204, 756), cv::Point(2176, 690), 
                            cv::Point(2101, 690), cv::Point(2068, 756), cv::Point(2101, 806)};
        radar.b_baolei.name = "b_baolei";
        radar.NormalAreas.push_back(radar.b_baolei);

        //SampleRadar::Area b_gonglu;
        radar.b_gonglu.points = {  cv::Point(1307, 0), cv::Point(1840, 0),cv::Point(1840, 204),cv::Point(1307, 204)};
        radar.b_gonglu.name = "b_gonglu";
        radar.NormalAreas.push_back(radar.b_gonglu);

        // SampleRadar::Area b_feipo;
        // b_feipo.points = { cv::Point(1307, 0), cv::Point(1812, 0), cv::Point(1812, 112),
        //                 cv::Point(1307, 112)};
        // b_feipo.name = "b_feipo";
        // radar.NormalAreas.push_back(b_feipo);    

        //SampleRadar::Area b_goudong;
        radar.b_goudong.points = {cv::Point(1780, 493), cv::Point(1751, 435), cv::Point(1628, 485), 
                            cv::Point(1664, 553)};
        radar.b_goudong.name = "b_goudong";
        radar.NormalAreas.push_back(radar.b_goudong);  
        
        //SampleRadar::Area b_suidao;
        radar.b_suidao.points = {cv::Point(1571, 1384), cv::Point(1382, 1384), cv::Point(1382, 1319), cv::Point(1484, 1319), cv::Point(1564, 1290),
            cv::Point(1792, 946),  cv::Point(1879, 1047) 
        };
        radar.b_suidao.name = "b_suidao";
        radar.NormalAreas.push_back(radar.b_suidao);

        radar.r_base_1.points = {cv::Point(1319, 188), cv::Point(1823, 188), cv::Point(1683, 362), cv::Point(1780, 512), cv::Point(1780, 942),cv::Point(1545, 1277), 
                           cv::Point(1481, 1312), cv::Point(977, 1312), cv::Point(1117, 1138), cv::Point(1020, 988), cv::Point(1020, 558), cv::Point(1255, 223)
        };
        radar.r_base_1.name = "r_base_1";
        radar.NormalAreas.push_back(radar.r_base_1);        


        radar.r_sentry_5.points = {cv::Point(1691, 1079), cv::Point(2200, 1079), cv::Point(2200, 1500), cv::Point(1559, 1493), cv::Point(1559, 1383),cv::Point(1304, 1383), 
                           cv::Point(1304, 1321), cv::Point(1472, 1321)
        };
        radar.r_sentry_5.name = "r_sentry_5";
        radar.SentryAreas.push_back(radar.r_sentry_5);

        radar.r_sentry_6.points = {cv::Point(1590, 0), cv::Point(1980, 0), cv::Point(1980, 1045), cv::Point(1590, 1045)};
        radar.r_sentry_6.name = "r_sentry_6";
        radar.SentryAreas.push_back(radar.r_sentry_6);

        radar.r_sentry_7.points = {cv::Point(1340, 0), cv::Point(1980, 0), cv::Point(1980, 640), cv::Point(1340, 640)};
        radar.r_sentry_7.name = "r_sentry_7";
        radar.SentryAreas.push_back(radar.r_sentry_7);

        radar.r_sentry_1_3.points = {cv::Point(0, 0), cv::Point(1400, 0), cv::Point(1400, 1500), cv::Point(0, 1500)};
        radar.r_sentry_1_3.name = "r_sentry_1_3";
        radar.SentryAreas.push_back(radar.r_sentry_1_3);        
    }
    std::string configPath = "../config/livox_lidar_config.json";
    LdsLidar lidar(configPath);
    lidar.connect();
    pcl::PointCloud<pcl::PointXYZ>::Ptr background_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr clouds(new pcl::PointCloud<pcl::PointXYZ>);

    auto images = readImages("../assets/images");
    //auto [background_cloud, clouds] = readClouds("../assets/clouds");
    const auto start_time = std::chrono::high_resolution_clock::now();
    const auto duration = std::chrono::milliseconds(100);
    size_t i = 0; // 用于索引图像和点云
    radar.updateBackgroundCloud(background_cloud, images[0]);

    cv::Mat map0 = cv::imread("../images/test3x2.jpg"); 
    //cv::Mat map0 = cv::Mat::zeros(1000, 800, CV_8UC3);
    //images = readImages("/home/deternal/radar_car01");

    std::cout << "images_size: " << images.size() << std::endl; 
    
    // pcl::visualization::PCLVisualizer::Ptr visualizer(
    // new pcl::visualization::PCLVisualizer("PointCloud Visualizer"));
    // visualizer->setBackgroundColor(0, 0, 0);
    // visualizer->addCoordinateSystem(50.0);
    // visualizer->setCameraClipDistances(100, 0.1);
    while(img0.empty())
    {
        cout << "等待图像。。。" << endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      
    }
    imgFactory.consume(img0);

    //while(!visualizer->wasStopped())
    while(1)
    {
        std::vector<cv::Point3f> pnp_points_test;
        pnp_points_test.push_back(cv::Point3f(0.0, 0, 0.0));
        pnp_points_test.push_back(cv::Point3f(0.0, 4.95, 0.0));
        pnp_points_test.push_back(cv::Point3f(3.8, 1.5, 0));
        pnp_points_test.push_back(cv::Point3f(1.63, 4.8, 0));

        // pnp_points_test.push_back(cv::Point3f(28.0, 0, 0.6));
        // pnp_points_test.push_back(cv::Point3f(8.0, 2.95, 0.6));
        // pnp_points_test.push_back(cv::Point3f(4.0, 1.6, 0));
        // pnp_points_test.push_back(cv::Point3f(4.0, 0, 0));
        // pnp_points_test.push_back(cv::Point3f(4.8, 0, 0));
        // pnp_points_test.push_back(cv::Point3f(4.0, 0.8, 0));
        // pnp_points_test.push_back(cv::Point3f(4.0, 0, 0.6));        
        // for (auto& pt : pnp_points_test) {
        //     // 将前X、右Y、上Z -> 右X、下Y、前Z
        //     float x = pt.y;   // 原世界Z变为相机X
        //     float y = -pt.z;  // 原世界X变为相机Y（符号根据下Y调整）
        //     float z = pt.x;   // 原世界Y变为相机Z
        //     pt = cv::Point3f(x, y, z);
        // }

        std::vector<cv::Point2f> reprojected_points;
        cv::projectPoints(pnp_points_test, this ->rvec, this -> tvec, this -> intrinsic, this -> distortion, reprojected_points);
        // for (size_t i = 0; i < pnp_image_points.size(); ++i) {
        // cv::circle(img0, pnp_image_points[i], 10, cv::Scalar(0, 255, 0), -1); // 绿色
        // cv::putText(img0, std::to_string(i), pnp_image_points[i], cv::FONT_HERSHEY_SIMPLEX, 2, cv::Scalar(0, 255, 0), 3);
        // }

        // 绘制投影点（红色）
        // for (size_t i = 0; i < reprojected_points.size(); ++i) {
        // cv::circle(img0, reprojected_points[i], 10, cv::Scalar(0, 0, 255), -1); // 红色
        // cv::putText(img0, std::to_string(i), reprojected_points[i], cv::FONT_HERSHEY_SIMPLEX, 2, cv::Scalar(0, 0, 255), 3);
        // }
        //cout << "pnp_image_points: " << pnp_image_points << endl;
        //cout << "reprojected_points: " << reprojected_points << endl;
        std::vector<Eigen::Vector3d> points;

        // string file_path = "/home/deternal/video/pcd/20250509_220101_cloud_frame_.pcd";
        // clouds = loadPCDFile("/home/deternal/video/pcd/20250509_220101_cloud_frame_.pcd");

        lidar.getcloud(background_cloud);
        lidar.getcloud(clouds);
        // std::string filename = "/home/deternal/video/pcd/" + std::string(datetime_str) + "_cloud_frame_.pcd";  
        // savePointCloudToPCD(clouds, filename);
        
        // 将点云数据转换为Open3D的PointCloud对象
        // for (const auto& point : clouds->points) {
        //   points.push_back(Eigen::Vector3d(point.x, point.y, point.z));
        // }

        // // 可视化点云
        // VisualizePointCloud(points);

        // if (!visualizer->updatePointCloud(clouds, "PointCloud")) {
        //     visualizer->addPointCloud(clouds, "PointCloud");
        //     visualizer->setPointCloudRenderingProperties(
        //         pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "PointCloud");
        // }

        // visualizer->spinOnce(100);
        // std::this_thread::sleep_for(std::chrono::milliseconds(100));
        // for (const auto& pt : clouds->points) 
        // {
        //     cv::Point2f uv = projectPointToImage(pt);
            
        //     // 过滤超出图像边界的点
        //     if (uv.x >=0 && uv.x < img0.cols && uv.y >=0 && uv.y < img0.rows) 
        //     {
        //         cv::circle(img0, uv, 2, cv::Scalar(255,255,0), -1); // 绿色实心圆点
        //     }
        // }        
 
        const auto& cloud_ptr = clouds;  // 获取第 i 个点云的智能指针
        const auto& cloud = *cloud_ptr;    // 通过解引用智能指针获取点云对象
        const auto timestamp = start_time + i * duration;
#ifdef RECORD_VIDEO

        // wri_1.write(src.img_org);
        radar.wri_2.write(img0);
        cout << "wri_2.write" << endl;        
        // cout << "wri_1.write" << endl;
        
#endif

        Frame frame(img0, cloud_ptr, timestamp);
        
        vector<Robot> robots = radar.runOnce(frame, map0);
        // cv::namedWindow("img", cv::WINDOW_NORMAL);
        // cv::resizeWindow("img", 1200, 800);
        // imshow("img", img0);        // waitKey(1);
        radar.handle_data(robots, map_robot_position);
        radar.handle_hero_data(robots, send_hero_pitch);
        //cout << "send_hero_pitch: " <<  send_hero_pitch << endl;
        radar.handle_sentry_data(robots, send_sentry);
        //radar.handle_ui_data(robots, interaction_figure);

        //std::cout << "Processed frame " << i << std::endl;
        i++; // 索引递增        
    }
#ifdef RECORD_VIDEO
    radar.wri_1.release();
    radar.wri_2.release();
#endif


    // auto [background_cloud, clouds] = readClouds("../assets/clouds");
    // if (images.size() != clouds.size()) {
    //     throw std::logic_error("sizes do not match");
    // }
    // const auto start_time = std::chrono::high_resolution_clock::now();
    // const auto duration = std::chrono::milliseconds(100);

    // radar.updateBackgroundCloud(background_cloud);


    // for (size_t i = 0; i < images.size(); ++i) {
    //     const auto& image = images[i];
    //     const auto& cloud = clouds[i];
    //     const auto timestamp = start_time + i * duration;
    //     Frame frame(image, cloud, timestamp);

    //     // if (!visualizer->updatePointCloud(cloud, "PointCloud")) {
    //     //     visualizer->addPointCloud(cloud, "PointCloud");
    //     //     visualizer->setPointCloudRenderingProperties(
    //     //         pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "PointCloud");
    //     // }

    //     // visualizer->spinOnce(100);
    //     // std::this_thread::sleep_for(std::chrono::milliseconds(100));
    //     // Frame frame(image);
    //     std::cout << "i:" << i << std::endl;
    
    //     radar.runOnce(frame, map0);
    // }

    //return EXIT_SUCCESS;
}
void set_camera_param(int exposure)
{
    
    //设置图像分辨率
    //camera.SetResolution(2, 3072, 2048);
    //camera.SetResolution(1, 1280, 720);
    // //设置曝光时间
    camera.SetExposureTime(exposure);
    // //设置曝光增益
    camera.SetGAIN(0, 18);
    // // camera.Set_Auto_BALANCE();
    // //设置采集帧率
    // camera.Set_AcquisitionFrameRate(1, 60);
    //设置gamma
    //camera.Set_Gamma(1, 0.8);cd
    
}
void Processer::GetImgThread(Factory<cv::Mat> &imgFactory)
{

    start_get_img:
    cv::VideoCapture videocapture("/home/deternal/radar/20250730_132403_org.avi");
    //cv::VideoCapture videocapture("/media/deternal/新加卷/数据集/2025-03-14_08-09-23.mkv");
    if(camera_mode == "camera")
    {
        camera.StartDevice(0);
        radar.exposure = 30000;
        set_camera_param(radar.exposure);
        camera.SetStreamOn(); 
    }
    // 初始化帧率计算相关变量
    size_t frame_count = 0; // 采集的帧数
    auto start_time = std::chrono::high_resolution_clock::now(); // 开始时间
    while (1) 
    {
        if(camera_mode == "video")
        {
            if (videocapture.isOpened())
            {
                videocapture.read(img0);
            }
            else
            {
                std::cout << "video is not opened" << std::endl;
                break;
            }
            if (img0.empty()) 
            {
                std::cout << "Empty frame captured." << std::endl;
                goto start_get_img; // 或者使用其他逻辑处理空帧
            }
            cv::waitKey(1);
        }
        if(camera_mode == "camera")
        {
            if(camera.GetFrame(img0))
            {
            }
            else 
            {
                std::cout << "get frame failed" << std::endl;
                goto start_get_img;
            }
        }
        imgFactory.produce(img0);
        // 更新帧率计算
        frame_count++;
        auto current_time = std::chrono::high_resolution_clock::now();
        auto elapsed_time = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();

        if (elapsed_time >= 1) // 每隔1秒计算一次帧率
        {
            double fps = static_cast<double>(frame_count) / elapsed_time;
            std::cout << "采集帧率: " << fps << " FPS" << std::endl;

            // 重置计数器和时间
            frame_count = 0;
            start_time = current_time;
        }
    }
}   

#ifdef USING_SERIAL
void Processer::ReceiveSerialThread()
{
    
    std::vector<uint8_t> progress_list;  // 标记进度列表
    uint8_t double_vulnerability_chance = 0;  // 拥有双倍易伤次数
    bool opponent_double_vulnerability = false;  // 双倍易伤触发状态
    std::vector<uint16_t> robot_HP;  // 机器人血量
    uint8_t target = 0;  // 飞镖当前目标

    // 预期的命令ID
    std::vector<uint8_t> progress_cmd_id = {0x02, 0x0C};  // 雷达标记进度的命令码
    std::vector<uint8_t> vulnerability_cmd_id = {0x02, 0x0E};  // 双倍易伤命令码
    std::vector<uint8_t> robot_HP_cmd_id = {0x00, 0x03};  // 机器人血量命令码
    std::vector<uint8_t> target_cmd_id = {0x01, 0x05};  // 飞镖目标命令码
    std::vector<uint8_t> sentry_information_cmd_id = {0x03, 0x01};  // 哨兵信息命令码
    std::vector<uint8_t> flyer_information_cmd_id = {0x03, 0x03};  // 飞手信息命令码
    // 初始化缓冲区
    std::vector<uint8_t> buffer;
    while (1)
    {
        uint8_t ch;
        //std::cout << 111 << std::endl;
        
        if (serialPort.get(reinterpret_cast<char&>(ch))) 
        {
            //std::cout << "Received raw byte: " << static_cast<int>(ch) << std::endl;
           
            buffer.push_back(static_cast<uint8_t>(ch));
            // 查找帧头（SOF）的位置
            auto sof_index = std ::find(buffer.begin(), buffer.end(), 0xA5);
            while (sof_index != buffer.end()) 
            {
                size_t index = std::distance(buffer.begin(), sof_index);
                //cout << "sof_index: " << index << endl;
                // 如果找到帧头，尝试解析数据包
                if (buffer.end() - sof_index >= 5) 
                {  
                   
                    // 从帧头开始解析数据包
                    auto packet_data_start = sof_index;
                    auto packet_data_end = buffer.end();
                    // 查找下一个帧头的位置
                    auto next_sof_index = std::find(sof_index + 1, buffer.end(), 0xA5);
                    
                    if (next_sof_index != buffer.end()) 
                    {
                        // 如果找到下一个帧头，说明当前帧头到下一个帧头之间是一个完整的数据包
                        packet_data_end = next_sof_index;

                    } 
                    else 
                    {
                        // 如果没找到下一个帧头，说明当前帧头到末尾不是一个完整的数据包
                        break;
                    }      
                    // std::cout << "Packet data: ";
                    // for (auto it = packet_data_start; it != packet_data_end; ++it) 
                    // {
                    //     std::cout << std::hex << b_baoleistatic_cast<int>(*it) << " ";
                    // }
                    // std::cout << std::endl;                    
                    // 提取数据包
                    std::vector<uint8_t> packet_data(packet_data_start, packet_data_end);                                        
                    // 解析数据包
                    auto progress_result = serial_->receive_packet(packet_data, progress_cmd_id, false);
                    auto vulnerability_result = serial_->receive_packet(packet_data, vulnerability_cmd_id, false);
                    auto target_result = serial_->receive_packet(packet_data, target_cmd_id, false);
                    auto sentry_information_result = serial_->receive_packet(packet_data, sentry_information_cmd_id, false);
                    auto robot_HP_result = serial_->receive_packet(packet_data, robot_HP_cmd_id, false);   
                    auto flyer_result = serial_->receive_packet(packet_data, flyer_information_cmd_id, false);                         

                    
                    //cout << "progress_data size: " << std::get<0>(progress_result) << endl;
                    //更新裁判系统数据，标记进度、易伤、飞镖目标
                    if (!std::get<0>(progress_result).empty()) 
                    {
                        
                        // 获取数据部分
                        std::vector<uint8_t> progress_data = std::get<1>(progress_result);
                        
                        // 检查数据长度是否正确
                        if (!progress_data.empty()) 
                        {
                            // for(int i = 0; i < 6; i++)
                            // {
                            //     cout << "progress_data[" << i << "]: " << static_cast<int>(progress_data[i]) << endl;
                            // }
                            // 解析每个 bit 的含义
                            //  != 0progress_list[0] = (progress_data[0] & 0x01) != 0;  // Hero Robot
                            // progress_list[1] = (progress_data[0] & 0x02) != 0;  // Engineer Robot
                            // progress_list[2] = (progress_data[0] & 0x04) != 0;  // Infantry 3 Robot
                            // progress_list[3] = (progress_data[0]& 0x08) != 0;  // Infantry 4 Robot
                            // progress_list[4] = (progress_data[0] & 0x10) != 0;  // Sentry Robot
                            // // 打印解析结果
                            // std::cout << "Hero Robot Vulnerable: " << progress_list[0] << std::endl;
                            // std::cout << "Engineer Robot Vulnerable: " << progress_list[1] << std::endl;
                            // std::cout << "Infantry 3 Robot Vulnerable: " << progress_list[2] << std::endl;
                            // std::cout << "Infantry 4 Robot Vulnerable: " << progress_list[3] << std::endl;
                            // std::cout << "Infantry 5 Robot Vulnerable: " << progress_list[4] << std::endl;
                            // std::cout << "Sentry Robot Vulnerable: " << progress_list[5] << std::endl;
                        }
                    }
                    else
                    {
                        //std::cout << "Failed to receive progress data." << std::endl;
                    }

                    if (!std::get<0>(vulnerability_result).empty()) 
                    {
                        std::vector<uint8_t> received_data2 = std::get<1>(vulnerability_result);
                        if (!received_data2.empty()) 
                        {
                            // 解析 radar_info
                        uint8_t radar_info_byte = received_data2[0];

                        auto [vulnerability_chance, vulnerability_opponent] = serial_ -> Radar_decision(radar_info_byte);
                        vulnerability_sub = vulnerability_chance - last_vulnerability_chance;
                        last_vulnerability_chance = vulnerability_chance;
                        
                        // 输出结果
                        std::cout << "双倍易伤机会: " << static_cast<int>(vulnerability_chance) << std::endl;
                        std::cout << "对方是否触发双倍易伤: " << (vulnerability_opponent ? "是" : "否") << std::endl;
                        }
                    }
                    else
                    {
                        //std::cout << "Failed to receive vulnerability data." << std::endl;
                    }

                    // if (!std::get<0>(target_result).empty()) 
                    // {
                    //     auto received_data3 = std::get<1>(target_result);
                    //     // 从字节数组的第二个字节中提取第 6-7 位的值，表示“飞镖此时选定的击打目标”
                    //     target = (received_data3[1] & 0b1100000) >> 5;
                    //     std::cout << "Target: " << static_cast<int>(target) << std::endl;
                    // }
                    // else
                    // {
                    //    //std::cout << "Failed to receive target data." << std::endl;
                    // }

                    if (!std::get<0>(sentry_information_result).empty()) 
                    {
                        std::vector<uint8_t> received_data4 = std::get<1>(sentry_information_result);
                        if (!received_data4.empty())
                        {
                            radar.sentry_flag = received_data4[6];
                            std::cout << "哨兵信息----：" << static_cast<int>(radar.sentry_flag) << std::endl;
                            // for (auto byte : received_data4) 
                            // {
                                
                            //     std::cout << static_cast<int>(byte) << " ";
                            // }
                            // std::cout << std::endl;
                        }

                    }
                    if (!std::get<0>(flyer_result).empty()) 
                    {
                        cout << "收到飞手信息" << endl;
                        std::vector<uint8_t> received_data6 = std::get<1>(flyer_result);
                        if (!received_data6.empty())
                        {
                            flyer_flag = received_data6[8];
                            std::cout << "飞手是否按键：" << flyer_flag << std::endl;
                            // for (auto byte : received_data4) 
                            // {
                                
                            //     std::cout << static_cast<int>(byte) << " ";
                            // }
                            // std::cout << std::endl;
                        }

                    }

                    // if (!std::get<0>(robot_HP_result).empty()) 
                    // {
                    //     std::vector<uint8_t> received_data5 = std::get<1>(robot_HP_result);
                    //     if (!received_data5.empty()) 
                    //     {
                    //         cout << "收到血量数据" << endl;
                    //         // 解析数据到结构体
                    //         RobotHP robot_hp;
                    //         std::memcpy(&robot_hp, received_data5.data(), sizeof(RobotHP));

                    //         std::cout << std::dec << std::endl;
                    //         // 输出红方血量（十进制）
                    //         std::cout << "===== 红方血量 =====" << std::endl;
                    //         std::cout << "英雄机器人1血量: " << static_cast<int>(robot_hp.red_1_robot_HP) << std::endl;
                    //         std::cout << "工程机器人2血量: " << static_cast<int>(robot_hp.red_2_robot_HP) << std::endl;
                    //         std::cout << "步兵机器人3血量: " << static_cast<int>(robot_hp.red_3_robot_HP) << std::endl;
                    //         std::cout << "步兵机器人4血量: " << static_cast<int>(robot_hp.red_4_robot_HP) << std::endl;
                    //         std::cout << "哨兵机器人7血量: " << static_cast<int>(robot_hp.red_7_robot_HP) << std::endl;
                    //         std::cout << "前哨站血量: " << static_cast<int>(robot_hp.red_outpost_HP) << std::endl;
                    //         std::cout << "基地血量: " << static_cast<int>(robot_hp.red_base_HP) << std::endl;

                    //         // 输出蓝方血量（十进制）
                    //         std::cout << "\n===== 蓝方血量 =====" << std::endl;
                    //         std::cout << "英雄机器人1血量: " << static_cast<int>(robot_hp.blue_1_robot_HP) << std::endl;
                    //         std::cout << "工程机器人2血量: " << static_cast<int>(robot_hp.blue_2_robot_HP) << std::endl;
                    //         std::cout << "步兵机器人3血量: " << static_cast<int>(robot_hp.blue_3_robot_HP) << std::endl;
                    //         std::cout << "步兵机器人4血量: " << static_cast<int>(robot_hp.blue_4_robot_HP) << std::endl;
                    //         std::cout << "哨兵机器人7血量: " << static_cast<int>(robot_hp.blue_7_robot_HP) << std::endl;
                    //         std::cout << "前哨站血量: " << static_cast<int>(robot_hp.blue_outpost_HP) << std::endl;
                    //         std::cout << "基地血量: " << static_cast<int>(robot_hp.blue_base_HP) << std::endl;

                    //     }
                    // }
                    // else
                    // {
                    //     //std::cout << "Failed to receive robot HP data." << std::endl;
                    // }

                    // 从缓冲区中移除已解析的数据包
                    buffer.erase(buffer.begin(), packet_data_end);

                    // 继续寻找下一个帧头的位置
                    sof_index = std::find(buffer.begin(), buffer.end(), 0xA5);
                } 
                else 
                {
                    // 缓冲区中的数据不足以解析帧头，继续读取串口数据
                    break;
                }    
            }
            //解析频率为0.2秒
            //std::this_thread::sleep_for(std::chrono::milliseconds(200));             
        }
    }
}


void Processer::SendSerialThread()
{
    std::mutex serialMutex;
    uint8_t seq = 0, seq2 = 0, seq3 = 0, seq4 = 0;

    while (1)
    {
        std::lock_guard<std::mutex> lock(serialMutex);
        // 生成第一个数据包
        auto data = this->build_data_radar(map_robot_position);
        auto [packet, new_seq] = serial_->build_send_packet(data, seq++, {0x03, 0x05});

        // 序列化数据
        std::vector<uint16_t> buffer(packet.size());
        std::memcpy(buffer.data(), packet.data(), packet.size() * sizeof(uint8_t));

        // 发送数据
        try 
        {
            serialPort.write(reinterpret_cast<const char*>(buffer.data()), buffer.size() * sizeof(uint16_t));
            serialPort.flush(); // 强制刷新缓冲区
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "发送失败: " << e.what() << std::endl;
        }


        //生成第二个数据包
        Eigen::Vector2d aiming_pitch_yaw = {send_hero_pitch, 0};
        //cout << "send_hero_pitch: " << send_hero_pitch << endl;
        auto data2 = this->build_data_hero(aiming_pitch_yaw, radar.state);
        auto [packet2, new_seq2] = serial_->build_send_packet(data2, seq++, {0x03, 0x01});

        //序列化数据received_data4
        std::vector<uint16_t> buffer2(packet2.size());
        std::memcpy(buffer2.data(), packet2.data(), packet2.size() * sizeof(uint8_t));

        // 发送数据
        try 
        {
            serialPort.write(reinterpret_cast<const char*>(buffer2.data()), buffer2.size() * sizeof(uint16_t));
            serialPort.flush(); // 强制刷新缓冲区
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "发送失败: " << e.what() << std::endl;
        }

        //生成第三个数据包
        // chance_flag++;
        // if(chance_flag%2 == 0)
        //     radar_cmd = 1;
        // if(chance_flag%2 == 1)
        //     radar_cmd = 2;
        // cout << "radar_cmd: " << radar_cmd << endl;
        if(vulnerability_sub == 1)
            radar_cmd++;

        // if(vulnerability_chance == 1 || vulnerability_chance == 2)
        //     radar_cmd++;
        if(radar_cmd > 2)
            radar_cmd = 2;
        auto data3 = this->build_data_vulnerability(radar_cmd);
        auto [packet3, new_seq3] = serial_->build_send_packet(data3, seq++, {0x01, 0x21});     

        std::vector<uint16_t> buffer3(packet3.size());
        std::memcpy(buffer3.data(), packet3.data(), packet3.size() * sizeof(uint8_t));

        // 发送数据
        try 
        {
            serialPort.write(reinterpret_cast<const char*>(buffer3.data()), buffer3.size() * sizeof(uint16_t));
            serialPort.flush(); // 强制刷新缓冲区
        } 
        catch (const std::exception& e) 
        {
            std::cerr << "发送失败: " << e.what() << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // //生成第三个数据包 send_sentry
        // auto data3 = this->build_data_sentry(send_sentry, radar.state);
        // auto [packet3, new_seq3] = serial_->build_send_packet(data3, seq++, {0x03, 0x01});

        // // 序列化数据
        // std::vector<uint16_t> buffer3(packet3.size());
        // std::memcpy(buffer3.data(), packet3.data(), packet3.size() * sizeof(uint8_t));

        // // 发送数据
        // try 
        // {
        //     serialPort.write(reinterpret_cast<const char*>(buffer3.data()), buffer3.size() * sizeof(uint16_t));
        //     serialPort.flush(); // 强制刷新缓冲区
        // } 
        // catch (const std::exception& e) 
        // {
        //     std::cerr << "发送失败: " << e.what() << std::endl;
        // }

        // auto data4 = this->build_data_figure(interaction_figure, "B");
        // auto [packet4, new_seq4] = serial_->build_send_packet(data4, seq4++, {0x03, 0x01});

        // // 序列化数据
        // std::vector<uint16_t> buffer4(packet4.size());
        // std::memcpy(buffer4.data(), packet4.data(), packet4.size() * sizeof(uint8_t));

        // // 发送数据
        // try 
        // {
        //     serialPort.write(reinterpret_cast<const char*>(buffer4.data()), buffer4.size() * sizeof(uint16_t));
        //     serialPort.flush(); // 强制刷新缓冲区
        // } 
        // catch (const std::exception& e) 
        // {
        //     std::cerr << "发送失败: " << e.what() << std::endl;
        // }

        // 控制发送间隔
        
    }

}
#endif


