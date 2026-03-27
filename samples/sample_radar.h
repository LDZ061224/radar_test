/**
 * @file sample_radar.h
 * @author zmsbruce (zmsbruce@163.com)
 * @brief This file is a sample using the provided libraries for detecting,
 * locating and tracking.
 * @date 2024-04-13
 *
 * @copyright (c) 2024 HITCRT
 * All rights reserved.
 *
 */

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <string_view>
#include <vector>
#include "ThreadControl.h"
#include "frame.h"
#include "radar.h"
#include "cnpy.h"
#include "yaml-cpp/yaml.h"
#include <unordered_set>

using namespace radar;
// #define USING_SERIAL
#define RECORD_VIDEO
static constexpr int kClassNum = 12;
static constexpr int kMaxBatchSize = 20;
static constexpr int kOptBatchSize = 4;

struct DisappearanceInfo {
    std::chrono::steady_clock::time_point last_seen;
    int disappearance_count = 0;
    size_t current_point_index = 0;
    std::chrono::steady_clock::time_point last_sent_time;
    double last_position_x = 0.0;  // 新增：最后出现位置X
    double last_position_y = 0.0;  // 新增：最后出现位置Y
};

/**
 * @brief A sample class of using provided libraries for detecting, locating
 * and tracking.
 *
 */
class SampleRadar {
   public:
    /**
     * @brief Constructor of the class
     *
     * @param car_path Filename of the car TensorRT engine.
     * @param armor_path Filename of the armor TensorRT engine.
     * @param image_size Size of input images.
     * @param intrinsic The intrinsic matrix.
     * @param lidar_to_camera The transform matrix(4x4) from lidar coordinate to
     * camera coordinate.
     * @param world_to_camera The transform matrix(4x4) from world coordinate to
     * camera coordinate.
     * @param lidar_noise The uncertainty of points provided by the lidar(m).
     * are the same.
     */
    SampleRadar(std::string_view car_path, std::string_view armor_path,
                cv::Size image_size, const cv::Matx33f& intrinsic,
                const cv::Matx44f lidar_to_camera,
                const cv::Matx44f& world_to_camera,
                const cv::Point3f& lidar_noise)
        : detector_(std::make_unique<RobotDetector>(
              //car_path, armor_path, kClassNum, kMaxBatchSize, kOptBatchSize)),
              car_path, armor_path, image_size, kClassNum, kMaxBatchSize,
              kOptBatchSize)),
          locator_(std::make_unique<Locator>(image_size.width,
                                             image_size.height, intrinsic,
                                             lidar_to_camera, world_to_camera)),
          tracker_(std::make_unique<Tracker>(lidar_noise, kClassNum)) {
            loadParam("/home/lzc/tromac_detect_test/config/test.yaml", "test_param");

          }

    std::vector<Robot> runOnce(const Frame& frame, cv::Mat& map);
    double getAngle_RungeKutta4_Dichotomy(double distance, double z) noexcept;
    Eigen::Vector2d RungeKutta4(double& theta, double& stop_iterate_x) noexcept;
    void handle_data(std::vector<Robot>& robots, MapRobotPosition& map_robot_position);
    void handle_hero_data(std::vector<Robot>&robots, float& send_hero_pitch);
    void handle_sentry_data(std::vector<Robot>& robots,  SendSentry& send_sentry);
    void handle_ui_data(std::vector<Robot>& robots, InteractionFigureT& interaction_figure);
    void visualize(const Frame& frame, std::vector<Robot>& robots, int fps, cv::Mat& map);
    bool loadParam(std::string path, std::string param_name);
    
    void updateBackgroundCloud(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, const cv::Mat& image);

    std::string state = "B";
    int exposure = 200000;
    float hero_pitch;
    uint8_t hero_flag = 0;
    int sentry_flag = 0;
    double car_height = 0.43;
    double imu_pitch = 1.0;
    double bullet_speed = 15.7; 
    // double bullet_speed = 15.5; 
    cv::VideoWriter wri_1, wri_2;
    struct Bullet{
        double x;     // x 坐标is_high = 0;
        double y;     // y 坐标
        double v;     // v_3 飞行速度绝对值
        double theta; // theta 飞行角度 水平为0度 垂直为90度
    };
    struct Area
    {
        vector<cv::Point> points;
        string name;
    };
    // 定义常规预警区域
    std::vector<Area> NormalAreas, HeroBaseAreas, SentryAreas;
    std::string getRobotArea(const cv::Point2f map_loc, const std::vector<Area>& Areas);
    vector<Robot> getRobotInArea(vector<Robot>& robots, Area& Area);
    bool isInArea(const cv::Point2f map_loc, const Area& Area);
    void drawPolygon(cv::Mat& image, Area region, const cv::Scalar& color);

    Area r_huangao, r_diaoshe, r_baolei, r_gonglu, r_goudong, r_suidao, r_base_1, r_sentry_5, r_sentry_6, r_sentry_7, r_sentry_1_3,
        b_huangao, b_diaoshe, b_baolei, b_gonglu, b_goudong, b_suidao, b_base_1, b_sentry_5, b_sentry_6, b_sentry_7, b_sentry_1_3;
    std::unordered_map<Label, DisappearanceInfo> disappearance_info_;
   private:
    // SampleRadar() = delete;

    std::unique_ptr<RobotDetector> detector_;
    std::unique_ptr<Locator> locator_;
    std::unique_ptr<Tracker> tracker_;

};
class Processer
{
public:
    Processer();
    ~Processer();

    /*
    * @brief
    * @return
    */
    void GetImgThread(Factory<cv::Mat> &imgFactory);
    std::vector<uint8_t> build_data_radar(MapRobotPosition &mapRobotPosition);
    std::vector<uint8_t> build_data_hero(Eigen::Vector2d& aiming_pitch_yaw, std::string state);
    std::vector<uint8_t> build_data_vulnerability(uint8_t radar_cmd);
    std::vector<uint8_t> build_data_sentry(SendSentry send_sentry, std::string state);
    std::vector<uint8_t> build_data_figure(InteractionFigureT interaction_figure, std::string state);
    void SendSerialThread();

    void ReceiveSerialThread();


    /*
    * @brief 
    * @return 
    */
    void MainThread(Factory<cv::Mat> &imgFactory);
    void ReadWorldYAMLFile(const string& filename, vector<cv::Point3f>& pnp_points);
    std::vector<cv::Point2f> readPointsFromFile(const std::string& filename);
    cv::Matx44f lidar_to_camera;   // 雷达到相机的变换矩阵
    cv::Mat rvec, tvec;
    cv::Matx33f intrinsic;        // 相机内参矩阵
    cv::Vec<double, 5> distortion; // 畸变参数
    cv::Matx44f world_to_camera;   // 世界到相机的变换矩阵
    std::unique_ptr<MySerial> serial_;
    SampleRadar radar;
private:

};

