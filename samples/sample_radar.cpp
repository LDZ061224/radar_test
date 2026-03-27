#include "sample_radar.h"
/**
 * @brief Updates the background depth map using the input cloud.
 *
 * @note This function is only used for demonstration using pre-processed
 * background point cloud stored on disk. Actually the acquisition of background
 * is accumulated by the input clouds.
 *
 * @param cloud The pointer of a point cloud containing the background.
 */
// 辅助函数：判断标签是否属于红方
bool isRed(int label) {
    return label >= RedHero && label <= RedSentry;
}

// 辅助函数：判断标签是否属于蓝方
bool isBlue(int label) {
    return label >= BlueHero && label <= BlueSentry;
}

float calculateDistance(const cv::Point3f& p1, const cv::Point3f& p2) {
    return cv::norm(p1 - p2);

}

void SampleRadar::updateBackgroundCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, const cv::Mat& image) {
    locator_->update(cloud, image);
}

/**
 * @brief The complete task of detecting, locating and tracking.
 *
 * @param frame A frame object including an image, a point cloud and a time
 * stamp.
 * @return The vector of robots detected.
 */
auto last_time = std::chrono::high_resolution_clock::now();
std::vector<Robot> SampleRadar::runOnce(const Frame& frame, cv::Mat& map) {
    auto current_time = std::chrono::high_resolution_clock::now();
    auto future_locate = std::async(std::launch::async, [&] {
        
        locator_->update(frame.point_cloud().value_or(nullptr), frame.image().value_or(cv::Mat()));
        locator_->cluster();
    });


    auto future_detect = std::async(std::launch::async, [&] {
        return detector_->detect(frame.image().value_or(cv::Mat()), map);
    });
    

    future_locate.get();

    auto robots = future_detect.get();

    // std::cout << "get robot" << std::endl;

    locator_->search(robots);
    

    tracker_->update(robots, frame.timestamp().value_or(
                                 std::chrono::high_resolution_clock::now()));
    last_time = std::chrono::high_resolution_clock::now();
    // 计算帧率
    double fps = 1000/(std::chrono::duration_cast<std::chrono::milliseconds>(last_time - current_time).count());
    //cout << "FPS: " << fps << endl;
    
    visualize(frame, robots, fps, map);
    //hero_pitch = locator_->get_angle();
        
    return robots;
}

void SampleRadar::handle_data(std::vector<Robot>& robots, MapRobotPosition& map_robot_position)
{
    std::unordered_set<Label> current_labels;
    for (auto& robot : robots) 
    {
        if (robot.rect().has_value()) 
        {
            auto label = static_cast<Label>(robot.label().value_or(-1));
            if(state == "B")
            {
                if(robot.label().value_or(-1) == Label::RedHero)
                {
                    map_robot_position.hero_position_x = robot.location().value().x * 100;
                    map_robot_position.hero_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;                
                }
                if(robot.label().value_or(-1) == Label::RedEngineer)
                {
                    map_robot_position.engineer_position_x = robot.location().value().x * 100;
                    map_robot_position.engineer_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;                 
                }
                if(robot.label().value_or(-1) == Label::RedInfantryThree)
                {
                    map_robot_position.infantry_3_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_3_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100; 
                }
                if(robot.label().value_or(-1) == Label::RedInfantryFour)
                {
                    map_robot_position.infantry_4_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_4_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100; 
                }
                if(robot.label().value_or(-1) == Label::RedInfantryFive)
                {
                    map_robot_position.infantry_5_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_5_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100; 
                }
                if(robot.label().value_or(-1) == Label::RedSentry)
                {
                    map_robot_position.sentry_position_x = robot.location().value().x * 100;
                    map_robot_position.sentry_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100; 
                }
            }
            else if(state == "R")
            {
                if(robot.label().value_or(-1) == Label::BlueHero)
                {
                    map_robot_position.hero_position_x = robot.location().value().x * 100;
                    map_robot_position.hero_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;         
                }
                if(robot.label().value_or(-1) == Label::BlueEngineer)
                {
                    map_robot_position.engineer_position_x = robot.location().value().x * 100;
                    map_robot_position.engineer_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;         
                }
                if(robot.label().value_or(-1) == Label::BlueInfantryThree)
                {
                    map_robot_position.infantry_3_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_3_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;             
                }
                if(robot.label().value_or(-1) == Label::BlueInfantryFour)
                {
                    map_robot_position.infantry_4_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_4_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;                 
                }
                if(robot.label().value_or(-1) == Label::BlueInfantryFive)
                {
                    map_robot_position.infantry_5_position_x = robot.location().value().x * 100;
                    map_robot_position.infantry_5_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;             
                }
                if(robot.label().value_or(-1) == Label::BlueSentry)
                {
                    map_robot_position.sentry_position_x = robot.location().value().x * 100;
                    map_robot_position.sentry_position_y = robot.location().value().y * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_x = robot.location().value().x * 100;
                    disappearance_info_[static_cast<radar::Label>(label)].last_position_y = robot.location().value().y * 100;                     
                
                }
                // cout << "map_robot_position.hero_position_x = " << map_robot_position.hero_position_x << endl;
                // cout << "map_robot_position.hero_position_y = " << map_robot_position.hero_position_y << endl;
                // cout << "map_robot_position.engineer_position_x = " << map_robot_position.engineer_position_x << endl;
                // cout << "map_robot_position.engineer_position_y = " << map_robot_position.engineer_position_y << endl;
                // cout << "map_robot_position.infantry_3_position_x = " << map_robot_position.infantry_3_position_x << endl;
                // cout << "map_robot_position.infantry_3_position_y = " << map_robot_position.infantry_3_position_y << endl;
                // cout << "map_robot_position.infantry_4_position_x = " << map_robot_position.infantry_4_position_x << endl;
                // cout << "map_robot_position.infantry_4_position_y = " << map_robot_position.infantry_4_position_y << endl;
                // cout << "map_robot_position.infantry_5_position_x = " << map_robot_position.infantry_5_position_x << endl;
                // cout << "map_robot_position.infantry_5_position_y = " << map_robot_position.infantry_5_position_y << endl;
                // cout << "map_robot_position.sentry_position_x = " << map_robot_position.sentry_position_x << endl;  
                // cout << "map_robot_position.sentry_position_y = " << map_robot_position.sentry_position_y << endl;
            }
            current_labels.insert(label);
            disappearance_info_[static_cast<radar::Label>(label)].last_seen = std::chrono::steady_clock::now();
        }
    }
}

double SampleRadar::getAngle_RungeKutta4_Dichotomy(double distance, double z) noexcept {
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
        //cout << "o[0] = " << o[0] << " o[1] = " << o[1] << endl;
        if (o[0] != -1) {
            compute_y = o[0];
            t_sum = o[1];
        } else {
            std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
            return -1;
        }
        // cout << "compute_y = " << compute_y << endl;
        // cout << "eigen_xyz_world.z() = " << z << endl;
        // cout << "abs = " << std::fabs(compute_y - z) << endl;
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
        //std::cout << "pitch_absolute_angle: " << pitch_absolute_angle << std::endl;
        return pitch_absolute_angle;
    } else {
        std::cout << "四阶龙格-库塔————二分查找错误" << std::endl;
        return -1;
    }
}

Eigen::Vector2d SampleRadar::RungeKutta4(double& theta, double& stop_iterate_x) noexcept
{
    //大弹丸参数
    // double rongo_kuta_max_iterations = 3000;
    // const double m = 0.0445;
    // const double f_coefficient = 0.00055;
    // const double t_h = 0.003;
    double rongo_kuta_max_iterations = 3000;
    const double m = 0.0445;
    const double f_coefficient = 0.00044;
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
void SampleRadar::handle_hero_data(std::vector<Robot>& robots, float& send_hero_pitch)
{
    bool is_high = false;
    cv::Point3f hero_lidar_pos, hero_world_pos;
    // 第一次遍历：查找所有哨兵
    for (const auto& robot : robots) {
        // 获取标签并校验
        const auto label = robot.label();
        if (!label.has_value()) continue;
        
        const int label_val = label.value();
        
        if (state == "B" && label_val != BlueHero) continue;
        if (state == "R" && label_val != RedHero) continue;
        // 获取位置信息
        const auto lidar_location = robot.lidar_location();
        if (!lidar_location.has_value()) continue;
        //cout << "lidar_location: " << lidar_location.value() << endl;
        hero_lidar_pos = lidar_location.value() * 1e3;

        const auto world_location = robot.location();
        hero_world_pos = world_location.value()* 1e3;
        //cout << "robot.map_location = " << robot.map_location << endl;
        
        if(state == "B")
        {
            //is_high = isInArea(robot.map_location, b_base_1);
            is_high = robot.map_location.x <  1600;
        }
        else if(state == "R")
        {
            //is_high = isInArea(robot.map_location, r_base_1);
            is_high = robot.map_location.x > 1120;
        }
   
    }    

    std::ifstream file("/home/lzc/tromac_detect_test/src/locate/click_data.txt");
    if (!file.is_open()) {
        std::cerr << "Failed to open file for reading." << std::endl;
        return ;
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
    //cout <<"hero_lidar_pos: "<< hero_lidar_pos << endl;
    if(hero_lidar_pos.x != 0 && hero_lidar_pos.y != 0) 
    {
        // std::cout << "robot_world_location: (" << hero_lidar_pos.x << ", " << hero_lidar_pos.y << ", " << hero_lidar_pos.z << ")" << std::endl;
        // std::cout << "base_world_point: (" << base_world_point.x << ", " << base_world_point.y << ", " << base_world_point.z << ")" << std::endl;
        // std::cout << "base_lidar_point: (" << base_lidar_point.x << ", " << base_lidar_point.y << ", " << base_lidar_point.z << ")" << std::endl;
        // std::cout << "robot_lidar_location: (" << hero_world_pos.x << ", " << hero_world_pos.y << ", " << hero_world_pos.z << ")" << std::endl;
        cv::Point3f difference =(base_lidar_point - hero_lidar_pos) / 1000;
        double distance = sqrt(difference.x * difference.x + difference.y * difference.y + difference.z * difference.z);
        double z = 1.1 - car_height;
        // double z = 1.1 - 0.43;
        //is_high = 0;
        cout << "is_high = " << is_high << endl;
        if(is_high)
        {
            z -= 0.3;
            //cout << "is_high" << endl;
        }
        double level_distance = sqrt(distance * distance - z * z) -0.1;
        cout << "level_distance = " << level_distance << endl;
        // cout << "z = " << z << endl;  旧 1.0  新 0.4
        if(level_distance > 2 && level_distance < 30)
        {
            send_hero_pitch = getAngle_RungeKutta4_Dichotomy(level_distance, z) -imu_pitch;
        }
    }
    else
    {
        hero_flag = 0;
        send_hero_pitch = 0;
    }
    if(send_hero_pitch > 0)
    {
        hero_flag = 1;
    }

    std::cout << "Angle: " << send_hero_pitch   << std::endl;
    // cout << "hero_flag = " << hero_flag << endl;

}
void SampleRadar::handle_sentry_data(std::vector<Robot>& robots, SendSentry& send_sentry)
{
    cv::Point2f sentry_pos;
    const bool is_blue = (state == "B");
    bool has_sentry_flag = false;
    for (const auto& robot : robots) {
        // 获取机器人标签
        const auto label = robot.label();
        if (!label.has_value()) continue;
        
        const int label_val = label.value();
        
        // 判断是否为我方哨兵（假设BlueSentry/RedSentry是枚举值）
        if ((is_blue && label_val == BlueSentry) || 
            (!is_blue && label_val == RedSentry)) {
            // 获取位置信息
            const auto location = robot.location();
            if (!location.has_value()) continue;
            sentry_pos = cv::Point2f(location.value().x,location.value().y);
            has_sentry_flag = true;
            break;  // 找到即退出循环
        }
    }
    Area target_area;
    switch(sentry_flag) {
        case 1: case 3: target_area = is_blue ? b_sentry_1_3 : r_sentry_1_3; break;
        case 5: target_area = is_blue ? b_sentry_5 : r_sentry_5; break;
        case 6: target_area = is_blue ? b_sentry_6 : r_sentry_6; break;
        case 7: target_area = is_blue ? b_sentry_7 : r_sentry_7; break;
        default: return;  // 无效的sentry_flag
    }
    vector<Robot> potential_enemies;
    for (const auto& robot : robots) {
        const auto label = robot.label();
        if (!label.has_value()) continue;
        
        const int label_val = label.value();
        if ((is_blue && (label_val >= BlueHero && label_val <= BlueSentry)) ||
            (!is_blue && (label_val >= RedHero && label_val <= RedSentry))) {
            continue;
        }
        potential_enemies.push_back(robot);
    }
    if(has_sentry_flag)
    {
        vector<Robot> inarea_robots = getRobotInArea(potential_enemies, target_area);
        if(!inarea_robots.empty()) 
        {
            send_sentry.warning = 1;
            // 查找最近敌人
            float min_distance = FLT_MAX;
            cv::Point2f closest_enemy_pos;
            for (const auto& enemy : inarea_robots) 
            {
                const auto enemy_loc = enemy.location();
                if (!enemy_loc.has_value()) continue;
                
                const cv::Point2f enemy_pos(enemy_loc.value().x, enemy_loc.value().y);
                const float distance = cv::norm(sentry_pos - enemy_pos);
                
                if (distance < min_distance) 
                {
                    min_distance = distance;
                    closest_enemy_pos = enemy_pos;
                }
            }
            if (min_distance != FLT_MAX) 
            {
                const float dx = closest_enemy_pos.x - sentry_pos.x;
                const float dy = closest_enemy_pos.y - sentry_pos.y;
                float angle_rad, angle_deg;
                if(state == "R")
                {
                    // 计算方位角（弧度转角度）
                    angle_rad = std::atan2(dy, dx);
                    angle_deg = angle_rad * 180.0f / M_PI;
                }            
                if(state == "B")
                {
                    // 计算方位角（弧度转角度）
                    angle_rad = std::atan2(-dy, dx) ;
                    angle_deg = -angle_rad * 180.0f / M_PI+ 180;
                }
                // 规范化到[0, 360)度
                angle_deg = std::fmod(angle_deg + 360.0f, 360.0f);
                
                // 转换为-180到180度表示（前方为0度，左侧为正，右侧为负）
                if (angle_deg > 180.0f) {
                    angle_deg -= 360.0f;
                }
                
                // 格式化输出
                std::cout << std::fixed << std::setprecision(2)
                            << "Sentry " << (is_blue ? "Blue" : "Red")
                            << " at (" << sentry_pos.x << ", " << sentry_pos.y << ")"
                            << " has closest enemy at angle: " 
                            << std::setw(6) << angle_deg << "°"
                            << " Distance: " << min_distance << "m" 
                            << std::endl;

                // 将信息存入send_sentry结构
                send_sentry.angle = angle_deg;
                send_sentry.distance = min_distance;    
            }
        }

    }


    // for (const auto& robot : robots) {
    //     // 确定阵营
        
    //     // 获取标签并校验
    //     const auto label = robot.label();
    //     if (!label.has_value()) continue;
        
    //     const int label_val = label.value();

    //     // 过滤非哨兵单位
    //     if (state == "B" && label_val != BlueSentry) continue;
    //     if (state == "R" && label_val != RedSentry) continue;
        
    //     // 获取位置信息
    //     const auto location = robot.location();
    //     if (!location.has_value()) continue;
    //     const cv::Point3f sentry_pos = location.value();
        

    //     std::optional<cv::Point3f> closest_enemy_pos; 
    //     float min_distance = std::numeric_limits<float>::max(); // 初始化为最大浮点数

    //     // 第二次遍历：查找最近的敌方单位
    //     for (const auto& other : inarea_robots) {

    //         // 跳过自身
    //         if (&robot == &other) continue;
            
    //         // 获取敌方标签
    //         const auto other_label = other.label();
    //         if (!other_label.has_value()) continue;
            
    //         const int other_label_val = other_label.value();
            

            
    //         // 获取敌方位置
    //         const auto other_loc = other.location();
    //         if (!other_loc.has_value()) continue;
            
    //         // 计算距离
    //         const float distance = cv::norm(sentry_pos - other_loc.value());
            
    //         // 更新最近敌方单位
    //         if (distance < min_distance) {
    //             min_distance = distance;
    //             closest_enemy_pos = other_loc.value();
    //         }
    //     }
    //     if(closest_enemy_pos.has_value())
    //     {
    //         const float dx = closest_enemy_pos.value().x - sentry_pos.x;
    //         const float dy = closest_enemy_pos.value().y - sentry_pos.y;
    //         float angle_rad, angle_deg;
    //         if(state == "R")
    //         {
    //             // 计算方位角（弧度转角度）
    //             angle_rad = std::atan2(dy, dx);
    //             angle_deg = angle_rad * 180.0f / M_PI;
    //         }            
    //         if(state == "B")
    //         {
    //             // 计算方位角（弧度转角度）
    //             angle_rad = std::atan2(-dy, dx) ;
    //             angle_deg = -angle_rad * 180.0f / M_PI+ 180;
    //         }
    //         // 规范化到[0, 360)度
    //         angle_deg = std::fmod(angle_deg + 360.0f, 360.0f);
            
    //         // 转换为-180到180度表示（前方为0度，左侧为正，右侧为负）
    //         if (angle_deg > 180.0f) {
    //             angle_deg -= 360.0f;
    //         }
            
    //         // 格式化输出
    //         std::cout << std::fixed << std::setprecision(2)
    //                     << "Sentry " << (is_blue ? "Blue" : "Red")
    //                     << " at (" << sentry_pos.x << ", " << sentry_pos.y << ")"
    //                     << " has closest enemy at angle: " 
    //                     << std::setw(6) << angle_deg << "°"
    //                     << " Distance: " << min_distance << "m" 
    //                     << std::endl;

    //         // 将信息存入send_sentry结构
    //         send_sentry.angle = angle_deg;
    //         send_sentry.distance = min_distance;    
    //     }
    

    // } 
}
void SampleRadar::handle_ui_data(std::vector<Robot>& robots, InteractionFigureT& interaction_figure)
{
    interaction_figure.figure_name[0] = 1;
    interaction_figure.figure_name[1] = 1;
    interaction_figure.figure_name[2] = 1;
    interaction_figure.operate_tpye = 1;
    interaction_figure.figure_tpye = 1;
    interaction_figure.layer = 0;
    interaction_figure.color = 1;
    interaction_figure.width = 10;
    interaction_figure.start_x = 800;
    interaction_figure.start_y = 400;
    interaction_figure.details_d = 1000;
    interaction_figure.details_e = 600;
}
/**
 * @brief Gets the `cv::Scalar` color by the label of the input `Robot` object.
 *
 * @param robot The robot class.
 * @return the `cv::Scalar` color
 */
static cv::Scalar cvColor(const Robot& robot) {
    auto label = robot.label().value_or(-1);
    switch (label) {
        case Label::BlueHero:
        case Label::BlueEngineer:
        case Label::BlueInfantryThree:
        case Label::BlueInfantryFour:
        case Label::BlueInfantryFive:
        case Label::BlueSentry:
            return cv::Scalar(255, 0, 0);
        case Label::RedHero:
        case Label::RedEngineer:
        case Label::RedInfantryThree:
        case Label::RedInfantryFour:
        case Label::RedInfantryFive:
        case Label::RedSentry:
            return cv::Scalar(0, 0, 255);
        default:
            return cv::Scalar(128, 128, 128);
    }
}

vector<Robot> SampleRadar::getRobotInArea(vector<Robot>& robots, Area& Area){
    // cout << "Area = "<< Area.name << ": "<< Area.points << endl;
    vector<Robot> robots_in_area;
    for (const auto& robot : robots) {
        if(isInArea(robot.map_location, Area))
        {
            robots_in_area.push_back(robot);
        }
    }
    return robots_in_area;
}

std::string SampleRadar::getRobotArea(const cv::Point2f map_loc, const std::vector<Area>& Areas) {

    // 遍历所有区域
    for (const auto& area : Areas) {
        // 定义多边形
        const std::vector<cv::Point>& polygon = area.points;

        // 判断点是否在多边形内部
        cv::Point2f point(map_loc.x, map_loc.y);
        bool isInside = cv::pointPolygonTest(polygon, point, false) >= 0;

        if (isInside) {
            return area.name; // 返回区域名称
        }
    }

    return "others"; // 如果不在任何区域
}

bool SampleRadar::isInArea(const cv::Point2f map_loc, const Area& Area)
{
    const std::vector<cv::Point>& polygon = Area.points;
    if (polygon.empty()) {
        std::cerr << "Error: Polygon contour is empty!" << std::endl;
        return false;
    }
    // 判断点是否在多边形内部
    cv::Point2f point(map_loc.x, map_loc.y);
    bool isInside = cv::pointPolygonTest(polygon, point, false) >= 0;
    return isInside;
}


void SampleRadar::drawPolygon(cv::Mat& image, Area region, const cv::Scalar& color) 
{
    // 绘制多边形
    const cv::Point* ppt[1] = { region.points.data() };
    int npt[] = { static_cast<int>(region.points.size()) };
    polylines(image, ppt, npt, 1, true, color, 5, cv::LINE_AA);

}
/**
 * @brief Visualize the result of detecting, locating and tracking on an image.
 * @param frame The input frame including an image, a point cloud and a time
 stamp.
 * @param robots The result of one cycle.
 */
cv::Mat mask_image = cv::imread("../images/20240810-221919.jpg");
// void SampleRadar::visualize(const Frame& frame,
//                             std::vector<Robot>& robots,
//                             int fps, cv::Mat& map) {

//     std::string loaded_filename;
//     if(state == "R")
//     {
//         loaded_filename = "../arrays_test_red.npy";
//     }
//     else if(state == "B")
//     {
//         loaded_filename = "../arrays_test_blue.npy";
//     }    
//     // 加载.npy文件
//     cnpy::NpyArray loaded_arrays = cnpy::npy_load(loaded_filename);
//     std::vector<double> array_data = loaded_arrays.as_vec<double>();
//     // 导入战场每个高度的不同仿射变化矩阵
//     cv::Mat M_ground = cv::Mat(3, 3, CV_64F, &array_data[0]);  // 地面层、公路层
//     cv::Mat M_height_r = cv::Mat(3, 3, CV_64F, &array_data[9]); // R型高地
//     cv::Mat M_height_g = cv::Mat(3, 3, CV_64F, &array_data[18]); // 环形高地
    


//     static const std::unordered_map<int, std::string> robot_names{
//         {Label::BlueHero, "B1"},          {Label::BlueEngineer, "B2"},
//         {Label::BlueInfantryThree, "B3"}, {Label::BlueInfantryFour, "B4"},
//         {Label::BlueInfantryFive, "B5"},  {Label::BlueSentry, "B7"},
//         {Label::RedHero, "R1"},           {Label::RedEngineer, "R2"},
//         {Label::RedInfantryThree, "R3"},  {Label::RedInfantryFour, "R4"},
//         {Label::RedInfantryFive, "R5"},   {Label::RedSentry, "R7"}};
//     const auto font = cv::FONT_HERSHEY_SIMPLEX;
//     constexpr int thickness = 2;
//     constexpr double font_size = 1.0;
//     if (!frame.image().has_value()) {
//         std::cerr << "frame image is empty" << std::endl;
//         return;
//     }




//     cv::Mat image = frame.image().value().clone();
//     cv::Mat map1 = map.clone();

//      // 定义所有区域
//     std::vector<Area> NormalAreas;
//     Area R_THG;
//     R_THG.points = {cv::Point(285, 0), cv::Point(740, 0), cv::Point(740, 110), cv::Point(570, 365), cv::Point(285, 365)};
//     // 环形高地
//     R_THG.name = "R_THG";
//     NormalAreas.push_back(R_THG);

//     // 梯形高地
//     Area R_CH;
//     R_CH.points = {cv::Point(1185, 143), cv::Point(884, 573), cv::Point(884, 817), cv::Point(1036, 1036), cv::Point(1153, 957), cv::Point(1036, 772), cv::Point(1036, 618), cv::Point(1310, 225)};
//     R_CH.name = "R_CH";
//     NormalAreas.push_back(R_CH);

//     // 飞坡
//     Area R_JH;
//     R_JH.points = {cv::Point(670, 1390), cv::Point(670, 1500), cv::Point(1430, 1500), cv::Point(1430, 1390)};
//     R_JH.name = "R_JH";
//     NormalAreas.push_back(R_JH);

//     Area B_THG;
//     B_THG.points = {cv::Point(2241, 1138), cv::Point(2062, 1388), cv::Point(2062, 1500), cv::Point(2500, 1500), cv::Point(2500, 1138)};
//     B_THG.name = "B_THG";
//     NormalAreas.push_back(B_THG);

//     Area B_CH;
//     B_CH.points = {cv::Point(1647, 547), cv::Point(1770, 710), cv::Point(1770, 881), cv::Point(1488, 1275), cv::Point(1615, 1356), cv::Point(1912, 937), cv::Point(1912, 680), cv::Point(1750, 470)};
//     B_CH.name = "B_CH";
//     NormalAreas.push_back(B_CH);

//     Area B_JH;
//     B_JH.points = {cv::Point(1370, 0), cv::Point(1370, 110), cv::Point(2127, 110), cv::Point(2127, 0)};
//     B_JH.name = "B_JH";
//     NormalAreas.push_back(B_JH);

//     for (auto& area : NormalAreas) {
//         drawPolygon(map1, area, cv::Scalar(0, 225, 0));
//     }

//     // 定义不同机器人在不同区域的分值
//     std::map<std::string, std::map<std::string, int>> robotAreaScores = {
//         {"B1", {{"R_THG", 10}, {"R_CH", 15}, {"R_JH", 20}, {"B_THG", 25}, {"B_CH", 30}, {"B_JH", 35}}},
//         {"B2", {{"R_THG", 12}, {"R_CH", 17}, {"R_JH", 22}, {"B_THG", 27}, {"B_CH", 32}, {"B_JH", 37}}},
//         {"B3", {{"R_THG", 14}, {"R_CH", 19}, {"R_JH", 24}, {"B_THG", 29}, {"B_CH", 34}, {"B_JH", 39}}},
//         {"B4", {{"R_THG", 16}, {"R_CH", 21}, {"R_JH", 26}, {"B_THG", 31}, {"B_CH", 36}, {"B_JH", 41}}},
//         {"B5", {{"R_THG", 18}, {"R_CH", 23}, {"R_JH", 28}, {"B_THG", 33}, {"B_CH", 38}, {"B_JH", 43}}},
//         {"B7", {{"R_THG", 20}, {"R_CH", 25}, {"R_JH", 30}, {"B_THG", 35}, {"B_CH", 40}, {"B_JH", 45}}},
//         {"R1", {{"R_THG", 25}, {"R_CH", 30}, {"R_JH", 35}, {"B_THG", 10}, {"B_CH", 15}, {"B_JH", 20}}},
//         {"R2", {{"R_THG", 27}, {"R_CH", 32}, {"R_JH", 37}, {"B_THG", 12}, {"B_CH", 17}, {"B_JH", 22}}},
//         {"R3", {{"R_THG", 29}, {"R_CH", 34}, {"R_JH", 39}, {"B_THG", 14}, {"B_CH", 19}, {"B_JH", 24}}},
//         {"R4", {{"R_THG", 31}, {"R_CH", 36}, {"R_JH", 41}, {"B_THG", 16}, {"B_CH", 21}, {"B_JH", 26}}},
//         {"R5", {{"R_THG", 33}, {"R_CH", 38}, {"R_JH", 43}, {"B_THG", 18}, {"B_CH", 23}, {"B_JH", 28}}},
//         {"R7", {{"R_THG", 35}, {"R_CH", 40}, {"R_JH", 45}, {"B_THG", 20}, {"B_CH", 25}, {"B_JH", 30}}}
//     };

//     for (auto& robot : robots) {
//         auto color = cvColor(robot);
       
//         if (robot.rect().has_value()) {
            
//             auto rect = robot.rect().value();

//             robot.map_location.x = rect.x + rect.width / 2;
//             robot.map_location.y = rect.y + rect.height * 0.833;
//             cv::circle(image, cv::Point(robot.map_location.x, robot.map_location.y), 10, cv::Scalar(0, 0, 255), -1);
//             cv::Mat pointMat(1, 1, CV_32FC2); // 创建一个包含单个点的 2 通道矩阵
//             pointMat.at<cv::Vec2f>(0, 0) = cv::Vec2f(robot.map_location.x, robot.map_location.y); // 将点赋值给矩阵
//             // 创建一个 Mat 来存储变换后的点
//             cv::Mat pointMatTransformed;
//             // 执行透视变换
//             cv::perspectiveTransform(pointMat, pointMatTransformed, M_ground);
//             cv::Vec2f transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
//             double x_c = transformedPoint[0];
//             double y_c = transformedPoint[1];
//             cv::Vec3b mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
//             // cout <<" robot.map_location.x = " << robot.map_location.x << " robot.map_location.y = " << robot.map_location.y << endl;
//             // cout << "frame.image()->cols = " << frame.image()->cols << " frame.image()->rows = " << frame.image()->rows << endl;
//         //     if (robot.map_location.x > 0 && robot.map_location.y > 0 &&
//         // frame.image().has_value() && // 检查是否包含有效的 cv::Mat 对象
//         // robot.map_location.y < frame.image()->rows && // 使用 -> 访问 cv::Mat 的成员
//         // robot.map_location.x < frame.image()->cols) 
//         //     {
//         //         if(mask_color[0] == 0 && mask_color[1] == 0 && mask_color[2] == 0)
//         //         {

//         //         }
//         //         else
//         //         {
//         //             try {
//         //             cv::perspectiveTransform(pointMat, pointMatTransformed, M_height_r);
//         //                transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
//         //             //cout << transformedPoint[0] << " " << transformedPoint[1] << endl;
//         //             x_c = transformedPoint[0];
//         //             y_c = transformedPoint[1];

//         //             mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
//         //             if(mask_color[1] > mask_color[2] && mask_color[1] > mask_color[0])
//         //             {
                        
//         //             }
//         //             else
//         //             {
//         //                 cv::perspectiveTransform(pointMat, pointMatTransformed, M_height_g);
//         //                 transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
//         //                 x_c = transformedPoint[0];
//         //                 y_c = transformedPoint[1];
//         //                 mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
//         //                 if(mask_color[0] > mask_color[2] && mask_color[0] > mask_color[1])
//         //                 {


//         //                 }
//         //             } 
//         //             }
//         //             catch (const cv::Exception& e) {
//         //                     std::cerr << "Error: " << e.what() << std::endl;
//         //                 }
 
                        
//         //         }
//         //     }
            
            
//             robot.map_location = cv::Point2f(transformedPoint[0], transformedPoint[1]);

//             double last_x = robot.map_location.x;
//             double last_y = robot.map_location.y;
//             //根据 debug.state 更新 map_point 的坐标
//             if (state == "R") 
//             {
//                 robot.map_location.x = 2800 - last_y;
//                 robot.map_location.y = last_x;
//             } else if (state == "B") 
//             {
//                 robot.map_location.x = last_y;
//                 robot.map_location.y = 1500 - last_x;
//             }

           
//             if (robot.location().has_value()) {
//                 auto location = robot.location().value();
//                 float x = map1.rows / 2 - location.y * 100;
//                 float y = map1.cols - location.x * 100;
//                 //cout << "robot.map_location.x = " << robot.location().value().x << " robot.map_location.y = " << robot.location().value().y << endl;
//                 //cout << "x = " << x << " y = " << y << endl;
//                 cv::circle(map1, cv::Point(x, y), 
//                 10, color, -1);
//             cv::putText(map1, "(" + std::to_string(robot.location().value().x) + "," + std::to_string(int(robot.location().value().y)) + ")",
//             cv::Point(int(robot.map_location.x) - 100, int(robot.map_location.y) + 60),
//             cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);
//             }

//            if (robot.label().has_value()) {
//                 cv::putText(map1, robot_names.at(robot.label().value()).c_str(),
//                 cv::Point(robot.map_location.x - 5, robot.map_location.y + 5),
//                 cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(255, 255, 255), 5);
//             } else {
//                 //std::cerr << "robot.label() does not contain a valid value." << std::endl;
//             }



//             std::string areaName = getRobotArea(robot, NormalAreas);
//             if (robot.label().has_value()) 
//             { // 检查 robot.label() 是否包含值
//                 std::string robot_name = robot_names.at(robot.label().value()).c_str();
//                 //std::cout << robot_name << " is in " << areaName << std::endl;
//             } 
//             cv::putText(map1, areaName,
//             cv::Point(int(robot.map_location.x) - 100, int(robot.map_location.y) + 120),
//             cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);

//             cv::rectangle(image, rect, color, thickness);
            

//             //label and confidence
//             int base_line;
//             auto text = cv::format(
//                 "%s %.2f",
//                 robot.label().has_value()
//                     ? robot_names.at(robot.label().value()).c_str()
//                     : "None",
//                 robot.confidence().has_value() ? robot.confidence().value()
//                                                : 0.0f);
//             // if (robot.label().has_value() ) {
//             //  cout << "robot_names: " << robot_names.at(robot.label().value()).c_str();
//             // if(robot.confidence().has_value())
//             // {
//             //     cout << " confidence: " << robot.confidence().value() << endl;
//             // }
//             // else
//             // {
//             //     cout << " confidence: " << 0.0f << endl;
//             // }
        
//             // } else {
//             //     cout << "Error: robot label or confidence is not set." << endl;
//             // }robot_names:
//             auto label_size =
//                 cv::getTextSize(text, font, font_size, thickness, &base_line);
//             cv::rectangle(
//                 image,
//                 cv::Rect(rect.x, rect.y - label_size.height - base_line,
//                          label_size.width, label_size.height),
//                 color, -1);
//             cv::putText(image, text, cv::Point(rect.x, rect.y - base_line),
//                         font, font_size, cv::Scalar(255, 255, 255), thickness,
//                         cv::LINE_AA);

//             // location
//             text = robot.location().has_value()
//                        ? cv::format("%.1fm,%.1fm,%.1fm",
//                                     robot.location().value().x,
//                                     robot.location().value().y,
//                                     robot.location().value().z)
//                        : "None";
//             label_size =
//                 cv::getTextSize(text, font, font_size, thickness, &base_line);
//             cv::rectangle(image,
//                           cv::Rect(rect.x, rect.y + rect.height + base_line,
//                                    label_size.width, label_size.height),
//                           color, -1);
//             cv::putText(image, text,
//                         cv::Point(rect.x, rect.y + rect.height +
//                                               label_size.height + base_line),
//                         font, font_size, cv::Scalar(255, 255, 255), thickness,
//                         cv::LINE_AA);

//             // track state
//             text = robot.track_state().has_value()
//                        ? robot.track_state().value() == TrackState::Confirmed
//                              ? "Confirmed"
//                          : robot.track_state().value() == TrackState::Tentative
//                              ? "Tentative"
//                              : "Deleted"
//                        : "Not tracked";
//             label_size =
//                 cv::getTextSize(text, font, font_size, thickness, &base_line);
//             cv::rectangle(image,
//                           cv::Rect(rect.x,
//                                    rect.y + rect.height + label_size.height +
//                                        base_line * 2,
//                                    label_size.width, label_size.height),
//                           color, -1);
//             cv::putText(
//                 image, text,
//                 cv::Point(rect.x, rect.y + rect.height + label_size.height * 2 +
//                                       base_line * 2),
//                 font, font_size, cv::Scalar(255, 255, 255), thickness,
//                 cv::LINE_AA);
            

             
//         }

//     }
//     cv::putText(image, "FPS: " + std::to_string(static_cast<int>(fps)), cv::Point(100, 200), cv::FONT_HERSHEY_SIMPLEX, 3, cv::Scalar(0, 255, 0), 4);
//     cv::namedWindow("image", cv::WINDOW_NORMAL);
//     cv::resizeWindow("image", 1200, 800);
//     cv::imshow("image", image);
//     cv::Mat map_show;
//     cv::resize(map1, map_show, cv::Size(600, 320));
//     cv::imshow("map", map_show);
//     auto key = cv::waitKey(1);
//     // if (key == 'q') {
//     //     std::terminate();
//     // }
// }

void SampleRadar::visualize(const Frame& frame,
                            std::vector<Robot>& robots,
                            int fps, cv::Mat& map) {

    // std::string loaded_filename;
    // if(state == "R")
    // {
    //     loaded_filename = "/home/lzc/tromac_detect/arrays_test_red.npy";
    // }
    // else if(state == "B")
    // {
    //     loaded_filename = "/home/lzc/tromac_detect/arrays_test_blue.npy";
    // }    
    // // 加载.npy文件
    // cnpy::NpyArray loaded_arrays = cnpy::npy_load(loaded_filename);
    // std::vector<double> array_data = loaded_arrays.as_vec<double>();
    // //     // 导入战场每个高度的不同仿射变化矩阵
    // cv::Mat M_ground = cv::Mat(3, 3, CV_64F, &array_data[0]);  // 地面层、公路层
    // cv::Mat M_height_r = cv::Mat(3, 3, CV_64F, &array_data[9]); // R型高地
    // cv::Mat M_height_g = cv::Mat(3, 3, CV_64F, &array_data[18]); // 环形高地
    


    static const std::unordered_map<int, std::string> robot_names{
        {Label::BlueHero, "B1"},          {Label::BlueEngineer, "B2"},
        {Label::BlueInfantryThree, "B3"}, {Label::BlueInfantryFour, "B4"},
        {Label::BlueInfantryFive, "B5"},  {Label::BlueSentry, "B7"},
        {Label::RedHero, "R1"},           {Label::RedEngineer, "R2"},
        {Label::RedInfantryThree, "R3"},  {Label::RedInfantryFour, "R4"},
        {Label::RedInfantryFive, "R5"},   {Label::RedSentry, "R7"}};
    const auto font = cv::FONT_HERSHEY_SIMPLEX;
    constexpr int thickness = 2;
    constexpr double font_size = 1.0;

    if (!frame.image().has_value()) {
        std::cerr << "frame image is empty" << std::endl;
        return;
    }
    cv::Mat image = frame.image().value().clone();
    cv::Mat map1 = map.clone();

       cv::Mat map2;
    cv::rotate(map1, map2, cv::ROTATE_90_CLOCKWISE);
    cv::circle(map2, cv::Point(50, 100),
            10, cv::Scalar(0, 0, 255), -1);
    cv::circle(map2, cv::Point(950, 100),
            10, cv::Scalar(0, 0, 255), -1);
    cv::circle(map2, cv::Point(50, 1450),
            10, cv::Scalar(255, 0, 0), -1);
    cv::circle(map2, cv::Point(950, 1450),
            10, cv::Scalar(255, 0, 0), -1);
    
/*jjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjjj*/
    // for (auto& area : NormalAreas) {
    //     drawPolygon(map1, area, cv::Scalar(0, 225, 0));
    // }
    // for (auto& area : SentryAreas) {
    //     drawPolygon(map1, area, cv::Scalar(225, 225, 0));
    // }
    


    // 定义不同机器人在不同区域的分值
    // std::map<std::string, std::map<std::string, int>> robotAreaScores = {
    //     {"B1", {{"R_THG", 10}, {"R_CH", 15}, {"R_JH", 20}, {"B_THG", 25}, {"B_CH", 30}, {"B_JH", 35}}},
    //     {"B2", {{"R_THG", 12}, {"R_CH", 17}, {"R_JH", 22}, {"B_THG", 27}, {"B_CH", 32}, {"B_JH", 37}}},
    //     {"B3", {{"R_THG", 14}, {"R_CH", 19}, {"R_JH", 24}, {"B_THG", 29}, {"B_CH", 34}, {"B_JH", 39}}},
    //     {"B4", {{"R_THG", 16}, {"R_CH", 21}, {"R_JH", 26}, {"B_THG", 31}, {"B_CH", 36}, {"B_JH", 41}}},
    //     {"B5", {{"R_THG", 18}, {"R_CH", 23}, {"R_JH", 28}, {"B_THG", 33}, {"B_CH", 38}, {"B_JH", 43}}},
    //     {"B7", {{"R_THG", 20}, {"R_CH", 25}, {"R_JH", 30}, {"B_THG", 35}, {"B_CH", 40}, {"B_JH", 45}}},
    //     {"R1", {{"R_THG", 25}, {"R_CH", 30}, {"R_JH", 35}, {"B_THG", 10}, {"B_CH", 15}, {"B_JH", 20}}},
    //     {"R2", {{"R_THG", 27}, {"R_CH", 32}, {"R_JH", 37}, {"B_THG", 12}, {"B_CH", 17}, {"B_JH", 22}}},
    //     {"R3", {{"R_THG", 29}, {"R_CH", 34}, {"R_JH", 39}, {"B_THG", 14}, {"B_CH", 19}, {"B_JH", 24}}},
    //     {"R4", {{"R_THG", 31}, {"R_CH", 36}, {"R_JH", 41}, {"B_THG", 16}, {"B_CH", 21}, {"B_JH", 26}}},
    //     {"R5", {{"R_THG", 33}, {"R_CH", 38}, {"R_JH", 43}, {"B_THG", 18}, {"B_CH", 23}, {"B_JH", 28}}},
    //     {"R7", {{"R_THG", 35}, {"R_CH", 40}, {"R_JH", 45}, {"B_THG", 20}, {"B_CH", 25}, {"B_JH", 30}}}
    // };

    for (auto& robot : robots) {
        auto color = cvColor(robot);
       
        if (robot.rect().has_value()) {
            
            auto rect = robot.rect().value();

            robot.map_location.x = rect.x + rect.width / 2;
            robot.map_location.y = rect.y + rect.height * 0.833;
            cv::circle(image, cv::Point(robot.map_location.x, robot.map_location.y), 10, cv::Scalar(0, 0, 255), -1);
            // cv::Mat pointMat(1, 1, CV_32FC2); // 创建一个包含单个点的 2 通道矩阵
            // pointMat.at<cv::Vec2f>(0, 0) = cv::Vec2f(robot.map_location.x, robot.map_location.y); // 将点赋值给矩阵
            // // 创建一个 Mat 来存储变换后的点
            // cv::Mat pointMatTransformed;
            // // 执行透视变换
            // cv::perspectiveTransform(pointMat, pointMatTransformed, M_ground);
            // cv::Vec2f transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
            // double x_c = transformedPoint[0];
            // double y_c = transformedPoint[1];
            // cv::Vec3b mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
            // // cout <<" robot.map_location.x = " << robot.map_location.x << " robot.map_location.y = " << robot.map_location.y << endl;
            // // cout << "frame.image()->cols = " << frame.image()->cols << " frame.image()->rows = " << frame.image()->rows << endl;
            // if (robot.map_location.x > 0 && robot.map_location.y > 0 &&
            // frame.image().has_value() && // 检查是否包含有效的 cv::Mat 对象
            // robot.map_location.y < frame.image()->rows && // 使用 -> 访问 cv::Mat 的成员
            // robot.map_location.x < frame.image()->cols) 
            // {
            //     if(mask_color[0] == 0 && mask_color[1] == 0 && mask_color[2] == 0)
            //     {

            //     }
            //     else
            //     {
            //         try {
            //         cv::perspectiveTransform(pointMat, pointMatTransformed, M_height_r);
            //            transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
            //         //cout << transformedPoint[0] << " " << transformedPoint[1] << endl;
            //         x_c = transformedPoint[0];
            //         y_c = transformedPoint[1];

            //         mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
            //         if(mask_color[1] > mask_color[2] && mask_color[1] > mask_color[0])
            //         {
                        
            //         }
            //         else
            //         {
            //             cv::perspectiveTransform(pointMat, pointMatTransformed, M_height_g);
            //             transformedPoint = pointMatTransformed.at<cv::Vec2f>(0, 0);
            //             x_c = transformedPoint[0];
            //             y_c = transformedPoint[1];
            //             mask_color = mask_image.at<cv::Vec3b>(y_c, x_c);
            //             if(mask_color[0] > mask_color[2] && mask_color[0] > mask_color[1])
            //             {


            //             }
            //         } 
            //         }
            //         catch (const cv::Exception& e) {
            //                 std::cerr << "Error: " << e.what() << std::endl;
            //             }
 
                        
            //     }
            // }
            // robot.map_location = cv::Point2f(transformedPoint[0], transformedPoint[1]);

        //     double last_x = robot.map_location.x;
        //     double last_y = robot.map_location.y;
        //     //根据 debug.state 更新 map_point 的坐标
        //     if (state == "R") 
        //     {
        //         robot.map_location.x = last_y;
        //         robot.map_location.y = last_x;
        //         cv::circle(map1, cv::Point(2800 - robot.map_location.x, robot.map_location.y),
        //         20, color, -1);
        //     } else if (state == "B") 
        //     {
        //         robot.map_location.x = last_y;
        //         robot.map_location.y = last_x;
        //         cv::circle(map1, cv::Point(robot.map_location.x, 1500 - robot.map_location.y),
        //         20, color, -1);
        //     }

        //     double x_map , y_map;
        //     if (state == "R") 
        //     {
        //         x_map = 2800 - robot.map_location.x;
        //         y_map = robot.map_location.y;
        //     } else if (state == "B") 
        //     {
        //         x_map = robot.map_location.x;
        //         y_map = 1500 - robot.map_location.y;
        //     }

        //     cv::circle(map1, cv::Point(x_map, y_map),
        //     20, color, -1);
        //    if (robot.label().has_value()) {
        //         cv::putText(map1, robot_names.at(robot.label().value()).c_str(),
        //         cv::Point(x_map - 5, y_map + 5),
        //         cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(255, 255, 255), 5);
        //     } else {
        //         //std::cerr << "robot.label() does not contain a valid value." << std::endl;
        //     }

        //     //预警
        //     cv::putText(map1, "(" + std::to_string(int(robot.map_location.x)) + "," + std::to_string(int(robot.map_location.y)) + ")",
        //     cv::Point(int(x_map) - 100, int(y_map) + 60),
        //     cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);
        //     std::string areaName = getRobotArea(cv::Point2f(x_map, y_map), NormalAreas);
        //     if (robot.label().has_value()) 
        //     { // 检查 robot.label() 是否包含值
        //         std::string robot_name = robot_names.at(robot.label().value()).c_str();
        //     } 
        //     cv::putText(map1, areaName,
        //     cv::Point(int(x_map) - 100, int(y_map) + 120)
        //     cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);
        double last_x = robot.location().has_value() ? robot.location().value().x*100  : 0;
        double last_y = robot.location().has_value() ? robot.location().value().y*100 : 0;
        // cout << "last_x: " << last_x << " last_y: " << last_y << endl;
        //根据 debug.state 更新 map_point 的坐标
        if (state == "R") 
        {
            robot.map_location.y = 1350 - last_x/470.0*1350;
            robot.map_location.x = 900 - last_y/495.0*900;
            cv::circle(map2, cv::Point(robot.map_location.x, robot.map_location.y),
            20, color, -1);
        } else if (state == "B") 
        {                
            robot.map_location.y = 1350 - last_x/470.0*1350;
            robot.map_location.x = 900 - last_y/495.0*900;
            cv::circle(map2, cv::Point(robot.map_location.x, robot.map_location.y),
            20, color, -1);
        }
 
        double x_map , y_map;
        if (state == "R") 
        {
            x_map = robot.map_location.x;
            y_map = robot.map_location.y;
        } else if (state == "B") 
        {
            x_map = robot.map_location.x;
            y_map = robot.map_location.y;
        }

        cv::circle(map2, cv::Point(x_map, y_map),
        20, color, -1);
        if (robot.label().has_value()) {
            cv::putText(map2, robot_names.at(robot.label().value()).c_str(),
            cv::Point(x_map - 5, y_map + 5),
            cv::FONT_HERSHEY_SIMPLEX, 2.5, cv::Scalar(255, 255, 255), 5);
        } else {
            //std::cerr << "robot.label() does not contain a valid value." << std::endl;
        }

        //预警
        cv::putText(map2, "(" + std::to_string(int(last_x)) + "," + std::to_string(int(last_y)) + ")",
        cv::Point(int(x_map) - 100, int(y_map) + 60),
        cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);
        std::string areaName = getRobotArea(cv::Point2f(x_map, y_map), NormalAreas);
        if (robot.label().has_value()) 
        { // 检查 robot.label() 是否包含值
            std::string robot_name = robot_names.at(robot.label().value()).c_str();
        } 
        cv::putText(map2, areaName,
        cv::Point(int(x_map) - 100, int(y_map) + 120),
        cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(255, 255, 255), 4);    
        cv::rectangle(image, rect, color, thickness);
            

            //label and confidence
            int base_line;
            auto text = cv::format(
                "%s %.2f",
                robot.label().has_value()
                    ? robot_names.at(robot.label().value()).c_str()
                    : "None",
                robot.confidence().has_value() ? robot.confidence().value()
                                               : 0.0f);
            // if (robot.label().has_value() ) {
            //  cout << "robot_names: " << robot_names.at(robot.label().value()).c_str();
            // if(robot.confidence().has_value())
            // {
            //     cout << " confidence: " << robot.confidence().value() << endl;
            // }
            // else
            // {
            //     cout << " confidence: " << 0.0f << endl;
            // }
        
            // } else {
            //     cout << "Error: robot label or confidence is not set." << endl;
            // }robot_names:
            auto label_size =
                cv::getTextSize(text, font, font_size, thickness, &base_line);
            cv::rectangle(
                image,
                cv::Rect(rect.x, rect.y - label_size.height - base_line,
                         label_size.width, label_size.height),
                color, -1);
            cv::putText(image, text, cv::Point(rect.x, rect.y - base_line),
                        font, font_size, cv::Scalar(255, 255, 255), thickness,
                        cv::LINE_AA);
            if (robot.location().has_value()) {
                    cv::Point3f loc = robot.location().value();  // 获取左值引用
            } else {
                    cv::Point3f loc = cv::Point3f(0.0f, 0.0f, 0.0f);
                    loc.x = robot.map_location.x;
                    loc.y = robot.map_location.y;
                    loc.z = 0.0f;
                    robot.setLocation(loc * 10e2);
                    // cout << "loc: " << loc.x << " " << loc.y << " " << loc.z << endl;
            }
            // if (robot.location().has_value()) {
            //     cout << "loction: " << robot.location().value().x << " " << robot.location().value().y << " " << robot.location().value().z << endl;
            // }
            // location
            text = robot.location().has_value()
                       ? cv::format("%.1fm,%.1fm,%.1fm",
                                    robot.location().value().x,
                                    robot.location().value().y,
                                    robot.location().value().z)
                       : "None";
            label_size =
                cv::getTextSize(text, font, font_size, thickness, &base_line);
            cv::rectangle(image,
                          cv::Rect(rect.x, rect.y + rect.height + base_line,
                                   label_size.width, label_size.height),
                          color, -1);
            cv::putText(image, text,
                        cv::Point(rect.x, rect.y + rect.height +
                                              label_size.height + base_line),
                        font, font_size, cv::Scalar(255, 255, 255), thickness,
                        cv::LINE_AA);

            // track state
            text = robot.track_state().has_value()
                       ? robot.track_state().value() == TrackState::Confirmed
                             ? "Confirmed"
                         : robot.track_state().value() == TrackState::Tentative
                             ? "Tentative"
                             : "Deleted"
                       : "Not tracked";
            label_size =
                cv::getTextSize(text, font, font_size, thickness, &base_line);
            cv::rectangle(image,
                          cv::Rect(rect.x,
                                   rect.y + rect.height + label_size.height +
                                       base_line * 2,
                                   label_size.width, label_size.height),
                          color, -1);
            cv::putText(
                image, text,
                cv::Point(rect.x, rect.y + rect.height + label_size.height * 2 +
                                      base_line * 2),
                font, font_size, cv::Scalar(255, 255, 255), thickness,
                cv::LINE_AA);     
        }

    }
    cv::putText(image, "FPS: " + std::to_string(static_cast<int>(fps)), cv::Point(100, 200), cv::FONT_HERSHEY_SIMPLEX, 3, cv::Scalar(0, 255, 0), 4);
    cv::namedWindow("image", cv::WINDOW_NORMAL);
    cv::Mat image_show;
    cv::resize(image, image_show, cv::Size(1024, 683));
    cv::resizeWindow("image", 1280, 768);
#ifdef RECORD_VIDEO
    wri_1.write(image_show);     
    cout << "wri_1.write" << endl;   
#endif
    cv::imshow("image", image);
    cv::Mat map_show;
    cv::resize(map2, map_show, cv::Size(400, 600));

    cv::imshow("map", map_show);
    auto key = cv::waitKey(1);
    // if (key == 'q') {
    //     std::terminate();
    // }
}
bool SampleRadar::loadParam(std::string path, std::string param_name)
{
    try
    {
        YAML::Node config = YAML::LoadFile(path);
        //initialize the params of autoaim
        exposure = config[param_name]["exposure"].as<int>();
        state = config[param_name]["state"].as<string>();
        bullet_speed = config[param_name]["bullet_speed"].as<double>();
        car_height = config[param_name]["car_height"].as<double>();
        imu_pitch = config[param_name]["imu_pitch"].as<double>();       
    }
    catch(const YAML::Exception& e)
    {
        std::cerr << "Error occurred while reading autoaim file: " << e.what() << std::endl;
        return false;
    }

    return true;
}
