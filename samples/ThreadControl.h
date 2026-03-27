#pragma once
#include <string>
#include <opencv2/opencv.hpp>
#include <iostream>
#include <chrono>
#include <thread>
#include <atomic>
#include <filesystem>
#include <sstream>
#include <mutex>
#include <vector>

#include <Eigen/Dense>
#include "myserial/myserial.h"
using namespace std;
#include <boost/asio.hpp>
#include <boost/array.hpp>
// #include "sample_radar.h"

typedef struct
{
    uint16_t hero_position_x = 0; 
    uint16_t hero_position_y = 0; 
    uint16_t engineer_position_x = 0; 
    uint16_t engineer_position_y = 0; 
    uint16_t infantry_3_position_x = 0; 
    uint16_t infantry_3_position_y = 0; 
    uint16_t infantry_4_position_x = 0; 
    uint16_t infantry_4_position_y = 0; 
    uint16_t infantry_5_position_x = 0; 
    uint16_t infantry_5_position_y = 0; 
    uint16_t sentry_position_x = 0;  
    uint16_t sentry_position_y = 0; 
}MapRobotPosition;

typedef struct {
    uint16_t red_1_robot_HP = 0;
    uint16_t red_2_robot_HP = 0;
    uint16_t red_3_robot_HP = 0; 
    uint16_t red_4_robot_HP = 0;
    uint16_t reserved = 0;
    uint16_t red_7_robot_HP = 0;
    uint16_t red_outpost_HP = 0;
    uint16_t red_base_HP = 0;
    uint16_t blue_1_robot_HP = 0;
    uint16_t blue_2_robot_HP = 0;
    uint16_t blue_3_robot_HP = 0;
    uint16_t blue_4_robot_HP = 0;
    uint16_t reserved2 = 0;
    uint16_t blue_7_robot_HP = 0;
    uint16_t blue_outpost_HP = 0;
    uint16_t blue_base_HP = 0;
} RobotHP;

typedef struct
{
    uint8_t figure_name[3];
    uint32_t operate_tpye:3;
    uint32_t figure_tpye:3;
    uint32_t layer:4;
    uint32_t color:4;
    uint32_t details_a:9;
    uint32_t details_b:9;
    uint32_t width:10;
    uint32_t start_x:11;
    uint32_t start_y:11;
    uint32_t details_c:10;
    uint32_t details_d:11;
    uint32_t details_e:11;
} InteractionFigureT;

typedef struct {
    float angle;      // 敌方相对角度（度）
    float distance;   // 敌方距离（米）
    bool has_enemy;   // 是否有敌方单位
    uint8_t warning = 0;
} SendSentry;


template <typename T>
class Factory
{
private:
public:
    std::deque<T> buffer;
    int buffer_size;
    mutex lock;


    /**
     * @brief 工厂类初始化
     * @param size 队列长度
    **/
    Factory(int size)
    {
        buffer_size = size;
    };
    bool produce(T &product);
    bool consume(T &product);
};

template <typename T>
bool Factory<T>::produce(T &product)
{

    lock.lock();
    if (buffer.size() < buffer_size)
        buffer.push_back(product);
    else
    {
        buffer.pop_front();
        buffer.push_back(product);
    }
    lock.unlock();

    return true;
}

template <typename T>
bool Factory<T>::consume(T &product)
{
    while (1)
    {
        lock.lock();
        if (!buffer.empty())
            break;
        lock.unlock();
        usleep(1e3);
    }
    product = buffer.front();
    buffer.pop_front();
    lock.unlock();

    return true;
}


