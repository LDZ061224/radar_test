#include "livox.h"

#include <cstdio>
#include <cstring>
#include <memory>
#include <opencv2/opencv.hpp>
#include <thread>

#include "glog/logging.h"
// #include "livox_def.h"
// #include "livox_lidar_api.h"

LdsLidar *g_lidars = nullptr;

LdsLidar::LdsLidar(const std::string &configPath) : LdsLidar() {
    cv::FileStorage fs(configPath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        LOG(FATAL) << "Failed to open " << configPath << ".";
    }

    fs["broadcast_code"] >> broadcast_code;
    fs["point_num"] >> point_num;
}

LdsLidar::LdsLidar() {
    // 设置自动连接模式
    auto_connect_mode_ = true;
    // 初始化白名单计数器
    whitelist_count_ = 0;
    // 设置初始化标志
    is_initialized_ = false;
    // 初始化激光雷达计数器为0，表示当前没有连接任何激光雷达
    lidar_count_ = 0;
    // 用数组存储激光雷达的广播代码白名单
    memset(broadcast_code_whitelist_, 0, sizeof(broadcast_code_whitelist_));
    // 存储激光雷达的连接信息
    memset(lidars_, 0, sizeof(lidars_));
    // 初始化激光雷达连接句柄和连接状态
    for (uint32_t i = 0; i < kMaxLidarCount; i++) {
        lidars_[i].handle = kMaxLidarCount;
        lidars_[i].connect_state = kConnectStateOff;
    }
    cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
}

LdsLidar::~LdsLidar() { DeInitLdsLidar(); }

void LdsLidar::connect() {
    if (is_initialized_) {
        if (!is_connected) {
            LOG(ERROR) << "Failed to connect to lidar";
        }
    } else {
        std::vector<std::string> broadcast_code_strs = {broadcast_code};
        InitLdsLidar(broadcast_code_strs, point_num);
    }
}

int LdsLidar::InitLdsLidar(std::vector<std::string> &broadcast_code_strs, int max_size) {
    if (is_initialized_) {
        LOG(ERROR) << "LiDAR data source is already inited!";
        return -1;
    }
    if (!Init()) {
        Uninit();
        LOG(ERROR) << "Livox-SDK init fail!";
        return -1;
    }
    max_cloud_size = max_size;
    cloud->points.resize(max_cloud_size, pcl::PointXYZ(0, 0, 0));
    LivoxSdkVersion _sdkversion;
    GetLivoxSdkVersion(&_sdkversion);
    LOG(INFO) << cv::format("Livox SDK version %d.%d.%d", _sdkversion.major, _sdkversion.minor, _sdkversion.patch);
    SetBroadcastCallback(LdsLidar::OnDeviceBroadcast);
    SetDeviceStateUpdateCallback(LdsLidar::OnDeviceChange);
    /** Add commandline input broadcast code */
    for (const auto &input_str : broadcast_code_strs) {
        LdsLidar::AddBroadcastCodeToWhitelist(input_str.c_str());
    }
    if (whitelist_count_) {
        LdsLidar::DisableAutoConnectMode();
    } else {
        LdsLidar::EnableAutoConnectMode();
        LOG(WARNING) << "No broadcast code was added to whitelist, swith to automatic connection mode.";
    }
    /** Start livox sdk to receive lidar data */
    if (!Start()) {
        Uninit();
        LOG(ERROR) << "Livox-SDK init fail!";
        return -1;
    }
    /** Add here, only for callback use */
    if (g_lidars == nullptr) {
        g_lidars = this;
    }
    is_initialized_ = true;
    LOG(INFO) << "Connecting to lidar...";
    for (int i = 0; i < 20; ++i) {
        if (is_connected) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return 0;
}

int LdsLidar::DeInitLdsLidar(void) {
    if (!is_initialized_) {
        LOG(ERROR) << "LiDAR data source is not exit.";
        return -1;
    }
    Uninit();
    is_initialized_ = false;
    LOG(INFO) << "Livox SDK Deinit completely.";
    return 0;
}

static inline bool isNoise(uint8_t tag) { return (tag & 0b0001) && (tag & 0b0100); }

/** Static function in LdsLidar for callback or event process ------------------------------------*/
/** Receiving point cloud data from Livox LiDAR. */
void LdsLidar::GetLidarDataCb(uint8_t handle, LivoxEthPacket *data, uint32_t data_num, void *client_data) {
    using namespace std;
    static int num = 0;
    LdsLidar *lidar_this = static_cast<LdsLidar *>(client_data);
    LivoxEthPacket *eth_packet = data;
    if (!data || !data_num || (handle >= kMaxLidarCount)) {
        return;
    }
    if (eth_packet) {
        lidar_this->data_recveive_count_[handle]++;
        lidar_this->cloud_mu.lock();
        /** Parsing the timestamp and the point cloud data. */
        uint64_t cur_timestamp = *((uint64_t *)(data->timestamp));
        if (data->data_type == kCartesian) {
            LivoxRawPoint *p_point_data = (LivoxRawPoint *)data->data;
        } else if (data->data_type == kSpherical) {
            LivoxSpherPoint *p_point_data = (LivoxSpherPoint *)data->data;
        } else if (data->data_type == kExtendCartesian) {
            LivoxExtendRawPoint *p_point_data = (LivoxExtendRawPoint *)data->data;
        } else if (data->data_type == kExtendSpherical) {
            LivoxExtendSpherPoint *p_point_data = (LivoxExtendSpherPoint *)data->data;
        } else if (data->data_type == kDualExtendCartesian) {
            for (size_t i = 0; i < data_num; i++) {
                LivoxDualExtendRawPoint *p_point_data = (LivoxDualExtendRawPoint *)data->data + i;

                if (p_point_data->x1 != 0 && p_point_data->y1 != 0 && p_point_data->z1 != 0 && !isNoise(p_point_data->tag1)) {
                    lidar_this->cloud->points[num] = pcl::PointXYZ(p_point_data->x1, p_point_data->y1, p_point_data->z1);
                    num++;
                    num = num % lidar_this->max_cloud_size;
                }

                if (p_point_data->x2 != 0 && p_point_data->y2 != 0 && p_point_data->z2 != 0 && !isNoise(p_point_data->tag2)) {
                    lidar_this->cloud->points[num] = pcl::PointXYZ(p_point_data->x2, p_point_data->y2, p_point_data->z2);
                    num++;
                    num = num % lidar_this->max_cloud_size;
                }
            }
        } else if (data->data_type == kDualExtendSpherical) {
            LivoxDualExtendSpherPoint *p_point_data = (LivoxDualExtendSpherPoint *)data->data;
        } else if (data->data_type == kImu) {
            LivoxImuPoint *p_point_data = (LivoxImuPoint *)data->data;
        } else if (data->data_type == kTripleExtendCartesian) {
            LivoxTripleExtendRawPoint *p_point_data = (LivoxTripleExtendRawPoint *)data->data;
        } else if (data->data_type == kTripleExtendSpherical) {
            LivoxTripleExtendSpherPoint *p_point_data = (LivoxTripleExtendSpherPoint *)data->data;
        }
        lidar_this->cloud_mu.unlock();
    }
}

void LdsLidar::OnDeviceBroadcast(const BroadcastDeviceInfo *info) {
    if (info == nullptr) {
        return;
    }
    if (info->dev_type == kDeviceTypeHub) {
        LOG(ERROR) << cv::format("In lidar mode, couldn't connect a hub : %s", info->broadcast_code);
        return;
    }
    if (g_lidars->IsAutoConnectMode()) {
        LOG(INFO) << cv::format("In automatic connection mode, will connect %s", info->broadcast_code);
    } else {
        if (!g_lidars->FindInWhitelist(info->broadcast_code)) {
            LOG(ERROR) << cv::format("Not in the whitelist, please add %s to if want to connect.", info->broadcast_code);
            return;
        }
    }
    livox_status result = kStatusFailure;
    uint8_t handle = 0;
    result = AddLidarToConnect(info->broadcast_code, &handle);
    if (result == kStatusSuccess && handle < kMaxLidarCount) {
        LidarDevice *p_lidar = &(g_lidars->lidars_[handle]);
        p_lidar->handle = handle;
        p_lidar->connect_state = kConnectStateOff;
        p_lidar->config.enable_fan = true;
        p_lidar->config.return_mode = kDualReturn;
        p_lidar->config.coordinate = kCoordinateCartesian;
        p_lidar->config.imu_rate = kImuFreq200Hz;
        SetDataCallback(handle, LdsLidar::GetLidarDataCb, (void *)g_lidars);
    } else {
        LOG(ERROR) << cv::format("Add lidar to connect is failed : %d %d .", result, handle);
    }
}

/** Callback function of changing of device state. */
void LdsLidar::OnDeviceChange(const DeviceInfo *info, DeviceEvent type) {
    if (info == nullptr) {
        return;
    }
    uint8_t handle = info->handle;
    if (handle >= kMaxLidarCount) {
        return;
    }
    LidarDevice *p_lidar = &(g_lidars->lidars_[handle]);
    if (type == kEventConnect) {
        QueryDeviceInformation(handle, DeviceInformationCb, g_lidars);
        if (p_lidar->connect_state == kConnectStateOff) {
            p_lidar->connect_state = kConnectStateOn;
            p_lidar->info = *info;
        }
        is_connected = true;
        LOG(INFO) << cv::format("Lidar %s Connect.", info->broadcast_code);
    } else if (type == kEventDisconnect) {
        p_lidar->connect_state = kConnectStateOff;
        is_connected = false;
        LOG(INFO) << cv::format("Lidar %s Disconnect.", info->broadcast_code);
    } else if (type == kEventStateChange) {
        p_lidar->info = *info;
        LOG(INFO) << cv::format("Lidar %s State Changed.", info->broadcast_code);
    }
    if (p_lidar->connect_state == kConnectStateOn) {
        LOG(INFO) << cv::format("Device Working State %d", p_lidar->info.state);
        if (p_lidar->info.state == kLidarStateError) {
            LOG(ERROR) << cv::format("Device State Error Code 0X%08x", p_lidar->info.status.status_code.error_code);
        } else {
            LOG(INFO) << cv::format("Device State Change Progress %u", p_lidar->info.status.progress);
        }
        LOG(INFO) << cv::format("Device feature %d", p_lidar->info.feature);
        SetErrorMessageCallback(handle, LdsLidar::LidarErrorStatusCb);
        /** Config lidar parameter */
        if (p_lidar->info.state == kLidarStateNormal) {
            if (p_lidar->config.coordinate != 0) {
                SetSphericalCoordinate(handle, LdsLidar::SetCoordinateCb, g_lidars);
            } else {
                SetCartesianCoordinate(handle, LdsLidar::SetCoordinateCb, g_lidars);
            }
            p_lidar->config.set_bits |= kConfigCoordinate;
            if (kDeviceTypeLidarMid40 != info->type) {
                LidarSetPointCloudReturnMode(handle, (PointCloudReturnMode)(p_lidar->config.return_mode), LdsLidar::SetPointCloudReturnModeCb, g_lidars);
                p_lidar->config.set_bits |= kConfigReturnMode;
            }
            if (kDeviceTypeLidarMid40 != info->type && kDeviceTypeLidarMid70 != info->type) {
                LidarSetImuPushFrequency(handle, (ImuFreq)(p_lidar->config.imu_rate), LdsLidar::SetImuRatePushFrequencyCb, g_lidars);
                p_lidar->config.set_bits |= kConfigImuRate;
            }
            p_lidar->connect_state = kConnectStateConfig;
        }
    }
}

/** Query the firmware version of Livox LiDAR. */
void LdsLidar::DeviceInformationCb(livox_status status, uint8_t handle, DeviceInformationResponse *ack, void *client_data) {
    if (status != kStatusSuccess) {
        LOG(ERROR) << cv::format("Device Query Informations Failed : %d", status);
    }
    if (ack) {
        LOG(INFO) << cv::format("firm ver: %d.%d.%d.%d", ack->firmware_version[0], ack->firmware_version[1], ack->firmware_version[2], ack->firmware_version[3]);
    }
}

/** Callback function of Lidar error message. */
void LdsLidar::LidarErrorStatusCb(livox_status status, uint8_t handle, ErrorMessage *message) {
    static uint32_t error_message_count = 0;
    if (message != nullptr) {
        ++error_message_count;
        if (0 == (error_message_count % 100)) {
            LOG(INFO) << cv::format("handle: %u", handle);
            LOG(INFO) << cv::format("temp_status : %u", message->lidar_error_code.temp_status);
            LOG(INFO) << cv::format("volt_status : %u", message->lidar_error_code.volt_status);
            LOG(INFO) << cv::format("motor_status : %u", message->lidar_error_code.motor_status);
            LOG(INFO) << cv::format("dirty_warn : %u", message->lidar_error_code.dirty_warn);
            LOG(INFO) << cv::format("firmware_err : %u", message->lidar_error_code.firmware_err);
            LOG(INFO) << cv::format("pps_status : %u", message->lidar_error_code.device_status);
            LOG(INFO) << cv::format("fan_status : %u", message->lidar_error_code.fan_status);
            LOG(INFO) << cv::format("self_heating : %u", message->lidar_error_code.self_heating);
            LOG(INFO) << cv::format("ptp_status : %u", message->lidar_error_code.ptp_status);
            LOG(INFO) << cv::format("time_sync_status : %u", message->lidar_error_code.time_sync_status);
            LOG(INFO) << cv::format("system_status : %u", message->lidar_error_code.system_status);
        }
    }
}

void LdsLidar::ControlFanCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {}

void LdsLidar::SetPointCloudReturnModeCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {
    LdsLidar *lds_lidar = static_cast<LdsLidar *>(client_data);

    if (handle >= kMaxLidarCount) {
        return;
    }
    LidarDevice *p_lidar = &(lds_lidar->lidars_[handle]);
    if (status == kStatusSuccess) {
        p_lidar->config.set_bits &= ~((uint32_t)(kConfigReturnMode));
        LOG(INFO) << "Set return mode success!";
        if (!p_lidar->config.set_bits) {
            LidarStartSampling(handle, LdsLidar::StartSampleCb, lds_lidar);
            p_lidar->connect_state = kConnectStateSampling;
        }
    } else {
        LidarSetPointCloudReturnMode(handle, (PointCloudReturnMode)(p_lidar->config.return_mode), LdsLidar::SetPointCloudReturnModeCb, lds_lidar);
        LOG(ERROR) << "Set return mode fail, try again!";
    }
}

void LdsLidar::SetCoordinateCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {
    LdsLidar *lds_lidar = static_cast<LdsLidar *>(client_data);
    if (handle >= kMaxLidarCount) {
        return;
    }
    LidarDevice *p_lidar = &(lds_lidar->lidars_[handle]);
    if (status == kStatusSuccess) {
        p_lidar->config.set_bits &= ~((uint32_t)(kConfigCoordinate));
        LOG(INFO) << "Set coordinate success!";

        if (!p_lidar->config.set_bits) {
            LidarStartSampling(handle, LdsLidar::StartSampleCb, lds_lidar);
            p_lidar->connect_state = kConnectStateSampling;
        }
    } else {
        if (p_lidar->config.coordinate != 0) {
            SetSphericalCoordinate(handle, LdsLidar::SetCoordinateCb, lds_lidar);
        } else {
            SetCartesianCoordinate(handle, LdsLidar::SetCoordinateCb, lds_lidar);
        }

        LOG(ERROR) << "Set coordinate fail, try again!";
    }
}

void LdsLidar::SetImuRatePushFrequencyCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {
    LdsLidar *lds_lidar = static_cast<LdsLidar *>(client_data);

    if (handle >= kMaxLidarCount) {
        return;
    }
    LidarDevice *p_lidar = &(lds_lidar->lidars_[handle]);

    if (status == kStatusSuccess) {
        p_lidar->config.set_bits &= ~((uint32_t)(kConfigImuRate));
        LOG(INFO) << "Set imu rate success!";

        if (!p_lidar->config.set_bits) {
            LidarStartSampling(handle, LdsLidar::StartSampleCb, lds_lidar);
            p_lidar->connect_state = kConnectStateSampling;
        }

    } else {
        LidarSetImuPushFrequency(handle, (ImuFreq)(p_lidar->config.imu_rate), LdsLidar::SetImuRatePushFrequencyCb, lds_lidar);
        LOG(ERROR) << "Set imu rate fail, try again!";
    }
}

/** Callback function of starting sampling. */
void LdsLidar::StartSampleCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {
    LdsLidar *lds_lidar = static_cast<LdsLidar *>(client_data);

    if (handle >= kMaxLidarCount) {
        return;
    }

    LidarDevice *p_lidar = &(lds_lidar->lidars_[handle]);
    if (status == kStatusSuccess) {
        if (response != 0) {
            p_lidar->connect_state = kConnectStateOn;
            LOG(ERROR) << cv::format("Lidar start sample fail : state[%d] handle[%d] res[%d]", status, handle, response);
        } else {
            LOG(INFO) << "Lidar start sample success";
        }
    } else if (status == kStatusTimeout) {
        p_lidar->connect_state = kConnectStateOn;
        LOG(ERROR) << cv::format("Lidar start sample timeout : state[%d] handle[%d] res[%d]", status, handle, response);
    }
}

/** Callback function of stopping sampling. */
void LdsLidar::StopSampleCb(livox_status status, uint8_t handle, uint8_t response, void *client_data) {}

/** Add broadcast code to whitelist */
int LdsLidar::AddBroadcastCodeToWhitelist(const char *bd_code) {
    if (!bd_code || (strlen(bd_code) > kBroadcastCodeSize) || (whitelist_count_ >= kMaxLidarCount)) {
        return -1;
    }

    if (LdsLidar::FindInWhitelist(bd_code)) {
        LOG(INFO) << cv::format("%s is alrealy exist!", bd_code);
        return -1;
    }

    strcpy(broadcast_code_whitelist_[whitelist_count_], bd_code);
    ++whitelist_count_;

    return 0;
}

bool LdsLidar::FindInWhitelist(const char *bd_code) {
    if (!bd_code) {
        return false;
    }

    for (uint32_t i = 0; i < whitelist_count_; i++) {
        if (strncmp(bd_code, broadcast_code_whitelist_[i], kBroadcastCodeSize) == 0) {
            return true;
        }
    }

    return false;
}

void LdsLidar::getcloud(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_out) {
    cloud_mu.lock();
    pcl::copyPointCloud(*cloud, *cloud_out);
    cloud_mu.unlock();
}

void LdsLidar::clearcloud() {
    cloud_mu.lock();
    cloud->points.resize(max_cloud_size, pcl::PointXYZ(0, 0, 0));
    cloud_mu.unlock();
}
