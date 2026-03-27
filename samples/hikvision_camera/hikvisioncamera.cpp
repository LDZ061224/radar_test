/*********************************************************************************
  *Copyright(C), 2023-2024, 太原理工大学TRoMac战队
  *FileName:  hikvisioncamera.cpp
  *Author:  崔肇峰
  *Version: 1.0.0
  *Date:  2023.12.21
  *Description: MV-CS013-A0UC
                MV-CS013-80UC
                MV-CS016-10UC
**********************************************************************************/
#include "hikvisioncamera.h"

HaiKangCamera::HaiKangCamera()
{
}

HaiKangCamera::~HaiKangCamera()
{
    nRet = MV_CC_FreeImageBuffer(handle, (&pFrame));
    if(nRet == MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::blue), "[Camera] free image buffer succeed!\n");
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] free image buffer failed!\n");
    }
} 

int HaiKangCamera::StartDevice(int serial_number)
{   //打开设备
    MV_CC_DEVICE_INFO_LIST stDeviceList;
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

    //枚举设备
    nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
    if(MV_OK != nRet)
    {
        fmt::print(fmt::fg(fmt::color::red), "EnumDevices failed! nRet [%x]\n", nRet);
        return -1;
    }

    if(stDeviceList.nDeviceNum > 0) //设备数量不为0
    {
        // for(int i = 0; i < stDeviceList.nDeviceNum; i++)
        // {
        //     printf("[device %d]:\n", i);
        //     MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
        //     if(NULL == pDeviceInfo)
        //     {
        //         printf("pDeviceInfo is NULL!\n");
        //         return -1;
        //     }
        //     HaiKangCamera::PrintDeviceInfo(pDeviceInfo);
        // }
        //cout << "Device number: " << stDeviceList.nDeviceNum << endl;
        //打开设备
        //选择设备并创建句柄
        nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[serial_number]);
        if(MV_OK != nRet)
        {
            fmt::print(fmt::fg(fmt::color::red), "CreateHandle failed! nRet [%x]\n", nRet);
            return -1;
        }

        //打开设备
        nRet = MV_CC_OpenDevice(handle);
        if(MV_OK == nRet)
        {
            fmt::print(fmt::fg(fmt::color::blue), "[Camera] open succeed!\n");
            return serial_number;
        }
        if(MV_OK != nRet)
        {
            fmt::print(fmt::fg(fmt::color::red), "[Camera] open failed!\n");
            return -1;
        }
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] Find No Devices!\n");
        return -1;
    }

    return serial_number;
}

bool HaiKangCamera::SetStreamOn()
{   //开始采集
    //设置触发模式为off
    this->nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);

    if(MV_OK != nRet)
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] SetEnumValue failed! nRet [%x]!\n", nRet);
        return false;
    }

    //设置采集模式为连续采集
    this->nRet = MV_CC_SetEnumValue(handle, "AcquisitionMode", 2);
    if(MV_OK != nRet)
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] SetEnumValue failed! nRet [%x]!\n", nRet);
        return false;
    }

    // //获取数据包大小
    // MVCC_INTVALUE stParam;
    // memset(&stParam, 0, sizeof(MVCC_INTVALUE));
    // nRet = MV_CC_GetIntValue(handle, "PayloadSize", &stParam);
    // if (MV_OK != nRet)
    // {
    //     printf("Get PayloadSize fail! nRet [0x%x]\n", nRet);
    //     return false;
    // }
    // g_nPayloadSize = stParam.nCurValue;

    //开始取流
    nRet = MV_CC_StartGrabbing(handle);
    if(MV_OK == nRet)
    {
        fmt::print(fmt::fg(fmt::color::blue), "[Camera] StartGrabbing succeed!\n");
        return true;
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] StartGrabbing failed! nRet [%x]\n", nRet);
        return false;
    }
    
    //创建相机图像采集线程 
    // pthread_t tid;
    // nRet = pthread_create(&tid, NULL, HaiKangCamera::WorkThread, handle);
    // if(MV_OK == nRet)
    // {
    //     printf("pthread_create succeed!\n");
    //     return true;
    // }
    // else
    // {
    //     printf("pthread_create failed! nRet [%d]\n", nRet);
    //     return false;
    // }
}

/**
* @brief HaiKangCamera::SetResolution 设置分辨率
* @param value  设置像素格式，来源于工业相机的输出格式
* @param width  设置像素的宽
* @param height  设置像素的高
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::SetResolution(int value, int width, int height)
{   //TODO:分辨率根据相机采集上限设置，目前设置为1280*1024
    nRet = MV_OK;

    //设置像素格式
    if (value == 1) 
    {
        nRet = MV_CC_SetPixelFormat(handle, PixelType_Gvsp_RGB8_Packed);
    }
    if (value == 2)
    {
        //nRet = MV_CC_SetPixelFormat(handle, PixelType_Gvsp_BayerRG8);
    }
   
    if(nRet != MV_OK)
    {
        std::cout << "nRet: " << std::hex << nRet << std::endl;
        fmt::print(fmt::fg(fmt::color::red), "[Camera] setPixelFormat failed! nRet [%x]\n", nRet);
        return false;
    }

    nRet = MV_CC_SetIntValue(this->handle, "Width", width);
    if(nRet != MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::red), "[Camera] setResolution failed! nRet [%x]\n", nRet);
        return false;
    }
    nRet = MV_CC_SetIntValue(this->handle, "Height", height);

    if(nRet == MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::blue), "[Camera] setResolution succeed! nRet [%x]\n", nRet);
        return true;
    }
    else
    {
        printf("setResolution failed!\n");
        fmt::print(fmt::fg(fmt::color::red), "[Camera] setResolution failed! nRet [%x]\n", nRet);
        return false;
    }
}

/**
* @brief HaiKangCamera::Set_AcquisitionFrameRate 设置采集帧率
* @param set_status  设置采集帧率使能
* @param AcquisitionFrameRate  期望采集帧率
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::Set_AcquisitionFrameRate(bool set_status, float AcquisitionFrameRate)
{
    //需要提前设置触发模式为off
    nRet = MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", set_status);
    nRet = MV_CC_SetFloatValue(handle, "AcquisitionFrameRate", AcquisitionFrameRate);

    if(nRet == MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::green), "[CAMERA] 采集帧率设置成功\n");
        return true;
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 采集帧率设置失败\n");
        return false;
    }
}


/**
* @brief HaiKangCamera::SetExposureTime 设置曝光值
* @param ExposureTime  设置曝光值
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::SetExposureTime(float ExposureTime)
{   //设置曝光时间
    nRet = MV_CC_SetFloatValue(this->handle, "ExposureTime", ExposureTime);
    if(nRet == MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::green), "[CAMERA] 曝光值设置成功\n");
        return true;
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 曝光值设置失败\n");
        return false;
    }
}


/**
* @brief HaiKangCamera::SetGAIN 设置曝光增益
* @param value  选择曝光增益通道 0-R,1-G,2-B
* @param ExpGain  曝光增益的值
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::SetGAIN(int value, int ExpGain)
{   //曝光增益
    if(value == 0)
    {
        nRet = MV_CC_SetEnumValue(handle, "GainMode", R_CHANNEL);
    }
    if(value == 1)
    {
        nRet = MV_CC_SetEnumValue(handle, "GainMode", G_CHANNEL);
    }
    if(value == 2)
    {
        nRet = MV_CC_SetEnumValue(handle, "GainMode", B_CHANNEL);
    }

    nRet = MV_CC_SetFloatValue(handle, "Gain", ExpGain);
    if(nRet == MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::blue), "[CAMERA] 设置曝光增益成功！\n");
        return true;
    }
    else
    {
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置曝光增益失败！\n");
        return false;
    }
}


/**
* @brief HaiKangCamera::Set_Auto_BALANCE 枚举变量为0是表示关闭，1为开启
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::Set_Auto_BALANCE()
{   //自动白平衡（具有记忆功能）
    this->nRet = MV_CC_SetEnumValue(this->handle, "BalanceWhiteAuto", 1);
    if(nRet != MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::blue), "[CAMERA] 自动白平衡设置失败！\n");
        return false;
    }
    else
    {   
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 自动白平衡设置成功！\n");
        return true;
    }
}


/**
* @brief DaHengCamera::Set_BALANCE 手动白平衡,设置之前必须先关闭自动白平衡,具有记忆功能
* @param value 选择平衡通道 0-R,1-G,2-B
* @param value_number 平衡系数
* @return
*/
bool HaiKangCamera::Set_BALANCE(int value, unsigned int value_number)
{   //手动白平衡（具有记忆功能））
    //关闭自动白平衡
    this->nRet = MV_CC_SetEnumValue(handle, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_OFF);
    if(nRet != MV_OK)
    {
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭自动白平衡失败！\n");
        return false;
    }

    //设置RGB三通道白平衡值
    if(value == 0)
    {
        this->nRet = MV_CC_SetBalanceRatioRed(handle, value_number);
        
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::blue), "[CAMERA] set R_Balance succeed！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] set R_Balance failed！\n");
            return false;
        }
    }
    else if(value == 1)
    {
        this->nRet = MV_CC_SetBalanceRatioGreen(handle, value_number);

        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::blue), "[CAMERA] set G_Balance succeed！\n");
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] set G_Balance failed！\n");
            return false;
        }
    }
    else if(value == 2)
    {
        this->nRet = MV_CC_SetBalanceRatioBlue(handle, value_number);
        
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::blue), "[CAMERA] set B_Balance succeed！\n");
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] set B_Balance failed！\n");
            return false;
        }
    }
    return true;
}

/**
* @brief HaiKangCamera::Set_Gamma
* @param set_status 错！
* @param dGammaParam 错！
* @return
*/
bool HaiKangCamera::Set_Gamma(bool set_status,double dGammaParam)
{   //设置Gamma值
    if(set_status == true)
    {
        nRet = MV_CC_SetEnumValue(handle, "Gamma", 1);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置Gamma值成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置Gamma值失败！\n");
            return false;
        }
    }
    else
    {
        nRet = MV_CC_SetEnumValue(handle, "Gamma", 0);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭Gamma值成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭Gamma值失败！\n");
            return false;
        }
    }
}


/**
* @brief HaiKangCamera::Color_Correct 0是表示关闭，1为开启
* @return bool 返回是否设置成功
*/
bool HaiKangCamera::Color_Correct(bool value)
{   //设置色彩校正
    if(value == true)
    {
        nRet = MV_CC_SetEnumValue(handle, "ColorCorrection", 1);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置色彩校正成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA]设置色彩校正失败！\n");
            return false;
        }
    }
    else
    {
        nRet = MV_CC_SetEnumValue(handle, "ColorCorrection", 0);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭色彩校正成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭色彩校正失败！\n");
            return false;
        }
    }
}

/**
* @brief HaiKangCamera::Set_Contrast
* @param set_status 错！
* @param dContrastParam 错！
* @return
*/
bool HaiKangCamera::Set_Contrast(bool set_status,int dContrastParam)
{   //设置对比度
    if(set_status == true)
    {
        nRet = MV_CC_SetEnumValue(handle, "Contrast", 1);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置对比度成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 设置对比度失败！\n");
            return false;
        }
    }
    else
    {
        nRet = MV_CC_SetEnumValue(handle, "Contrast", 0);
        if(nRet == MV_OK)
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭对比度成功！\n");
            return true;
        }
        else
        {
            fmt::print(fmt::fg(fmt::color::red), "[CAMERA] 关闭对比度失败！\n");
            return false;
        }
    }
}

bool HaiKangCamera::UpdateTimestampOffset(std::chrono::_V2::steady_clock::time_point time_start)
{   //计算时间戳偏移
    std::chrono::_V2::steady_clock::time_point time_end = std::chrono::_V2::steady_clock::now();
    std::chrono::duration<double> time_span = time_end - time_start;
    timestamp_offset = time_span.count() * 1000;
    return true;
}

int HaiKangCamera::Get_TIMESTAMP()
{   //获取时间戳
    std::chrono::_V2::steady_clock::time_point time_start = std::chrono::_V2::steady_clock::now();
    return ((int)time_start.time_since_epoch().count() - timestamp_offset);
}

bool HaiKangCamera::GetFrame(cv::Mat &Src)
{
    // ch:获取数据包大小 | en:Get payload size
    MVCC_INTVALUE stParam;
    memset(&stParam, 0, sizeof(MVCC_INTVALUE));
    nRet = MV_CC_GetIntValue(handle, "PayloadSize", &stParam);
    if (MV_OK != nRet)
    {
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] Get PayloadSize fail! nRet [0x%x]\n", nRet);
        return NULL;
    }

    MV_FRAME_OUT_INFO_EX stImageInfo = {0};
    memset(&stImageInfo, 0, sizeof(MV_FRAME_OUT_INFO_EX));
    unsigned char * pData = (unsigned char *)malloc(sizeof(unsigned char) * stParam.nCurValue ); 
    //unsigned char * pDataForRGB = (unsigned char*)malloc(stImageInfo.nWidth * stImageInfo.nHeight * 3);
    unsigned char * pDataForRGB = (unsigned char*)malloc(sizeof(unsigned char) * stParam.nCurValue * 3);
    

    if (NULL == pData)
    {
        return NULL;
    }
    if (NULL == pDataForRGB)
    {
        return NULL;
    }
    unsigned int nDataSize = stParam.nCurValue;
    //cout << "nDataSize: " << &pData << endl;
    //从缓存区读取图像
    //cout << "1" << endl;
    nRet = MV_CC_GetOneFrameTimeout(handle, pData, nDataSize, &stImageInfo, 1000);
    if(nRet != MV_OK)
    {
        std::cout << "nRet: " << std::hex << nRet << std::endl;
        fmt::print(fmt::fg(fmt::color::red), "[CAMERA] No data[ %d ]\n" , nRet);
        return false;
    }
 

    
    // 像素格式转换
    // convert pixel format 
    MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};
    // 从上到下依次是：图像宽，图像高，输入数据缓存，输入数据大小，源像素格式，
    // 目标像素格式，输出数据缓存，提供的输出缓冲区大小
    // Top to bottom are：image width, image height, input data buffer, input data size, source pixel format, 
    // destination pixel format, output data buffer, provided output buffer size
    stConvertParam.nWidth = stImageInfo.nWidth;
    stConvertParam.nHeight = stImageInfo.nHeight;
    stConvertParam.pSrcData = pData;
    stConvertParam.nSrcDataLen = stImageInfo.nFrameLen; 
    stConvertParam.enSrcPixelType = stImageInfo.enPixelType;
    //stConvertParam.enSrcPixelType = PixelType_Gvsp_BayerRG8;
    stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
    stConvertParam.pDstBuffer = pDataForRGB;
    //stConvertParam.nDstBufferSize = sizeof(unsigned char) * stParam.nCurValue * 3;
    stConvertParam.nDstBufferSize = sizeof(unsigned char) *(stImageInfo.nWidth * stImageInfo.nHeight * 16);
    nRet = MV_CC_ConvertPixelType(handle, &stConvertParam);

    if (MV_OK != nRet)
    {
        printf("Convert Pixel Type fail! nRet [0x%x]\n", nRet);
        return false;
    }
    else
    {
        //printf("Pixel format conversion succeeded!\n");
    }
    

    //cv::Mat src = cv::Mat(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3);
    cv::Mat src = cv::Mat(stConvertParam.nHeight, stConvertParam.nWidth, CV_8UC3, pDataForRGB);
    
    //memcpy(src.data, pData, stImageInfo.nWidth * stImageInfo.nHeight * 3);
    //memcpy(src.data, pDataForRGB, stImageInfo.nWidth * stImageInfo.nHeight * 3);
    memcpy(src.data, pDataForRGB, stConvertParam.nWidth * stConvertParam.nHeight * sizeof(unsigned char));
    //src = cv::imread("../images/test_image.jpg");
    //cout << "pDataForRGB:" << &pDataForRGB << endl;
    src.copyTo(Src);
    //cv::Mat src(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3, pData);

    
    if(pData)
    {
        delete[] pData;
        pData = NULL;
    }
    
    if (pDataForRGB) 
    {
        delete[] pDataForRGB;
        pDataForRGB = NULL;
    }
    
    return true;
}



