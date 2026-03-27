#include "sample_radar.h"
int main() 
{

    Factory<cv::Mat> img_factory(5);

    Processer process;
    std::thread t1(&Processer::GetImgThread, &process, ref(img_factory));
    std::thread t2(&Processer::MainThread, &process, ref(img_factory));
    #ifdef USING_SERIAL    
    std::thread t3(&Processer::SendSerialThread, &process);
    std::thread t4(&Processer::ReceiveSerialThread, &process);
    #endif  

    t1.join();
    t2.join();
    #ifdef USING_SERIAL 
    t3.join();
    t4.join();
    #endif    
    return 0;
}