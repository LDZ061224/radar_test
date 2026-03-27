#pragma once

class MySerial 
{
    public:
        static const uint8_t CRC8_INIT;
        static const uint8_t CRC8_TAB[256];

        static const uint16_t CRC_INIT;
        static const uint16_t CRC16_TAB[256];
        template <typename T>
        T Get_CRC8_Check_Sum(const T* pchMessage, size_t dwLength);
        template <typename T>
        uint16_t Get_CRC16_Check_Sum(const T* pchMessage, size_t dwLength);
        std::tuple<std::vector<uint8_t>, std::vector<uint8_t>, uint8_t> receive_packet(const std::vector<uint8_t>& serial_data, const std::vector<uint8_t>& expected_cmd_id, bool info);
        std::vector<uint8_t> build_data_decision(uint8_t chances, const std::string& state);
        std::pair<std::vector<uint8_t>, uint8_t> build_send_packet(std::vector<uint8_t> data, uint8_t seq, const std::vector<uint8_t>& cmd_id);
        std::pair<uint8_t, uint8_t> Radar_decision(uint8_t byte_data);
};