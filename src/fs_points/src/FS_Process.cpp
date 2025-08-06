#include "FS_Process.h"
#include "readerwriterqueue.h"
#include <string.h>
#include <list>
#include <math.h>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <stdlib.h>
#include <string.h>
#include <functional>
#include <cstdlib>
#include <regex>
#include <fstream>
#include <thread>

#if _WIN32
#include <stdint.h>
#include <io.h>
#include <direct.h>
#include <time.h>
#include <WinSock2.h>
#else
#include <sys/socket.h>
#include <unistd.h>
#include <sched.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <fcntl.h>
#endif

#define CONVERT_BYTE_ORDER(n) ((n>>8)&0x00ff|(n<<8)&0xff00)
#define GET_BIT(x, bit) ((x & (1 << bit)) >> bit)
#define ONE_PACK_LEN 1472

#define MAX_THREAD_CNT 2
#define PRINT_TIME_USE 0
#define PRINT_NO_MESSAGE 0
#define TIME_USE 0
#define BIG_BUFFER_LEN 4000

static FrameDataListener* g_pListener = nullptr;

/*
 * 库历史版本管理
 */
enum
{
    VER_2024_09_03 = 1,
    VER_2024_09_04,
    VER_2024_11_11,
    VER_2024_11_14,
    VER_END,
};

typedef struct small_pack_2 {
    uint16_t s_len;
    uint8_t data[1472];
} small_pack_t_2;

void FrameDataListener::notice_point_cloud(oneFramePoi &poiFrame){}
void FrameDataListener::notice_imu(fs_lidar_imu_t &imu_t){}

int sockfd = -1; 
bool mLinkSuc = false;

moodycamel::ReaderWriterQueue<std::list<std::string>> ecoQueue_sub(200);
moodycamel::ReaderWriterQueue<small_pack_t_2*> proQueue(4480);

oneFramePoi mPoiFrame = {0,};

small_pack_t_2* m_big_buffer = (small_pack_t_2*)malloc(sizeof(small_pack_t_2) * BIG_BUFFER_LEN);
uint64_t m_big_buffer_index = 0;
uint8_t m_data_type = 0; // 3 2.1.x 点云;
uint32_t m_one_pixel_len = 0;
bool mCanExit1 = true;
bool mCanExit2 = true;

bool PushEco_sub(std::list<std::string> ba)
{
    return ecoQueue_sub.try_enqueue(ba);
}

std::list<std::string> FrontEco_sub()
{
    std::list<std::string> ba;
    ecoQueue_sub.try_dequeue(ba);
    return ba;
}

bool PushOneProPack(small_pack_t_2* ba) {
    return proQueue.try_enqueue(ba);
}

bool FrontOneProPack(small_pack_t_2** pack) {
    return proQueue.try_dequeue(*pack);
}

// 接收 UDP 数据
void recv_data(std::string targetIp, uint16_t targetPort) {
    std::string arr(ONE_PACK_LEN, 0);
    std::string buffer;
    printf("enter recv_data\n");
    while (mLinkSuc) {
        struct sockaddr_in cliaddr;
        int64_t ret = -1;
        small_pack_t_2* pack = m_big_buffer + m_big_buffer_index;
#if _WIN32
        int len = sizeof(struct sockaddr_in);
        ret = recvfrom(sockfd, (char*)(pack->data), ONE_PACK_LEN, 0, (struct sockaddr*)&cliaddr, &len);
        char* ip_str = inet_ntoa(cliaddr.sin_addr);
        uint16_t port = ntohs(cliaddr.sin_port);
#else
        socklen_t len = sizeof(struct sockaddr_in);
        ret = recvfrom(sockfd, (void*)(pack->data), ONE_PACK_LEN, 0, (struct sockaddr*)&cliaddr, &len);
        char ip_str[INET_ADDRSTRLEN] = { 0 };
        inet_ntop(AF_INET, &(cliaddr.sin_addr), ip_str, INET_ADDRSTRLEN);
        uint16_t port = ntohs(cliaddr.sin_port);
#endif
        if (ret > 0 && 0 == targetIp.compare(ip_str) && (port == targetPort || port == 6301)) {
            pack->s_len = ret;
            if (PushOneProPack(pack)) {
                m_big_buffer_index++;
                if (m_big_buffer_index >= BIG_BUFFER_LEN) {
                    m_big_buffer_index = 0;
                }
            }
        }
    }
}

#if PRINT_NO_MESSAGE
std::chrono::time_point<std::chrono::steady_clock> _oldt = std::chrono::steady_clock::now();
static uint64_t _dabaocount = 0;
static uint64_t _dabaohaoshileijia = 0;
#endif

// UDP 数据分割处理成一帧数据，解析 IMU 数据
void process_data(){
    uint64_t need_point_cnt = 54000;
    std::list<std::string> list_2_1_x;
    printf("enter process_data\n");
    uint16_t all_pixel_len = 0;
    while (mLinkSuc) {
        mCanExit2 = false;
        small_pack_t_2* l_data = nullptr;
        bool pret = FrontOneProPack(&l_data);
        if (!pret) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            mCanExit2 = true;
            continue;
        } else {
            soc_head_t head_t = *(soc_head_t*)(l_data->data);
            if (head_t.head != 0xA55A) {
                mCanExit2 = true;
                continue;
            }
            if (head_t.data_type == 0x01)
            {
                uint8_t version_minor = *(uint8_t*)(l_data->data + sizeof(soc_head_t));
                if (version_minor == 0)
                {
                    soc_protocol_data_t data_t = *(soc_protocol_data_t*)(l_data->data + sizeof(soc_head_t));
                    if (data_t.type == 0) {
                        m_one_pixel_len = sizeof(soc_dis_data_t);
                    }
                    else if (data_t.type == 1)
                    {
                        m_one_pixel_len = sizeof(soc_pt_data_t);
                    }
                    else if (data_t.type == 2)
                    {
                        m_one_pixel_len = sizeof(soc_dis_pt_data_t);
                    }
                    else {
                        printf("data type %d is invalid\n", data_t.type);
                        mCanExit2 = true;
                        continue;
                    }
                    all_pixel_len = data_t.dot_num * m_one_pixel_len;
                    int udp_len = sizeof(soc_head_t) + sizeof(soc_protocol_data_t) + all_pixel_len;
                    if (data_t.frame_flag == 0) {
                        // 一帧的开始
                        list_2_1_x.clear();
                        list_2_1_x.push_back(std::string((char*)l_data->data, l_data->s_len));
                    }
                    else if (data_t.frame_flag == 1) {
                        list_2_1_x.push_back(std::string((char*)l_data->data, l_data->s_len));
                    }
                    else if (data_t.frame_flag == 2) {
                        // 一帧的结束
                        list_2_1_x.push_back(std::string((char*)l_data->data, l_data->s_len));
                        PushEco_sub(list_2_1_x);
                    }
                    else {
                        printf("frame_flag is %d, unsupported\n", data_t.frame_flag);
                    }
                }
                else {
                    printf("version_minor is %d, unsupported\n", version_minor);
                }
            }
            if (head_t.data_type == 0x04)
            {
                // IMU message
                uint8_t *version = (uint8_t*)(l_data->data + sizeof(soc_head_t) + 2);
                if(*version == 1)
                {
                    fs_lidar_imu_t *imu_t = (fs_lidar_imu_t*)(l_data->data + sizeof(soc_head_t));
                    // 按原 ROS1 逻辑，将 IMU timestamp 转换为毫秒
                    imu_t->timestamp = imu_t->timestamp / 1000000;
                    g_pListener->notice_imu(*imu_t);
                }
            }
        }
        mCanExit2 = true;
    }
}

#if PRINT_TIME_USE
std::chrono::time_point<std::chrono::steady_clock> oldt = std::chrono::steady_clock::now();
static uint64_t dabaocount = 0;
static uint64_t dabaohaoshileijia = 0;
#endif

// 每帧数据处理成点云 2.1.x
void process_pt_data_2_1_x()
{
    while (mLinkSuc)
    {
        std::list<std::string> pullData = FrontEco_sub();
        if (pullData.size() == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        int parseCnt1 = 0;
        int parseCnt2 = 0;
        int parseCnt3 = 0;
        int parseCnt4 = 0;
        int per = pullData.size() / MAX_THREAD_CNT;
        int peryu = pullData.size() % MAX_THREAD_CNT;
        if (peryu != 0) per += 1;
        std::list<std::string> inList1;
        std::list<std::string> inList2;
        std::list<std::string> inList3;
        std::list<std::string> inList4;

        for (int i = 0; i < MAX_THREAD_CNT; i++) {
            auto it = pullData.begin();
            auto it2 = pullData.begin();
            if (i == MAX_THREAD_CNT - 1) {
                it2 = pullData.end();
            }
            else {
                std::advance(it2, per);
            }
            if (i == 0) {
                inList1.splice(inList1.begin(), pullData, it, it2);
            }
            else if (i == 1) {
                inList2.splice(inList2.begin(), pullData, it, it2);
            }
            else if (i == 2) {
                inList3.splice(inList3.begin(), pullData, it, it2);
            }
            else if (i == 3) {
                inList4.splice(inList4.begin(), pullData, it, it2);
            }
        }

        if (m_data_type == 3)
        {
            if (m_one_pixel_len != 0)
            {
                std::thread* pThreadList[MAX_THREAD_CNT];
                for (int kk = 0; kk < MAX_THREAD_CNT; kk++) {
                    pThreadList[kk] = new std::thread([kk, per, &inList1, &inList2, &inList3, &inList4, &parseCnt1, &parseCnt2, &parseCnt3, &parseCnt4] {
                        std::list<std::string> byteDatas;
                        if (kk == 0) {
                            byteDatas = inList1;
                        }
                        else if (kk == 1) {
                            byteDatas = inList2;
                        }
                        else if (kk == 2) {
                            byteDatas = inList3;
                        }
                        else if (kk == 3) {
                            byteDatas = inList4;
                        }
                        for (auto& elem : byteDatas)
                        {
                            soc_head_t* head = (soc_head_t*)(elem.data());
                            soc_protocol_data_t* pro_data = (soc_protocol_data_t*)(elem.data() + sizeof(soc_head_t));
                            uint16_t start_row = pro_data->row;
                            uint16_t start_col = pro_data->col;
                            uint32_t row = 0;
                            uint32_t col = 0;
                            int head_size = sizeof(soc_head_t) + sizeof(soc_protocol_data_t);
                            int bsize = elem.size() - head_size;
                            int bcnt = bsize / m_one_pixel_len;
                            int byu = bsize % m_one_pixel_len;
                            if (byu != 0) bcnt += 1;

                            for (int j = 0; j < bcnt; j++)
                            {
                                row = start_row + j / 4;
                                col = start_col + j % 4;
                                onePoi ptInfo;
                                memset(&ptInfo, 0, sizeof(onePoi));
                                ptInfo.row_pos = row;
                                ptInfo.col_pos = col;
                                ptInfo.timestamp = pro_data->timestamp;
                                ptInfo.nbVal = pro_data->time_type;
                                if (m_data_type == 3 && head->data_type == 1)
                                {
                                    if (m_one_pixel_len == sizeof(soc_dis_data_t))
                                    {
                                        soc_dis_data_t* t = (soc_dis_data_t*)(elem.data() + head_size + j * m_one_pixel_len);
                                        ptInfo.distance = t->distance;
                                        ptInfo.reflectivity = t->reflect;
                                    }
                                    else if (m_one_pixel_len == sizeof(soc_pt_data_t))
                                    {
                                        soc_pt_data_t* t = (soc_pt_data_t*)(elem.data() + head_size + j * m_one_pixel_len);
                                        ptInfo.pt3d.x = (double)(t->x / 10.0f) * 2;
                                        ptInfo.pt3d.y = (double)(t->y / 10.0f) * 2;
                                        ptInfo.pt3d.z = (double)(t->z / 10.0f) * 2;
                                        ptInfo.reflectivity = t->reflect;
                                    }
                                    else if (m_one_pixel_len == sizeof(soc_dis_pt_data_t))
                                    {
                                        soc_dis_pt_data_t* t = (soc_dis_pt_data_t*)(elem.data() + head_size + j * m_one_pixel_len);
                                        ptInfo.pt3d.x = (double)(t->x / 10.0f) * 2;
                                        ptInfo.pt3d.y = (double)(t->y / 10.0f) * 2;
                                        ptInfo.pt3d.z = (double)(t->z / 10.0f) * 2;
                                        ptInfo.distance = t->distance;
                                        ptInfo.reflectivity = t->reflect;
                                    }
                                }
                                mPoiFrame[row][col] = ptInfo;
                            }
                        }
                    });
                }
                for (int kk = 0; kk < MAX_THREAD_CNT; kk++) {
                    pThreadList[kk]->join();
                    delete pThreadList[kk];
                }
            }
        }
        g_pListener->notice_point_cloud(mPoiFrame);
    }
}

#if PRINT_TIME_USE
std::chrono::time_point<std::chrono::steady_clock> oldt = std::chrono::steady_clock::now();
static uint64_t dabaocount = 0;
static uint64_t dabaohaoshileijia = 0;
#endif

void init_processer(FrameDataListener* pListener)
{
    g_pListener = pListener;
}

int link_device(int localPort, std::string strTargetIp, int targetPort, uint8_t ptcloud_type)
{
#if _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        printf("WSAStartup failed\n");
        return EC_INIT_SOCK_FAILD;
    }
#endif

    if (sockfd == -1)
    {
        sockfd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    }
    m_data_type = ptcloud_type;
    if (localPort == 0){
        printf("localPort is null  -1");
        return EC_LOCAL_PORT_NULL;
    }
    if (strTargetIp.empty() || targetPort == 0){
        printf("TargetIp or targetPort is null -2");
        return EC_TARGET_IPPORT_NULL;
    }

    struct sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_port = htons(localPort);
    addr.sin_addr.s_addr = inet_addr("0.0.0.0");

#if _WIN32
    unsigned long iMode2 = 1; 
    int val2 = ioctlsocket(sockfd, FIONBIO, &iMode2);
#else
    int flags = fcntl(sockfd, F_GETFL, 0);
    fcntl(sockfd, F_SETFL, flags | O_NONBLOCK);
#endif
    uint64_t buffsize = 1200 * 1024 * 1024;
    if (setsockopt(sockfd, SOL_SOCKET, SO_RCVBUF, (const char*)&buffsize, sizeof(uint64_t)) < 0) {
        printf("socket option  SO_RCVBUF not support\n");
    }

    int len = sizeof(struct sockaddr_in);
    int ret = ::bind(sockfd, (struct sockaddr*)&addr, len);
    if(ret < 0){
      break_device();
      perror("bind error!");
      return EC_BIND_FAILD;
    }

    printf("m_data_type %d\n", m_data_type);
    mLinkSuc = true;
    m_big_buffer_index = 0;
    // 接收线程
    std::thread tdRecvData([strTargetIp,targetPort]() {
        printf("enter recv-data thread\n"); 
        recv_data(strTargetIp, targetPort);
    });
    tdRecvData.detach();

    // 数据打包线程
    std::thread tdRecvData2([]() {
        printf("enter process-data thread\n");
        process_data();
    });
    tdRecvData2.detach();

    // 点云处理线程
    std::thread processPtData([]() {
        process_pt_data_2_1_x();
    });
    processPtData.detach();

    return EC_OK;
}

int break_device()
{
    mLinkSuc = false;
#if _WIN32
    if (0 != closesocket(sockfd))
    {
        return EC_CLOSE_SOCK_FAILD;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
#else
    close(sockfd);
    usleep(100000); 
#endif
    sockfd = -1;
#if _WIN32
    WSACleanup();
#endif
    return EC_OK;
}

int get_lib_version()
{
    return VER_END - 1;
}

const char* get_error_string(int err_code)
{
    switch (err_code)
    {
    case EC_LOCAL_PORT_NULL:
        return "EC_LOCAL_PORT_NULL";
    case EC_TARGET_IPPORT_NULL:
        return "EC_TARGET_IPPORT_NULL";
    case EC_BIND_FAILD:
        return "EC_BIND_FAILD";
    case EC_SHAKE_HAND_FAILD:
        return "EC_SHAKE_HAND_FAILD";
    case EC_OPEN_FILE_FAILD:
        return "EC_OPEN_FILE_FAILD";
    case EC_READ_FILE_FAILD:
        return "EC_READ_FILE_FAILD";
    case EC_CLOSE_SOCK_FAILD:
        return "EC_CLOSE_SOCK_FAILD";
    default:
        return "UNKNOWN ERROE";
    }
}

