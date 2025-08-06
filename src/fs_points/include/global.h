#ifndef GLOBAL_H
#define GLOBAL_H
#include <stdint.h>
#define WIDTH 360
#define HEIGHT 150
#define FL7901_HIST_BIN_NUM 288

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/visualization/cloud_viewer.h>

struct PointXYZIT
{
	PCL_ADD_POINT4D;
	PCL_ADD_INTENSITY;
	double timestamp;//uint us
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
}EIGEN_ALIGN16;
POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIT,
									(float,x,x)
									(float,y,y)
									(float,z,z)
									(float,intensity,intensity)
									(double,timestamp,timestamp))

#pragma pack(push,1)
struct Point3D{
    double x;
    double y;
    double z;
};

struct onePoi{
    uint16_t row_pos;
    uint16_t col_pos;
    float distance;// 单位cm
    uint32_t reflectivity;// 反射率
    Point3D pt3d;// 真实坐标值
    uint32_t peak0_pos;// 峰1的位置
    uint32_t peak0_val;// 峰1的高度
    uint32_t peak1_pos;// 峰2的位置
    uint32_t peak1_val;// 峰2的高度
    uint16_t envSumXi;
    uint32_t nbVal;
    uint32_t centDis;// 质心距离
    uint32_t riseDis;// 上升沿距离
    uint32_t firPeak;// FIR峰高
	uint64_t timestamp;//Unit:us
	
};
typedef onePoi oneFramePoi[HEIGHT][WIDTH];


typedef struct tag_soc_head {  //size 6
	uint16_t head;//固定包头，0x5A,0xA5
	uint8_t version_major;//协议主版本，当前为1
	uint8_t data_type;//数据类型，//点云数据	0x01
	uint16_t reserved;//保留字段
}soc_head_t;

//数据协议
typedef struct tag_soc_protocol_data {//size 40
	uint8_t version_minor;//协议子版本，当前为0
	uint16_t data_sequence;//数据序列，可用于统计接收数据是否丢包
	uint16_t frame_cnt;//帧序号
	uint8_t time_type;//时间戳类型

	uint16_t col;//当前数据包的起始col
	uint16_t row;//当前数据包的起始row
	uint16_t dot_num;//当前数据包的data字段包含的点的数量
	uint8_t type;//点云数据类型，（Distance/XYZ/(Distance+XYZ) ）+ 反射率 + 标签，默认XYZ
	uint8_t echo_num;//点云数据的回波个数，默认双回波，最大支持回波个数是4个回波。分别是最强、次强、最近、最远。
	uint8_t frame_flag;//0 frame start; 1 normal piexl 2:frame end;
	uint8_t reserved[11];//保留字段
	uint8_t crc8;//主协议头+子协议头的检验码，使用crc-8算法
	uint32_t crc32;//timestamp+data段校验码，使用CRC-32算法
	uint64_t timestamp;//Unit:us
	uint8_t data[0];//数据信息
}soc_protocol_data_t;

typedef struct tag_soc_dis_data {
	uint16_t distance;//当前回波的距离值
	uint8_t reflect;//当前回波的反射率
	uint8_t label;//保留
}soc_dis_data_t;

typedef struct tag_soc_pt_data {
	int16_t x;
	int16_t y;
	int16_t z;
	uint8_t reflect;//当前回波的反射率
	uint8_t label;//保留，跟点云测量到的实际物体有关，如雨雾、灰尘等
}soc_pt_data_t;

typedef struct tag_soc_dis_pt_data {
	uint16_t distance;//当前回波的距离值
	int16_t x;
	int16_t y;
	int16_t z;
	uint8_t reflect;//当前回波的反射率
	uint8_t label;//保留，跟点云测量到的实际物体有关，如雨雾、灰尘等
}soc_dis_pt_data_t;

typedef struct fs_lidar_imu {
	uint8_t  crc8_1; 
	uint8_t  crc8_2;
	uint8_t  version;
	uint16_t len;
	uint8_t  time_type;
	uint64_t timestamp;//Unit:ns
	uint8_t  reserved[2];
	float gyro_x;//Unit:rad/s
	float gyro_y;//Unit:rad/s
	float gyro_z;//Unit:rad/s
	float acc_x;//Unit:g
	float acc_y;//Unit:g
	float acc_z;//Unit:g
} fs_lidar_imu_t;
#pragma pack(pop)
#endif // GLOBAL_H
