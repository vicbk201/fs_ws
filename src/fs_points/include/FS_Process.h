/**
 * File Name: FS_Process.h
 *
 * Copyright (C) 2022 Fortsense Corporation. <http://www.fortsense.com>
 *
 * Author: Fortsense Lidar Driver Team on Dec 14, 2022.
 *
 * Project: fs_points
 *
 * Description: Interface information of laser radar spot library
 *
 * HISTORY:
 *          v1.0.0  create
**/

#ifndef FS_PROCESS_H
#define FS_PROCESS_H

#include <vector>
#include <string>
#include <list>
#include <map>
#include <algorithm>
#include "global.h"
using namespace std;

#if (_WINDLL||_WINDOWS||_WIN32)
#define EXPORT_INTERFACE __declspec (dllexport)
#else
#define EXPORT_INTERFACE
#endif

/*
 * 接口执行错误码
 */
enum
{
	EC_LOCAL_PORT_NULL = -2000,		// 本地端口为空
	EC_TARGET_IPPORT_NULL,			// 目标IP或端口为空
	EC_BIND_FAILD,					// 端口绑定失败
	EC_SHAKE_HAND_FAILD,			// 握手失败
	EC_OPEN_FILE_FAILD,				// 打开文件失败
	EC_READ_FILE_FAILD,				// 读取文件失败
	EC_CLOSE_SOCK_FAILD,			// 关闭套接字失败
	EC_INIT_SOCK_FAILD,				// 初始化套接字失败

    EC_OK = 0,			// 正确
};

class EXPORT_INTERFACE FrameDataListener
{
public:
	// 上报点云数据
    virtual void notice_point_cloud(oneFramePoi &poiFrame);
	// 上报imu数据
	virtual void notice_imu(fs_lidar_imu_t &imu_t);
};

EXPORT_INTERFACE void init_processer(FrameDataListener *pListener);

/**
* @brife          连接设备,连接成功后，出了点云会回调回调notice_point_cloud和notice_imu
* @localPort      本地端口，默认 6002
* @strTargetIp    设备ip，默认 192.168.137.100
* @targetPort     设备端口，默认6001
* @ptcloud_type   ptcloud_type需要传入3
* @extra_arg	  一些额外的参数，可兼容更多使用场景
* @return         0:连接成功 其它:参考FS_Process.h的“接口执行错误码”
*/
EXPORT_INTERFACE int link_device(int localPort, std::string strTargetIp, int targetPort,uint8_t ptcloud_type);

/**
* @brife          与设备断开连接，不需要用到sdk时需要调用该函数
* @return         0
*/
EXPORT_INTERFACE int break_device();

/*
 * @brife	     获取库的版本号
 * @return	     版本号
 */
EXPORT_INTERFACE int get_lib_version();

EXPORT_INTERFACE const char* get_error_string(int err_code);

#endif // !FS_PROCESS_H
