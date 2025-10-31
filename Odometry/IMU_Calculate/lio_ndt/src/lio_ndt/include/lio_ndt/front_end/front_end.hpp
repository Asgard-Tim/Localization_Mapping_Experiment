#pragma once

#include <deque>
#include <Eigen/Dense>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/ndt.h>
// #include <pcl/registration/icp.h> // icp头文件
#include <lio_ndt/sensor_data/cloud_data.hpp>
#include <lio_ndt/sensor_data/imu_data.hpp>

// #include "lio_ndt/method/optimized_ICP_GN.h"
// #include "lio_ndt/method/common.h"

namespace lio_ndt
{
    class FrontEnd
    {
    public:
        class Frame
        {
        public:
            Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
            CloudData cloud_data;
        };

    public:
        FrontEnd();
        
        Eigen::Matrix4f Update(const CloudData& cloud_data);
        bool SetInitPose(const Eigen::Matrix4f& init_pose);
        bool SetPredictPose(const Eigen::Matrix4f& predict_pose);
        
        // IMU数据处理接口
        void UpdateIMUData(const std::deque<IMUData>& imu_data_buff, double cloud_time);

        bool GetNewLocalMap(CloudData::CLOUD_PTR& local_map_ptr);
        bool GetNewGlobalMap(CloudData::CLOUD_PTR& global_map_ptr);
        bool GetCurrentScan(CloudData::CLOUD_PTR& current_scan_ptr);

    private:
        void UpdateNewFrame(const Frame& new_key_frame);
        // IMU积分计算位姿变换
        Eigen::Matrix4f IntegrateIMU(const std::deque<IMUData>& imu_deque);

    private:
        // 变量
        pcl::VoxelGrid<CloudData::POINT> cloud_filter_;
        pcl::VoxelGrid<CloudData::POINT> local_map_filter_;
        pcl::VoxelGrid<CloudData::POINT> display_filter_;
        // OptimizedICPGN icp_opti;  // ipc_opt
        pcl::NormalDistributionsTransform<CloudData::POINT, CloudData::POINT> ndt_ptr_;  // 使用NDT
        // pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        
        std::deque<Frame> local_map_frames_;
        std::deque<Frame> global_map_frames_;

        bool has_new_local_map_ = false;
        bool has_new_global_map_ = false;

        CloudData::CLOUD_PTR local_map_ptr_;
        CloudData::CLOUD_PTR global_map_ptr_;
        CloudData::CLOUD_PTR result_cloud_ptr_;
        Frame current_frame_;

        Eigen::Matrix4f init_pose_ = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f predict_pose_ = Eigen::Matrix4f::Identity();
        
        // IMU相关成员变量
        std::deque<IMUData> imu_data_buff_;  // IMU数据缓存
        double last_cloud_time_ = 0.0;       // 上一帧点云的时间戳
        Eigen::Matrix4f imu_predict_pose_ = Eigen::Matrix4f::Identity();  // IMU预测的位姿变换
    };
}