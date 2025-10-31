#include <lio_ndt/front_end/front_end.hpp>

#include <cmath>
#include <pcl/common/transforms.h>
#include <glog/logging.h>

namespace lio_ndt
{
    FrontEnd::FrontEnd():local_map_ptr_(new CloudData::CLOUD()),
                         global_map_ptr_(new CloudData::CLOUD()),
                         result_cloud_ptr_(new CloudData::CLOUD())
        {
            // 设置NDT默认参数，参考ndt_test.cpp
            ndt_ptr_.setTransformationEpsilon(1e-4);
            ndt_ptr_.setResolution(2.0);
            ndt_ptr_.setMaximumIterations(30);
            cloud_filter_.setLeafSize(1.5f,1.5f,1.5f);
            local_map_filter_.setLeafSize(1.0f,1.0f,1.0f);
            display_filter_.setLeafSize(1.0f,1.0f,1.0f); 
        }
    
    // 输入当前帧扫描的点云图，对位姿进行更新
    Eigen::Matrix4f FrontEnd::Update(const CloudData& cloud_data)
    {
        // 参数初始化
        current_frame_.cloud_data.time = cloud_data.time;
        // 剔除无效点云：输入点云，输出点云，索引
        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*cloud_data.cloud_ptr, *current_frame_.cloud_data.cloud_ptr, indices);
        // 下采样滤波
        CloudData::CLOUD_PTR filtered_cloud_ptr(new CloudData::CLOUD()); // 定义过滤后的点云指针
        cloud_filter_.setInputCloud(current_frame_.cloud_data.cloud_ptr);
        cloud_filter_.filter(*filtered_cloud_ptr);
        // 四个位姿
        static Eigen::Matrix4f step_pose = Eigen::Matrix4f::Identity();
        static Eigen::Matrix4f last_pose = init_pose_;
        static Eigen::Matrix4f predict_pose = init_pose_;
        static Eigen::Matrix4f last_key_frame_pose = init_pose_;

        // 局部地图容器中没有关键帧，代表是第一帧数据
        // 此时把当前帧数据作为第一帧，并更新局部地图容器和全局地图容器
        if(local_map_frames_.size() == 0)
        {
            current_frame_.pose = init_pose_;
            UpdateNewFrame(current_frame_);
            return current_frame_.pose;
        }
        // 不是第一帧，就正常匹配 - 使用NDT配准
        ndt_ptr_.setInputCloud(filtered_cloud_ptr);
        ndt_ptr_.align(*result_cloud_ptr_, predict_pose);
        
        current_frame_.pose = ndt_ptr_.getFinalTransformation();
        std::cout<<"NDT converged: "<<ndt_ptr_.hasConverged()<<", fitness score: "<<ndt_ptr_.getFitnessScore()<<std::endl;
        
        // 使用最终变换矩阵再次转换原始点云，确保输出点云正确（参考ndt_test.cpp）
        pcl::transformPointCloud(*filtered_cloud_ptr, *result_cloud_ptr_, current_frame_.pose);
        

        // 使用IMU积分结果更新step_pose（相邻两帧的相对运动）
        // 如果IMU数据有效（不是单位矩阵），使用IMU预测；否则使用运动模型
        if((imu_predict_pose_ - Eigen::Matrix4f::Identity()).norm() > 1e-6)
        {
            // 使用IMU积分得到的相对位姿变换
            step_pose = imu_predict_pose_;
            std::cout << "[IMU] Using IMU prediction for step_pose" << std::endl;
        }
        else
        {
            // 退化到运动模型（恒速模型）
            step_pose = last_pose.inverse() * current_frame_.pose;
            std::cout << "[Motion Model] Using motion model for step_pose" << std::endl;
        }
        
        // 基于step_pose预测下一帧的位姿
        predict_pose = current_frame_.pose * step_pose;
        last_pose = current_frame_.pose;

        // 匹配之后根据距离判断是否需要生成新的关键帧，如果需要，则做相应更新
        if (fabs(last_key_frame_pose(0,3) - current_frame_.pose(0,3)) + 
            fabs(last_key_frame_pose(1,3) - current_frame_.pose(1,3)) +
            fabs(last_key_frame_pose(2,3) - current_frame_.pose(2,3)) > 2.0) 
        {
            UpdateNewFrame(current_frame_);
            last_key_frame_pose = current_frame_.pose;
        }

        return current_frame_.pose;
    }

    bool FrontEnd::SetInitPose(const Eigen::Matrix4f& init_pose)
    {
        init_pose_ = init_pose;
        return true;
    }

    bool FrontEnd::SetPredictPose(const Eigen::Matrix4f& predict_pose)
    {
        predict_pose_ = predict_pose;
        return true;
    }
    
    void FrontEnd::UpdateNewFrame(const Frame& new_key_frame)
    {
        Frame key_frame = new_key_frame;
        // 这一步的目的是为了把关键帧的点云保存下来。由于用的是共享指针，所以只是直接复制了一个指针而已
        // 此时无论你放多少个关键帧在容器里面，这些关键帧点云指针都是指向的同一个点云
        key_frame.cloud_data.cloud_ptr.reset(new CloudData::CLOUD(*new_key_frame.cloud_data.cloud_ptr));
        CloudData::CLOUD_PTR transformed_cloud_ptr(new CloudData::CLOUD());

        // 更新局部地图
        local_map_frames_.push_back(key_frame);
        while (local_map_frames_.size() > 20) // 局部地图滑窗队列大小固定为20
        {
            local_map_frames_.pop_front();
        }
        local_map_ptr_.reset(new CloudData::CLOUD()); // 更新局部地图指针
        
        // 遍历滑窗
        for(size_t i = 0; i < local_map_frames_.size(); ++i)
        {
            // 恢复下采样的点云数据，参数：输入，输出，估计的姿态
            pcl::transformPointCloud(*local_map_frames_.at(i).cloud_data.cloud_ptr, *transformed_cloud_ptr, local_map_frames_.at(i).pose);
            *local_map_ptr_ += *transformed_cloud_ptr;
        }
        has_new_local_map_ = true;

        // 更新匹配的目标点云 - 使用NDT
        if (local_map_frames_.size() < 10) // 如果局部地图数量少于10个，直接设置为目标点云
        {
            ndt_ptr_.setInputTarget(local_map_ptr_);
        }
        else // 否则，先对局部地图进行下采样，再加进去
        {
            CloudData::CLOUD_PTR filtered_local_map_ptr(new CloudData::CLOUD());
            local_map_filter_.setInputCloud(local_map_ptr_);
            local_map_filter_.filter(*filtered_local_map_ptr);
            ndt_ptr_.setInputTarget(filtered_local_map_ptr);
        }
        
        // 更新全局地图
        global_map_frames_.push_back(key_frame);
        if(global_map_frames_.size() % 100 != 0)
        {
            return;
        }
        else
        {
            global_map_ptr_.reset(new CloudData::CLOUD());
            for(size_t i = 0; i < global_map_frames_.size(); ++i)
            {
                pcl::transformPointCloud(*global_map_frames_.at(i).cloud_data.cloud_ptr, *transformed_cloud_ptr, global_map_frames_.at(i).pose);
                *global_map_ptr_ += *transformed_cloud_ptr;
            }
            has_new_global_map_ = true;
        }
    }

    bool FrontEnd::GetNewLocalMap(CloudData::CLOUD_PTR& local_map_ptr)
    {
        if (has_new_local_map_)
        {
            display_filter_.setInputCloud(local_map_ptr_);
            display_filter_.filter(*local_map_ptr);
            return true;
        }
        return false;
    }

    bool FrontEnd::GetNewGlobalMap(CloudData::CLOUD_PTR& global_map_ptr)
    {
        if (has_new_global_map_)
        {
            display_filter_.setInputCloud(global_map_ptr_);
            display_filter_.filter(*global_map_ptr);
            return true;
        }
        return false;  
    }

    bool FrontEnd::GetCurrentScan(CloudData::CLOUD_PTR& current_scan_ptr)
    {
        display_filter_.setInputCloud(result_cloud_ptr_);
        display_filter_.filter(*current_scan_ptr);
        return true;
    }

    // 更新IMU数据，提取当前点云时刻与上一帧点云时刻之间的IMU数据
    void FrontEnd::UpdateIMUData(const std::deque<IMUData>& imu_data_buff, double cloud_time)
    {
        // 清空之前的IMU缓存
        imu_data_buff_.clear();
        
        // 提取两帧点云之间的IMU数据
        // 由于IMU数据可能延迟到达，我们放宽时间范围
        double time_tolerance_before = 0.1;   // 允许早0.1秒
        double time_tolerance_after = 0.3;    // 允许晚0.3秒（处理严重延迟）
        
        for(const auto& imu_data : imu_data_buff)
        {
            // 放宽时间匹配条件，容忍传感器时间不同步
            if(imu_data.time >= (last_cloud_time_ - time_tolerance_before) && 
               imu_data.time <= (cloud_time + time_tolerance_after))
            {
                imu_data_buff_.push_back(imu_data);
            }
        }
        
        // 如果有足够的IMU数据，进行积分计算位姿变换
        if(imu_data_buff_.size() > 1)
        {
            imu_predict_pose_ = IntegrateIMU(imu_data_buff_);
        }
        else
        {
            // IMU数据不足，使用单位矩阵
            imu_predict_pose_ = Eigen::Matrix4f::Identity();
        }
        
        // 更新上一帧点云时间戳
        last_cloud_time_ = cloud_time;
    }

    // IMU积分计算相对位姿变换
    Eigen::Matrix4f FrontEnd::IntegrateIMU(const std::deque<IMUData>& imu_deque)
    {
        if(imu_deque.size() < 2)
        {
            return Eigen::Matrix4f::Identity();
        }
        
        // 初始化变量
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // 速度
        Eigen::Vector3d position = Eigen::Vector3d::Zero();  // 位置
        
        // 计算相对旋转：从第一个到最后一个IMU数据的姿态变化
        Eigen::Quaterniond orientation_start(
            imu_deque.front().orientation.w,
            imu_deque.front().orientation.x,
            imu_deque.front().orientation.y,
            imu_deque.front().orientation.z
        );
        
        Eigen::Quaterniond orientation_end(
            imu_deque.back().orientation.w,
            imu_deque.back().orientation.x,
            imu_deque.back().orientation.y,
            imu_deque.back().orientation.z
        );
        
        // 计算相对旋转
        Eigen::Quaterniond orientation = orientation_start.inverse() * orientation_end;
        
        // 对IMU加速度进行积分，计算位移
        // 使用起始姿态来转换加速度
        for(size_t i = 1; i < imu_deque.size(); ++i)
        {
            const IMUData& imu_prev = imu_deque[i-1];
            const IMUData& imu_curr = imu_deque[i];
            
            double dt = imu_curr.time - imu_prev.time;
            
            // 防止时间间隔异常
            if(dt <= 0 || dt > 0.5)
            {
                continue;
            }
            
            // 获取当前IMU的姿态
            Eigen::Quaterniond q_curr(
                imu_curr.orientation.w,
                imu_curr.orientation.x,
                imu_curr.orientation.y,
                imu_curr.orientation.z
            );
            
            // 将加速度从IMU坐标系转换到世界坐标系
            Eigen::Vector3d accel_curr(
                imu_curr.linear_acceleration.x,
                imu_curr.linear_acceleration.y,
                imu_curr.linear_acceleration.z
            );
            
            // 转换到世界坐标系
            Eigen::Vector3d accel_world = q_curr * accel_curr;
            
            // 减去重力加速度（假设IMU输出包含重力）
            // KITTI数据集的IMU坐标系：z轴向上
            accel_world.z() -= 9.81;
            
            // 更新速度和位置（梯形积分）
            position += velocity * dt + 0.5 * accel_world * dt * dt;
            velocity += accel_world * dt;
        }
        
        // 构造变换矩阵
        Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
        transform.block<3,3>(0,0) = orientation.cast<float>().toRotationMatrix();
        transform.block<3,1>(0,3) = position.cast<float>();
        
        return transform;
    }
}
