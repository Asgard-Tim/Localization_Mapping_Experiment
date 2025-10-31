所有程序代码与文档均采用git进行源代码管理，现已上传至Github仓库，仓库URL地址：https://github.com/Asgard-Tim/Localization_Mapping_Experiment

## 人员分工

**组员分工总览**

| 组员               | 角色定位         | 主要职责                                                    |
| :----------------- | :--------------- | :---------------------------------------------------------- |
| **许晶华（组长）** | **算法核心开发** | 负责核心配准算法和里程计框架实现，融合IMU数据实现加速配准。 |
| **解宇辰**         | **实验结果分析** | 负责数据处理、可视化、性能评估和报告撰写。                  |
| **王俊杰**         | **数据采集测试** | 负责实车数据采集和系统集成测试。                            |

---

**各组员详细工作情况**

**许晶华：算法核心开发**

**1. 核心代码实现：**

- **任务(1) 配准算法：**
    - 使用PCL库，编写代码完成**NDT配准**，调试参数直至两帧点云能够正确对齐。
    - 基于给出的头文件与既有实现，完成**高斯牛顿优化的ICP算法 (GN-ICP)**函数接口的调用，实现基于改进ICP方法的点云配准。
- **任务(2) 前端里程计：**
    - 基于上面实现的配准方法，构建完整的**里程计框架**。
    - 在给出的**基于PCL-GN-ICP的里程计**这一ROS项目框架基础上，分别完成对于另两种方法的移植，即实现了**基于PCL-NDT的里程计**和**基于PCL-ICP的里程计**。
    - 分三个节点，在**Kitti数据包**上分别运行三种配准方式的里程计，并将其建图效果与行驶轨迹进行**可视化**，与包内原有的GNSS数据进行比照。
- **任务(5) IMU预积分：**
    - 编写代码读取IMU数据，并通过**积分计算**得到两帧点云间的初始位姿预测。
    - 将此预测位姿集成到配准代码中，作为初始变换`step_pose`，以加速和改善配准效果。

**2. 实验报告撰写：**主要负责**程序设计、程序效果展示**两个模块的报告撰写。

---

**解宇辰：实验结果分析**

**1. 数据处理评估：**

- **任务(3) 性能评估：**
    - 在已有的ROS节点基础上进行修改，将轨迹数据以**`TUM`格式**分别存于对应的txt文件中。
    - 学习并使用**evo工具**，评估不同里程计的精度（与真实轨迹对比），生成APE、RPE曲线和表格。
- **任务(4) 实车数据可视化：**
    - 在没有真值的情况下，使用evo工具对基于小车采集数据运行的里程计轨迹进行可视化。

**2. 实验报告撰写：**主要负责**程序效果展示、总结和分析**两个模块的报告撰写。

---

**王俊杰：数据采集测试**

**1. 扩展功能开发：**

- **任务(4) 实车数据采集：**
    - 负责操作小车，录制包含激光雷达数据的**ROS bag包**。
- **系统集成与测试**：
    - 将各代码模块整合，并对于整体功能进行综合测试，确保整个系统能流畅运行。

**2. 实验报告撰写：**主要负责**总结和分析**模块的报告撰写。

## 程序设计

### 任务（1）：**基于PCL与手写优化的点云配准算法实现**

本任务旨在实现并比较三种不同的点云配准算法，以完成两帧点云的空间变换估计。实验内容主要包括：

1. 使用PCL库实现NDT配准；
2. 使用PCL库实现基于SVD的ICP配准；
3. 手写实现基于高斯牛顿法的ICP配准。

三个配准算法的实现由四个程序文件组成，可分为两大模块：
1.  **应用主程序**：`ndt_test.cpp` 和 `main.cpp`，负责数据加载、算法调用、参数设置和结果可视化。
2.  **算法核心库**：`optimized_ICP_GN.h` 和 `optimized_ICP_GN.cpp`，封装了手写的高斯牛顿ICP算法。

程序的整体数据流为：**加载点云 → 预处理 → 设置初始位姿 → 执行配准 → 输出变换矩阵 → 可视化结果**。

下面将分模块依次介绍程序中涉及的类与函数，以及对于关键算法的库函数调用。

#### **1. PCL-NDT配准程序 (`ndt_test.cpp`)**

此程序展示了使用PCL库完成NDT配准的完整流程。

![NDT算法流程](images/2.png)

- **主要模块与流程**：
    1. **数据加载模块**：使用`pcl::io::loadPCDFile`函数分别加载目标点云（`room_scan1.pcd`）和源点云（`room_scan2.pcd`），并在点云读取过程中加入防错机制与交互提示。
    
       ```c++
       cl::PointCloud<pcl::PointXYZ>::Ptr target_cloud(new pcl::PointCloud<pcl::PointXYZ>);
       if (pcl::io::loadPCDFile<pcl::PointXYZ>("../data/room_scan1.pcd", *target_cloud) == -1)
       {
           PCL_ERROR("Could not find pcd \n");
           return (-1);
       }
       std::cout << "load " << target_cloud->size() << " data points from target_cloud" << endl;
       
       pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud(new pcl::PointCloud<pcl::PointXYZ>);
       if (pcl::io::loadPCDFile<pcl::PointXYZ>("../data/room_scan2.pcd", *source_cloud) == -1)
       {
           PCL_ERROR("Could not find pcd \n");
           return (-1);
       }
       std::cout << "load " << source_cloud->size() << " data points from source_cloud" << endl;
       ```
    
    2. **点云预处理模块**：使用`pcl::ApproximateVoxelGrid`滤波器对源点云进行下采样，减少点云数量，提高后续配准速度。体素尺寸设置为`0.3m`。
    
       ```c++
       pcl::PointCloud<pcl::PointXYZ>::Ptr filter_cloud(new pcl::PointCloud<pcl::PointXYZ>);
       pcl::ApproximateVoxelGrid<pcl::PointXYZ> approximate_voxel_filter;
       approximate_voxel_filter.setLeafSize(0.3, 0.3, 0.3);
       approximate_voxel_filter.setInputCloud(source_cloud);
       approximate_voxel_filter.filter(*filter_cloud);
       std::cout << "Filter cloud contain " << filter_cloud->size() << "data points from source_cloud" << endl;
       ```
    
    3. **初始变换猜测**：通过`Eigen::AngleAxisf`和`Eigen::Translation3f`定义了一个初始变换矩阵`init_guss`，为配准算法提供一个较好的起始点，加速收敛。
    
       ```c++
       Eigen::AngleAxisf init_rotation(0.69, Eigen::Vector3f::UnitZ());
       Eigen::Translation3f init_translasition(1.0, 0, 0);
       Eigen::Matrix4f init_guss = (init_translasition * init_rotation).matrix();
       
       pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud(new pcl::PointCloud<pcl::PointXYZ>);
       ```
    
    4. **NDT配准核心模块**：
       - **类**：`pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>`
       - **关键函数与参数**：
           - `setInputSource` / `setInputTarget`: 设置待配准的源点云和目标点云。
           - `setTransformationEpsilon`: 设置变换增量收敛阈值。
           - `setResolution`: 设置NDT网格的分辨率，此为NDT特有参数，影响精度与速度。
           - `setMaximumIterations`: 设置最大迭代次数。
           - `align`: 执行配准，输出配准后的点云及初始猜测`init_guss`。
    
       ```c++
       pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
       ndt.setInputCloud(filter_cloud);
       ndt.setInputTarget(target_cloud);
       ndt.setTransformationEpsilon(0.05);
       ndt.setResolution(0.05);
       ndt.setMaximumIterations(50);
       ndt.align(*output_cloud, init_guss);
       
       std::cout << "Normal Distributions Transform has converged: " << ndt.hasConverged()
                 << " score: " << ndt.getFitnessScore() << std::endl;
       std::cout << "Transformation Matrix:\n" << ndt.getFinalTransformation() << std::endl;
       
       pcl::transformPointCloud(*source_cloud, *output_cloud, ndt.getFinalTransformation());
       ```
    
       可以看到，在通过NDT点云配准算法得到坐标变换矩阵后，还通过`transformPointCLoud`函数，利用坐标变化矩阵将源点云转换至目标点云的坐标系中，便于后续的结果可视化。
    
    5. **结果输出与可视化模块**：输出配准是否收敛、匹配得分和最终变换矩阵。使用`pcl::visualization::PCLVisualizer`将目标点云（红色）和配准后的源点云（绿色）在同一窗口可视化。
    
       ```c++
       pcl::visualization::PCLVisualizer::Ptr viewer_final(new pcl::visualization::PCLVisualizer("3D viewer"));
       viewer_final->setBackgroundColor(0, 0, 0);
       
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> target_color(target_cloud, 255, 0, 0);
       viewer_final->addPointCloud<pcl::PointXYZ>(target_cloud, target_color, "target_cloud");
       viewer_final->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "target_cloud");
       
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> output_color(output_cloud, 0, 255, 0);
       viewer_final->addPointCloud<pcl::PointXYZ>(output_cloud, output_color, "output_cloud");
       viewer_final->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "output_cloud");
       viewer_final->addCoordinateSystem(1.0, "global");
       viewer_final->initCameraParameters();
       ```

#### **2. 高斯牛顿ICP配准算法手写实现 (`optimized_ICP_GN.h` & `optimized_ICP_GN.cpp`)**

此部分为手写的ICP算法，采用高斯牛顿法进行优化，是本次实验的核心算法实现。该方法的核心在于，将点云配准问题转化为一个非线性最小二乘问题，通过迭代优化求解最优位姿变换。高斯牛顿法通过近似二阶导数（Hessian矩阵）来避免直接计算二阶导，提高了计算效率。

- **类设计：`OptimizedICPGN`**
  
    该部分在头文件`optimized_ICP_GN.h` 中给出定义：
    
    ```c++
    class OptimizedICPGN
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW; // eigen自动内存对齐
    
        OptimizedICPGN();
    
        bool SetTargetCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &target_cloud_ptr);
    
        bool Match(const pcl::PointCloud<pcl::PointXYZ>::Ptr &source_cloud_ptr,
                   const Eigen::Matrix4f &predict_pose,
                   pcl::PointCloud<pcl::PointXYZ>::Ptr &transformed_source_cloud_ptr,
                   Eigen::Matrix4f &result_pose);
    
        float GetFitnessScore(float max_range = std::numeric_limits<float>::max()) const;
    
        void SetMaxIterations(unsigned int iter);
    
        /*!
         * 设置最大对应点距离
         * note：该参数对于ICP的精度影响较大
         * @param max_correspond_distance
         */
        void SetMaxCorrespondDistance(float max_correspond_distance);
    
        /*!
         * 设置增量变换矩阵收敛的条件
         * @brief 当求解的增量小于该条件时说明ICP迭代收敛
         * @param transformation_epsilon
         */
        void SetTransformationEpsilon(float transformation_epsilon);
    
        bool HasConverged() const;
    
    private:
        unsigned int max_iterations_{};
        float max_correspond_distance_{}, transformation_epsilon_{};
    
        bool has_converge_ = false;
    
        pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud_ptr_ = nullptr;
        pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud_ptr_ = nullptr;
        Eigen::Matrix4f final_transformation_;
    
        pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_flann_ptr_ = nullptr; // In order to search
    };
    ```
    
    - **成员变量**：
        - `target_cloud_ptr_`, `source_cloud_ptr_`: 存储目标与源点云。
        - `kdtree_flann_ptr_`: PCL的KD树，用于快速最近邻搜索。
        - `max_iterations_`, `max_correspond_distance_`, `transformation_epsilon_`: 算法控制参数。
        - `final_transformation_`, `has_converge_`: 存储配准结果和状态。
    - **公有成员函数**：
        - `SetTargetCloud`: 设置目标点云并构建KD树。
        - `Match`: **配准核心函数**，执行高斯牛顿迭代。
        - `GetFitnessScore`: 计算配准误差，通过计算所有有效对应点距离的均值来评估配准质量，**该值越小，说明配准精度越高**。
        - `SetMaxIterations`, `SetMaxCorrespondDistance`, `SetTransformationEpsilon`: 设置算法参数。
    
- **核心算法流程 (`Match`函数)**：
  
    ![ICP算法流程](images/1.png)
    
    1.  **初始化**：将预测位姿`predict_pose`作为迭代初始值`T`。
    
        ```c++
        Eigen::Matrix4f T = predict_pose;
        ```
    
    2.  **迭代循环**：
        a. **变换点云**：使用当前位姿`T`将源点云变换到目标坐标系。
    
        ```c++
         pcl::transformPointCloud(*source_cloud_ptr, *transformed_cloud, T);
        ```
    
        b. **构建损失函数**：对于变换后的每一个点，在目标点云中通过KD树搜索其最近邻点。
    
        ```c++
        const pcl::PointXYZ &transformed_point = transformed_cloud->at(j);
        std::vector<float> resultant_distances;
        std::vector<int> indices;
        // 在目标点云中搜索距离当前点最近的一个点
        kdtree_flann_ptr_->nearestKSearch(transformed_point, 1, indices, resultant_distances);
        
        // 舍弃那些最近点,但是距离大于最大对应点对距离
        if (resultant_distances.front() > max_correspond_distance_) {
            continue;
        }
        ```
    
        c. **计算误差**：`error = transformed_point - nearest_point`。
    
        d. **构建雅可比矩阵**：
    
           - 平移部分的雅可比：`J_trans = I` (3x3单位矩阵)。
    
           - 旋转部分的雅可比：`J_rot = -T_{rot} * [point]_{×}`。该部分通过李代数扰动模型得出，其中`[point]_{×}`是源点坐标的反对称矩阵，由`Hat()`函数生成。`T_rot`是当前变换矩阵的旋转部分，将残差投射到同一坐标系。
    
          > `Hat`函数：位于头文件`common.h`中，将三维向量转换为反对称矩阵，用于李代数运算。
    
        ```c++
        Eigen::Matrix<float, 3, 6> Jacobian = Eigen::Matrix<float, 3, 6>::Zero(); // 3x6
        // 构建雅克比矩阵
        Jacobian.leftCols(3) = Eigen::Matrix3f::Identity();
        Jacobian.rightCols(3) = -T.block<3, 3>(0, 0) * Hat(origin_point_eigen);
        ```
    
        e. **构建海森矩阵**：
    
        ```c++
        // 构建海森矩阵
        Hessian += Jacobian.transpose() * Jacobian;
        B += -Jacobian.transpose() * error;
        ```
    
        f. **求解增量**：根据高斯牛顿法，构建增量方程`Hessian * delta_x = B`，并通过对该方程进行移项处理计算位姿增量`delta_x = Hessian.inverse() * B`。`delta_x`的前三维为平移增量，后三维为旋转增量（李代数）。
    
        g. **更新位姿**：
    
           - 平移更新：`T(0:3, 3) += delta_x(0:3)`。
    
           - 旋转更新：`T(0:3, 0:3) *= SO3Exp(delta_x(3:6)).matrix()`。其中`SO3Exp`函数将李代数向量转换为旋转矩阵（李群）。
    
          > `SO3Exp`函数：位于头文件`common.h`中，实现李代数的指数映射，将李代数向量转换为对应的旋转矩阵。
    
        h. **收敛判断**：如果位姿增量的范数小于阈值`transformation_epsilon_`，则判定为收敛，提前终止循环。
    
        ```c++
        if (delta_x.norm() < transformation_epsilon_) {
            has_converge_ = true;
            break;
        }
        ```

#### **3. 多算法对比主程序 (`main.cpp`)**

此程序调用手写的高斯牛顿ICP方法（GN-ICP）与PCL库内置的ICP的点云配准方法，实现了两帧点云间的坐标变换矩阵的计算，并对二者的配准效果进行指标计算与可视化，用于对比两种算法的性能。

> **两种ICP方法的主要区别**：
>
> - **优化方法**：手写版使用**高斯牛顿法**，需要计算雅可比矩阵和近似海森矩阵；PCL版使用**SVD分解**，直接求解最优刚体变换。这是两者最根本的差异。
> - **预处理**：手写ICP在`Match`函数内部通过`max_correspond_distance_`参数进行点对过滤，而PCL-ICP在其`align`函数内部实现类似逻辑。

- **主要模块与流程**：
  
    1. **数据加载**：与NDT程序类似，但角色互换，`room_scan2.pcd`作为目标点云，`room_scan1.pcd`作为源点云。
    
       ```c++
       pcl::io::loadPCDFile("../data/room_scan2.pcd", *cloud_target_ptr);
       pcl::io::loadPCDFile("../data/room_scan1.pcd", *cloud_source_ptr);
       ```
    
    2. **初始位姿设置**：使用一个给定的、较为精确的初始变换矩阵`T_predict`。
    
       ```c++
       Eigen::Matrix4f T_predict, T_final;
       T_predict.setIdentity();
       T_predict << 0.765, 0.643, -0.027, -1.472,
           -0.6, 0.765, -0.023, 1.3,
           0.006, 0.035, 0.999, -0.1,
           0, 0, 0, 1;
       ```
    
    3. **手写高斯牛顿ICP配准**：
       - 实例化`OptimizedICPGN`类。
       - 设置参数（最大对应点距离、迭代次数、收敛阈值）。
       - 调用`Match`函数执行配准，并输出结果和误差。
    
       ```c++
       OptimizedICPGN icp_opt;
       icp_opt.SetTargetCloud(cloud_target_ptr);  // 设置目标点云
       icp_opt.SetMaxCorrespondDistance(0.3);      // 设置最大对应点距离
       icp_opt.SetMaxIterations(30);                // 设置最大迭代次数
       icp_opt.SetTransformationEpsilon(1e-4);     // 设置变换收敛阈值
       Eigen::Matrix4f result_pose;
       icp_opt.Match(cloud_source_ptr, T_predict, cloud_source_opti_transformed_ptr, result_pose);
       std::cout << "\n============== Optimized ICP =================" << std::endl;
       std::cout << "T final: \n" 
                 << result_pose << std::endl;
       std::cout << "fitness score: " << icp_opt.GetFitnessScore() << std::endl; 
       ```
    
    4. **PCL-SVD-ICP配准**：
       - **类**：`pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>`
       - **关键函数与参数**：
           - `setInputSource` / `setInputTarget`：设置源点云/目标点云。
           - `setMaxCorrespondenceDistance`：设置最大对应点距离。
           - `setMaximumIterations`：设置最大迭代次数。
           - `setTransformationEpsilon`：设置变换收敛阈值。
           - `align`: 执行配准。
    
       ```c++
       pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp_svd;
       icp_svd.setInputTarget(cloud_target_ptr);
       icp_svd.setInputSource(cloud_source_ptr);
       icp_svd.setMaxCorrespondenceDistance(0.3);
       icp_svd.setMaximumIterations(30);
       icp_svd.setEuclideanFitnessEpsilon(1e-4);
       icp_svd.setTransformationEpsilon(1e-4);
       icp_svd.align(*cloud_source_svd_transformed_ptr, T_predict);
       std::cout << "\n============== SVD ICP =================" << std::endl;
       std::cout << "T final: \n"
                 << icp_svd.getFinalTransformation() << std::endl;
       std::cout << "fitness score: " << icp_svd.getFitnessScore() << std::endl;
       ```
    
    5. **对比可视化模块**：使用`PCLVisualizer`创建双视口，左侧显示手写ICP结果（源点云红色，目标点云蓝色），右侧显示PCL-ICP结果（源点云绿色，目标点云蓝色），便于直观对比。
    
       ```c++
       // 可视化
       boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer(new pcl::visualization::PCLVisualizer("viewer"));
       viewer->initCameraParameters();
       
       int v1(0);
       int v2(1);
       viewer->createViewPort(0.0, 0.0, 0.5, 1.0, v1);
       viewer->setBackgroundColor(0, 0, 0, v1);
       viewer->addText("Optimized ICP", 10, 10, "optimized icp", v1);
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> source_opti_color(
           cloud_source_opti_transformed_ptr, 255, 0, 0);
       viewer->addPointCloud<pcl::PointXYZ>(cloud_source_opti_transformed_ptr, source_opti_color, "source opti cloud", v1);
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> target_color_0(cloud_target_ptr, 0, 0, 255);
       viewer->addPointCloud<pcl::PointXYZ>(cloud_target_ptr, target_color_0, "target cloud1", v1);
       
       viewer->createViewPort(0.5, 0.0, 1.0, 1.0, v2);
       viewer->setBackgroundColor(0.0, 0.0, 0.0, v2);
       viewer->addText("SVD ICP", 10, 10, "svd icp", v2);
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> target_color_1(cloud_target_ptr, 0, 0, 255);
       viewer->addPointCloud<pcl::PointXYZ>(cloud_target_ptr, target_color_1, "target cloud2", v2);
       pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> source_svd_color(cloud_source_svd_transformed_ptr,0, 255, 0);
       viewer->addPointCloud<pcl::PointXYZ>(cloud_source_svd_transformed_ptr, source_svd_color, "source svd cloud", v2);
       
       viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "source opti cloud");
       viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "source svd cloud");
       viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "target cloud1");
       viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "target cloud2");
       viewer->addCoordinateSystem(1.0);
       
       viewer->setCameraPosition(0, 0, 20, 0, 10, 10, v1);
       viewer->setCameraPosition(0, 0, 20, 0, 10, 10, v2);
       
       viewer->spin();
       ```

### 任务（2）：**基于KITTI数据集的激光里程计实现**

本任务旨在构建一个完整、模块化的激光里程计系统，并基于KITTI数据集，分别集成**手写高斯牛顿ICP（GN-ICP）**、**PCL-SVD-ICP**和**PCL-NDT**三种配准算法作为前端核心。

框架要结合需求和配置环境针对性地设计。此处我们的环境就是ROS系统，而需求就是从我们从bag文件中接收各传感器信息和标定信息，以供算法使用，在算法运算完成以后把结果发送出去。因此，该激光里程计系统采用经典的**ROS节点**架构，设计上遵循**高内聚、低耦合**的原则，将数据接收、数据处理、算法核心、结果发布等功能模块化。

值得注意的是，由于后续需要将三种配准算法得到的里程计运行及建图效果分别与实际GNSS的里程进行比照，所以在具体实现时将三种配准方法分成三个不同的ROS项目与节点分别运行，但三个项目共享同一套程序架构，只是在配准方式的实现上有所区分。

![里程计工程代码结构（以NDT里程计为例）](images/8.png)

下面将分模块依次介绍程序中涉及的类与函数，以及对于关键算法的库函数调用。

#### **1. 主节点模块 (`front_end_node.cpp`)**

这是系统的**调度中心**，负责初始化、传感器数据同步、流程控制与结果保存。

- **主要功能**：
    1. **初始化**：初始化ROS节点与Glog日志。
    
       ```c++
       google::InitGoogleLogging(argv[0]); // 初始化日志函数 ，接受一个char*类型的参数也就是argv[0]
       FLAGS_log_dir = WORK_SPACE_PATH + "/Log"; // FLAGS_log_dir 设置日志输出目录
       FLAGS_alsologtostderr = 1; // 是否将所有日志输出到文件 这里选择是
       
       // 初始化ros节点与句柄
       ros::init(argc, argv, "front_end_node");
       ros::NodeHandle nh;
       ```
    
    2. **传感器订阅**：创建点云、IMU、GNSS的订阅器，并监听IMU到Lidar的坐标变换。
    
       在编写订阅接口之前，我们需要通过命令`rosbag info data.bag`查看Kitti数据包到底在运行过程中发布了哪些话题：
    
       ![Kitti数据包详情](images/49.png)
    
       此外，对于坐标变换而言，由于其只是作为节点存在于bag中，而并不以话题的形式发布出来，因此我们需要在播放rosbag的同时，在新终端中运行命令`rosrun tf view_frames`，查看各节点之间的关系脉络：
    
       ![Kitti数据包节点关系图](images/57.png)
    
       基于这些信息，可以编写如下订阅代码：
    
       ```c++
       // 三个订阅消息：点云、imu、GNSS
       std::shared_ptr<CloudSubscriber> cloud_sub_ptr = std::make_shared<CloudSubscriber>(nh, "/kitti/velo/pointcloud", 100000);
       std::shared_ptr<IMUSubscriber> imu_sub_ptr = std::make_shared<IMUSubscriber>(nh, "/kitti/oxts/imu", 1000000);
       std::shared_ptr<GNSSSubscriber> gnss_sub_ptr = std::make_shared<GNSSSubscriber>(nh, "/kitti/oxts/gps/fix", 1000000);
       
       // imu 到 lidar 的坐标变换
       std::shared_ptr<TFListener> imu_to_lidar_ptr = std::make_shared<TFListener>(nh, "velo_link", "imu_link");
       ```
    
       可以看到，为使得主程序的逻辑更加清晰简洁、便于维护，上述的程序实际上是基于已有的对信息订阅的封装类（如`CloudSubscriber`，，在其内部完成消息回调和数据解析）实现的，而主节点只需调用该类的`ParseData`方法即可从数据队列中获取解析好的数据。
    
       此处以订阅GNSS信息（ (`gnss_subscriber.hpp` & `gnss_subscriber.cpp`）为例对具体封装进行简单介绍：
    
       首先在头文件中给出类的声明：
    
       ```c++
       class GNSSSubscriber
       {
       public:
           GNSSSubscriber(ros::NodeHandle& nh, std::string topic_name, size_t buff_size);
           GNSSSubscriber() = default;
           void ParseData(std::deque<GNSSData>& deque_gnss_data);
       
       private:
           void msg_callback(const sensor_msgs::NavSatFixConstPtr& nav_sat_fix_ptr); // 声明订阅GNSS信息回调函数
       
       private:
           ros::NodeHandle nh_;
           ros::Subscriber subscriber_;
       
           std::deque<GNSSData> new_gnss_data_;
       };
       ```
    
       其中`msg_callback` 就是它的callback函数，也就是接收和处理信息的地方，它在源文件中的实现如下：
    
       ```c++
       void GNSSSubscriber::msg_callback(const sensor_msgs::NavSatFixConstPtr& nav_sat_fix_ptr) // 取出bag包记录gnss的各种数据信息存在一个类的对象中gnss_data中
       {
           GNSSData gnss_data;
           gnss_data.time = nav_sat_fix_ptr->header.stamp.toSec();
           gnss_data.latitude = nav_sat_fix_ptr->latitude;
           gnss_data.longitude = nav_sat_fix_ptr->longitude;
           gnss_data.altitude = nav_sat_fix_ptr->altitude;
           gnss_data.status = nav_sat_fix_ptr->status.status;
           gnss_data.service = nav_sat_fix_ptr->status.service;
       
           new_gnss_data_.push_back(gnss_data); // 将一次回调时间内对应的数据其存入队列new_gnss_data_中
       }
       ```
    
       经过这样的改造，我们在node文件中使用该项服务时，只需要完成类对象定义和取数据两步，这样node文件中代码量就会大大减少，使程序更清晰。
    
    3. **消息发布**：创建当前帧点云、局部地图、全局地图、激光里程计、GNSS里程计（作为真值参考）的发布器。
    
       ```c++
       // 五个发布消息：点云、局部地图、全局地图、激光里程计、GNSS里程计(作为真值)
       std::shared_ptr<CloudPublisher> cloud_pub_ptr = std::make_shared<CloudPublisher>(nh, "current_scan", 100, "world");
       std::shared_ptr<CloudPublisher> local_map_pub_ptr = std::make_shared<CloudPublisher>(nh, "local_map", 100, "world");
       std::shared_ptr<CloudPublisher> global_map_pub_ptr = std::make_shared<CloudPublisher>(nh, "global_map", 100, "world");
       std::shared_ptr<OdometryPublisher> laser_odom_pub_ptr = std::make_shared<OdometryPublisher>(nh, "laser_odom", "world", "lidar", 100);
       std::shared_ptr<OdometryPublisher> gnss_pub_ptr = std::make_shared<OdometryPublisher>(nh, "gnss", "world", "lidar", 100);
       
       // 获取当前帧点云和局部地图并发布(都是下采样)
       front_end_ptr->GetCurrentScan(current_scan_ptr);
       cloud_pub_ptr->Publish(current_scan_ptr);
       if (front_end_ptr->GetNewLocalMap(local_map_ptr))
       {
           local_map_pub_ptr->Publish(local_map_ptr);
       }
       
       // 实时发布全局地图并保存
       global_map_save_count++;
       if (front_end_ptr->GetNewGlobalMap(global_map_ptr)) 
       {
           global_map_pub_ptr->Publish(global_map_ptr);
       }
       ```
    
    4. **数据同步与处理循环**：
    
       - **缓冲区机制**：由于两帧之间的点云配准运算涉及到迭代循环，这往往会导致算法的处理时间比较长，特别是GN-ICP方法，而这可能会使得运算过程超出了传感器信息的发送周期。此时如果采用常规的缓冲区读取方式，未被接收的数据会被放在每个 subscriber 对应的缓冲区中，等当前融合步骤处理完之后，下次ROS系统从缓冲区中读取数据的时候，会先把GNSS的数据读完，然后再读LiDAR的数据，这就导致，随着ROSbag的播放，当程序再一次进入 lidar_callback 函数时，使用的 gnss_data 已经不是和这个 lidar_data 同一时刻的数据了，而是它后面时刻的数据。
         为了解决这一问题，办法也很简单，就是我们不用单个变量来存储数据，而是用容器。系统为每个传感器维护一个数据队列（`deque`），在信息解析完之后，会将信息放入一个`deque`容器中。这样算法再使用数据的时候，应该从容器中去找。只不过找的时候要注意，多个传感器产生了多
         个容器，往算法模块里输入的时候，应该按照各容器第一个数据的时间戳，把最早的那个输入送进去（当点云、IMU、GNSS数据时间差在±0.05秒内时，视为同步数据），循环这个过程，直到所有容器数据送完为止。
    
         显然这样的缓冲方式对于计算机的运存性能有一定要求，因此在实际程序运行中，为配合运行环境限制，可以适当对ROSbag播放进行慢放处理（参考倍率：0.5），从而在缓存与程序性能间实现平衡。
    
         ```c++
         // 提取第一个数据
         CloudData cloud_data = cloud_data_buff.front();
         IMUData imu_data = imu_data_buff.front();
         GNSSData gnss_data = gnss_data_buff.front();
         
         // 保证点云数据与imu、gnss数据时间同步
         double d_time = cloud_data.time - imu_data.time;
         if (d_time < -0.05)
         {
             cloud_data_buff.pop_front();
         }
         else if (d_time > 0.05)
         {
             imu_data_buff.pop_front();
             gnss_data_buff.pop_front();
         }
         else
         {
             // pop出读取的传感器数据
             cloud_data_buff.pop_front();
             imu_data_buff.pop_front();
             gnss_data_buff.pop_front();
         }
         ```
    
       - **GNSS/IMU融合真值**：将GNSS提供的全局位置与IMU提供的姿态融合，并通过`imu_to_lidar`变换矩阵转换到激光雷达坐标系，生成**GNSS里程计**作为评估激光里程计的参考真值。
    
         ```c++
         Eigen::Matrix4f odometry_matrix = Eigen::Matrix4f::Identity();
         // 初始化gnss数据
         if (!gnss_origin_position_inited) 
         {
             gnss_data.InitOriginPosition();
             gnss_origin_position_inited = true;
         }
         // GNSS里程计位姿更新  使用GNSS(平移)数据和IMU(旋转)数据
         gnss_data.UpdataXYZ();
         odometry_matrix(0,3) = gnss_data.local_E;
         odometry_matrix(1,3) = gnss_data.local_N;
         odometry_matrix(2,3) = gnss_data.local_U;
         odometry_matrix.block<3,3>(0,0) = imu_data.GetOrientationMatrix();
         // lidar在世界坐标系下的位姿
         odometry_matrix *= imu_to_lidar.inverse();
         gnss_pub_ptr->Publish(odometry_matrix); // 发布真值轨迹位姿
         ```
    
       - **前端调用**：将同步后的点云数据送入`FrontEnd`类进行位姿解算。
    
         ```c++
         // 前端里程计初始化
         if (!front_end_pose_inited)
         {
             front_end_pose_inited = true;
             front_end_ptr->SetInitPose(odometry_matrix);
         }
         // 更新预测位姿作为当前估计位姿
         // front_end_ptr->SetPredictPose(odometry_matrix);
         Eigen::Matrix4f laser_matrix = front_end_ptr->Update(cloud_data);
         laser_odom_pub_ptr->Publish(laser_matrix); // 发布激光里程计
         ```

#### **2. 前端里程计核心模块 (`front_end.cpp`)**

`FrontEnd`类是激光里程计的**算法核心**，封装了配准、建图与关键帧管理。

该类在头文件`front_end.hpp` 中给出定义：

```c++
namespace lio_gn_icp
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

        bool GetNewLocalMap(CloudData::CLOUD_PTR& local_map_ptr);
        bool GetNewGlobalMap(CloudData::CLOUD_PTR& global_map_ptr);
        bool GetCurrentScan(CloudData::CLOUD_PTR& current_scan_ptr);

    private:
        void UpdateNewFrame(const Frame& new_key_frame);

    private:
        // 变量
        pcl::VoxelGrid<CloudData::POINT> cloud_filter_;
        pcl::VoxelGrid<CloudData::POINT> local_map_filter_;
        pcl::VoxelGrid<CloudData::POINT> display_filter_;
        // pcl::NormalDistributionsTransform<CloudData::POINT, CloudData::POINT>::Ptr ndt_ptr_;
        // pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        OptimizedICPGN icp_opti;
        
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
    };
}
```

- **关键数据结构 `Frame`**：
    - 包含点云数据（`cloud_data`）和该帧的位姿（`pose`）。

- **核心成员变量**：
    - `local_map_frames_`, `global_map_frames_`：用于存储关键帧的滑动窗口和全局关键帧队列。
    - `local_map_ptr_`, `global_map_ptr_`：局部地图和全局地图的点云。
    - `current_frame_`：当前处理的帧。
    - **配准算法对象**：根据实现版本不同，分别为`icp_opti`（手写GN-ICP）、`icp`（PCL-ICP）或`ndt_ptr_`（PCL-NDT），而不同的配准算法所需设置的参数也略有不同，在任务（1）中已进行简单介绍，此处不再赘述。

- **核心成员函数 `Update`**：
    1. **点云预处理**：剔除NaN点，并使用体素网格滤波器（`cloud_filter_`， leafSize=1.5m）进行下采样，极大提升后续配准速度。
    
       ```c++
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
       ```
    
    2. **初始化**：若局部地图为空，将当前帧设为第一关键帧。
    
       ```c++
       // 局部地图容器中没有关键帧，代表是第一帧数据
       // 此时把当前帧数据作为第一帧，并更新局部地图容器和全局地图容器
       if(local_map_frames_.size() == 0)
       {
           current_frame_.pose = init_pose_;
           UpdateNewFrame(current_frame_);
           return current_frame_.pose;
       }
       ```
    
    3. **配准**：
       - **预测位姿**：由于点云匹配对位姿的预测值比较敏感，所以在载体运动时，最好不用上一
         帧的位姿作为这一帧的预测值，可以使用IMU预测，也可以使用运动模型预测。此处采用运动模型预测，在任务（5）中将给出利用实时IMU数据进行预测的实现。
    
         运动模型预测的基本方法是，使用一个简单的**运动模型**，根据上一帧位姿（`last_pose`）和当前帧位姿（`current_frame_.pose`）计算相对运动（`step_pose`），并预测当前帧的位姿（`predict_pose`）：
    
         ```c++
         // 此处采用运动模型来做位姿预测更新相邻两帧的相对运动
         step_pose = last_pose.inverse() * current_frame_.pose;
         predict_pose = current_frame_.pose * step_pose;
         last_pose = current_frame_.pose;
         ```
    
       - **执行配准**：调用集成的配准算法（GN-ICP/SVD-ICP/NDT），以预测位姿为初始值，与局部地图进行配准，得到精确的当前帧位姿。
    
         ```c++
         // 不是第一帧，就正常匹配
         icp_opti.Match(filtered_cloud_ptr,predict_pose,result_cloud_ptr_,current_frame_.pose);
         std::cout<<"fitness score:"<<icp_opti.GetFitnessScore()<<std::endl;
         ```
    
    4. **关键帧判断**：为减少地图数据冗余，进一步平很京都与计算效率，在实际运算过程中，我们并非将每一帧都加入地图，而是实时计算当前帧与上一个关键帧的平移量，若超过阈值（2.0米），则将其作为新的**关键帧**，并调用`UpdateNewFrame`更新地图。
    
       ```c++
       // 匹配之后根据距离判断是否需要生成新的关键帧，如果需要，则做相应更新
       if (fabs(last_key_frame_pose(0,3) - current_frame_.pose(0,3)) + 
           fabs(last_key_frame_pose(1,3) - current_frame_.pose(1,3)) +
           fabs(last_key_frame_pose(2,3) - current_frame_.pose(2,3)) > 2.0) 
       {
           UpdateNewFrame(current_frame_);
           last_key_frame_pose = current_frame_.pose;
       }
       ```
    
- **地图管理函数 `UpdateNewFrame`**：
  
    1. **局部地图（滑窗）更新**：维护一个固定大小（20帧）的关键帧滑动窗口。将窗口内所有关键帧点云变换到世界坐标系并拼接，构成局部地图。为防止因地图无限增长导致的配准速度下降，仅保留最近的一系列关键帧来构建局部地图，以控制计算规模。
    
       ```c++
       Frame key_frame = new_key_frame;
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
       ```
    
    2. **目标点云设置**：为避免局部地图过大，当关键帧数量≥10时，对局部地图进行下采样（`local_map_filter_.setLeafSize(1.0f,1.0f,1.0f)`）后再设置为配准的目标点云。
    
       ```c++
       // 更新匹配的目标点云
       if (local_map_frames_.size() < 10) // 如果局部地图数量少于10个，直接设置为目标点云
       {
           icp_opti.SetTargetCloud(local_map_ptr_);
       }
       else // 否则，先对局部地图进行下采样，再加进去
       {
           CloudData::CLOUD_PTR filtered_local_map_ptr(new CloudData::CLOUD());
           local_map_filter_.setInputCloud(local_map_ptr_);
           local_map_filter_.filter(*filtered_local_map_ptr);
           icp_opti.SetTargetCloud(filtered_local_map_ptr);
       }
       ```
    
    3. **全局地图更新**：每100个关键帧更新一次全局地图，用于可视化。
    
       ```c++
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
       ```

### 任务（3）：**激光里程计的轨迹保存与评估**

为实现里程计轨迹的保存与进一步的评估和对不同配准方法的对比，本任务在任务（2）的基础上，增加了一个数据记录子系统，在里程计解算的同时，同步地将关键数据保存到本地。虽然轨迹记录代码嵌入在主循环中，但其功能逻辑独立，形成一个清晰的功能模块。该模块实现了**ROS节点内实时轨迹记录**、**TUM标准格式输出**以及**与EVO评估工具的对接准备**，为后续的离线评估提供便利（利用EVO工具评估的指令与过程及评估结果将在效果展示部分进行阐述）。

**设计目标**：

1. **无侵入性**：轨迹记录功能不影响原有的里程计计算和实时发布流程。

2. **标准化**：采用SLAM领域通用的**TUM格式**保存轨迹，确保与主流评估工具（如EVO）的兼容性，也可被其他任何支持该格式的SLAM研究或评估工具读取，具备了良好的**可扩展性和通用性**。

   > **TUM轨迹格式**：
   >
   > - **定义**：`timestamp tx ty tz qx qy qz qw`。
   > - **优势**：包含时间戳，便于轨迹对齐；使用四元数表示旋转，无奇异性问题。是EVO等工具直接支持的格式。

3. **完整性**：同时记录**激光里程计轨迹**和**GNSS/IMU融合轨迹（作为真值）**，便于进行绝对轨迹误差（ATE）和相对轨迹误差（RPE）的对比分析。

轨迹记录模块完全实现在 `front_end_node.cpp` 主循环中，是其核心功能之一。通过此模块，我们能够准确回答“哪种配准算法在本数据集上表现更好？”这一问题，使得整个项目形成了一个从算法实现、系统集成到性能评估的完整闭环。该模块的成功实现，为整个激光里程计项目增加了至关重要的**量化评估能力**：

1.  **功能实现**：在原有的实时里程计系统中，无缝集成了一个高效、标准的轨迹记录子系统，能同步保存激光估计轨迹和GNSS真值轨迹。
2.  **价值**：它将里程计的性能评估从主观的RViz可视化，**提升到了客观的、可量化的指标分析（ATE, RPE）**，为科学地比较和优化不同配准算法（手写GN-ICP, PCL-ICP, PCL-NDT）提供了坚实的数据基础。
3.  **工程实践**：该设计体现了良好的软件工程实践，包括目录管理、文件操作、数据格式标准化等，保证了实验的可重复性和结果的可信度。

接下来将详细阐述该模块的程序设计与实现细节。

- **初始化阶段**：
  
    ```cpp
    // ==================== 创建保存轨迹和地图的目录 ====================
    std::string output_dir = "saved_data_gn_icp";
    std::string command = "mkdir -p " + output_dir;
    system(command.c_str());
    ROS_INFO("Data save directory: %s", output_dir.c_str());
    
    // 打开轨迹保存文件 (TUM格式)
    std::ofstream laser_traj_file(output_dir + "/laser_odometry_trajectory.txt");
    std::ofstream gnss_traj_file(output_dir + "/gnss_trajectory.txt");
    
    // 写入TUM格式头部
    laser_traj_file << "# timestamp tx ty tz qx qy qz qw" << std::endl;
    gnss_traj_file << "# timestamp tx ty tz qx qy qz qw" << std::endl;
    
    // 全局地图保存计数
    int global_map_save_count = 0;
    const int GLOBAL_MAP_SAVE_INTERVAL = 10;  // 每10帧保存一次全局地图
    
    // ====================================================================
    ```
    - **功能**：在程序启动时，创建用于存储本次运行数据的专属目录（`saved_data_{算法名}`，注意保存在主文件夹下的.ros目录中）。通过更改 `output_dir` 的命名（`saved_data_gn_icp`, `saved_data_icp`, `saved_data_ndt`），系统自动为不同配准算法生成独立的轨迹文件，避免了不同次实验数据之间的覆盖与混淆。
    - **文件对象**：创建并打开两个文件流对象 `laser_traj_file` 和 `gnss_traj_file`，分别用于记录激光里程计轨迹和GNSS真值轨迹。
    - **标准化头**：写入TUM格式的注释头，说明文件内数据的列含义，符合标准规范。
    
- **实时记录阶段**：
  
    - **轨迹保存**：将每一帧的激光里程计位姿和GNSS位姿以**TUM格式**实时写入文件。
      - **触发时机**：在成功处理完一帧点云并得到激光里程计位姿后，立即执行。在任务二中已经介绍了主节点中的**多传感器时间同步机制**，这也使得在数据保存时，激光里程计位姿和GNSS真值位姿使用的是**同一时刻的点云时间戳**，这从根本上保证了两个轨迹在时间维度上是严格对齐的，是进行有意义的精度评估的前提。
      - **数据提取**：
        - **时间戳**：使用点云的时间戳（`cloud_data.time`）作为该位姿的时间戳，保证激光轨迹与真值轨迹在时间上的对齐。
        - **位姿分解**：将4x4变换矩阵`laser_matrix`和`odometry_matrix`分解为**平移向量 (tx, ty, tz)** 和**旋转四元数 (qx, qy, qz, qw)**，这也是TUM格式的标准要求。代码中使用Eigen库直接从变换矩阵的旋转部分构造四元数（`Eigen::Quaternionf q(rotation_matrix)`），这是一种高效且数值稳定的方法。
      - **高精度写入**：使用 `std::fixed` 和 `std::setprecision(9)` 保证数据以固定小数格式且保留足够精度写入，避免精度损失。
    
    ```cpp
    // ============ 保存轨迹到文件 (TUM格式) ============
    double timestamp = cloud_data.time;
    
    // 保存激光里程计轨迹
    Eigen::Quaternionf q_laser(laser_matrix.block<3,3>(0,0));
    laser_traj_file << std::fixed << std::setprecision(9) 
        << timestamp << " "
        << laser_matrix(0,3) << " " << laser_matrix(1,3) << " " << laser_matrix(2,3) << " "
        << q_laser.x() << " " << q_laser.y() << " " << q_laser.z() << " " << q_laser.w() << std::endl;
    
    // 保存GNSS轨迹
    Eigen::Quaternionf q_gnss(odometry_matrix.block<3,3>(0,0));
    gnss_traj_file << std::fixed << std::setprecision(9) 
        << timestamp << " "
        << odometry_matrix(0,3) << " " << odometry_matrix(1,3) << " " << odometry_matrix(2,3) << " "
        << q_gnss.x() << " " << q_gnss.y() << " " << q_gnss.z() << " " << q_gnss.w() << std::endl;
    // =======================================================
    ```
    
    - **地图保存**：每隔一定帧数（`GLOBAL_MAP_SAVE_INTERVAL=10`），将全局地图保存为PCD文件。
    
    ```c++
    // 每GLOBAL_MAP_SAVE_INTERVAL帧保存一次全局地图到PCD文件
    if (global_map_save_count % GLOBAL_MAP_SAVE_INTERVAL == 0)
    {
        std::string map_filename = output_dir + "/global_map_" + 
                                  std::to_string(global_map_save_count) + ".pcd";
        pcl::io::savePCDFileBinary(map_filename, *global_map_ptr);
        ROS_INFO("Global map saved: %s (points: %zu)", map_filename.c_str(), global_map_ptr->size());
    }
    ```
    
- **资源清理阶段**：在ROS节点正常退出时，安全地关闭文件流，确保所有缓存数据都已写入磁盘，并打印日志提示用户。

    ```c++
    // 关闭文件
    if (laser_traj_file.is_open()) {
        laser_traj_file.close();
        ROS_INFO("Laser odometry trajectory saved");
    }
    if (gnss_traj_file.is_open()) {
        gnss_traj_file.close();
        ROS_INFO("GNSS trajectory saved");
    }
    
    ROS_INFO("All data saved to: %s", output_dir.c_str());
    ```

至此，EVO评估所需的准备工作已全部完成。具体的评估过程将在程序效果展示部分详细阐述。

### 任务（4）：**基于实车数据的激光里程计系统适配与实现**

本任务在任务（2）、任务（3）的KITTI数据集激光里程计基础上，针对通过松灵小车实验平台实车采集的LiDAR数据进行了系统适配和改造。主要修改包括传感器话题适配、真值系统移除、初始化策略调整等，实现了在无GNSS真值情况下的纯激光里程计系统。主要成果包括：

1. **传感器接口标准化**：适配常见ROS传感器话题
2. **系统架构轻量化**：移除GNSS依赖，降低系统复杂度
3. **部署实用性**：为实车应用提供了可用的激光里程计解决方案，在实车数据包上运行

在使用松灵小车于学院教学楼场景录制Lidar数据bag包后（过程略），由于新数据包相较于Kitti数据包而言，不仅缺失了GNSS真值，同时在点云、相机和IMU等话题的发布节点上也各不相同。因此，在编写订阅接口之前，我们仍然需要通过命令`rosbag info all.bag`查看我们实机录制的数据包到底在运行过程中发布了哪些话题：

![松灵实机数据包详情](images/50.png)

可以看到，在该数据包中，点云发布节点由`/kitti/velo/pointcloud`改为`/rslidar_points`，IMU数据发布节点由`/kitti/oxts/imu`改为`/imu/data_raw`，而相机图像发布节点由`/kitti/camera_color/left/image_raw`改为`/camera/color/image_raw`。

此外，仍然需要在新终端中运行命令`rosrun tf view_frames`，查看各节点之间的关系脉络，以找到IMU和Lidar之间坐标变换的节点：

![松灵实机数据包节点关系图](images/51.png)

可以看到，与Kitti数据包中IMU坐标节点为`imu_link`，Lidar坐标节点为`velo_link`不同的是，该数据包中IMU坐标节点仍为`imu_link`，而Lidar坐标节点则为`rslidar`。

需要注意的是，由于实机采集的新数据包并没有GNSS里程计，因此需要将GNSS订阅器与GNSS里程计发布器这两个组件在主节点模块 (`front_end_node.cpp`)中进行删除。

得到实机采集的新数据包的这些节点与订阅话题信息之后，就可以对于主节点模块 (`front_end_node.cpp`)中话题订阅定义的相关部分作出对应修改：

```c++
// 两个订阅消息：点云、imu
std::shared_ptr<CloudSubscriber> cloud_sub_ptr = std::make_shared<CloudSubscriber>(nh, "/rslidar_points", 100000);
std::shared_ptr<IMUSubscriber> imu_sub_ptr = std::make_shared<IMUSubscriber>(nh, "/imu/data_raw", 1000000);

// 保持imu_to_lidar变换查找,确保IMU与LiDAR数据在正确坐标系下融合
std::shared_ptr<TFListener> imu_to_lidar_ptr = std::make_shared<TFListener>(nh, "rslidar", "imu_link");
```

与此同时，为保证Rviz前端能够正确显示，还需要配合代码中的改动，对Rviz配置文件进行修改。具体而言，需要将GNSS的相关可视化内容（对GNSS里程计发布器的可视化）部分进行删除，同时将Camera组建链接的原发布器`/kitti/camera_color/left/image_raw`改为新的`/camera/color/image_raw`。

```json
Class: rviz/Image
Enabled: true
Image Topic: /camera/color/image_raw
Max Value: 1
Median window: 5
Min Value: 0
Name: Image
Normalize Range: true
Queue Size: 2
Transport Hint: raw
Unreliable: false
Value: true
```

除此之外，主节点模块 (`front_end_node.cpp`)中还需要在后续的部分模块中进行一些小的改动，在此统一展示：

```c++
// 初始化策略调整：由于无GNSS提供绝对位姿初始值，需要使用单位矩阵初始化
Eigen::Matrix4f init_pose = Eigen::Matrix4f::Identity();
front_end_ptr->SetInitPose(init_pose);

// 数据处理逻辑简化：仅LiDAR-IMU同步，由于无GNSS数据，因此移除对该数据的同步依赖
while (cloud_data_buff.size() > 0 && imu_data_buff.size() > 0)
```

而对于前端处理模块 (`front_end.cpp`)而言，由于该模块不涉及对于话题的订阅，而只需要基于传入的IMU和点云数据进行逐帧更新，所以该模块不须进行代码改动。

### 任务（5）：**基于IMU预积分的激光里程计位姿预测**

本任务在任务（2）实现的纯激光里程计的基础上，引入了**IMU预积分**技术，旨在通过IMU的高频测量来预测两帧激光点云之间的相对位姿变换，并将此预测作为点云配准的初始值。原有的激光里程计系统使用**恒速运动模型**来预测下一帧的位姿，而本任务希望**使用用IMU预积分得到的相对位姿变换来替代或补充该运动模型**，从而实现性能的优化与改进。

**设计思想**：
1.  **数据融合**：利用IMU高频、不受遮挡影响的特性，弥补激光雷达低频、在特征缺失场景下易失效的不足。
2.  **提供更优初始值**：一个准确的初始预测位姿可以显著加速点云配准（ICP/NDT）的收敛过程，并提高匹配成功率，尤其在载体进行剧烈运动时。
3.  **松耦合集成**：IMU预积分模块独立于激光配准算法，仅向激光里程计提供一个**初始值**，而不参与后续的优化，即以一种松耦合的方式集成到系统中，保持了系统的模块化。这种架构**实现简单**，**不会破坏原有激光SLAM的稳定性**，是工程上可靠有效的融合方案。

IMU预积分的核心思想在于，不直接积分IMU数据得到绝对位姿，而是计算**两帧之间的相对位姿增量**。这避免了状态量的反复传播，与优化框架更契合。在本任务的松耦合设计中，它直接提供了一个局部的、相对运动的预测。

为了实现IMU预积分功能，主要在 `FrontEnd` 类中增加了新的成员变量和成员函数。接下来将详细分析该部分的程序设计具体实现。

#### **1. 头文件扩展 (`front_end.hpp`)**

- **新增公有接口**：
    ```cpp
    // IMU数据处理接口
    void UpdateIMUData(const std::deque<IMUData>& imu_data_buff, double cloud_time);
    ```
    - **功能**：这是主节点与FrontEnd类IMU功能的交互接口。主节点将同步后的IMU数据缓冲区和新点云的时间戳传入，触发IMU预积分流程。

- **新增私有成员变量**：
    ```cpp
    // IMU相关成员变量
    std::deque<IMUData> imu_data_buff_;  // IMU数据缓存
    double last_cloud_time_ = 0.0;       // 上一帧点云的时间戳
    Eigen::Matrix4f imu_predict_pose_ = Eigen::Matrix4f::Identity();  // IMU预测的位姿变换
    ```
    - `imu_data_buff_`：用于缓存**当前帧**与**上一帧**点云之间的所有IMU数据。
    - `last_cloud_time_`：记录上一帧点云的时间，用于确定IMU积分的起始时刻。
    - `imu_predict_pose_`：存储预积分的结果，即两帧点云间的相对位姿变换 \( T_{k}^{k+1} \)。

- **新增私有成员函数**：
    ```cpp
    // IMU积分计算位姿变换
    Eigen::Matrix4f IntegrateIMU(const std::deque<IMUData>& imu_deque);
    ```
    - **功能**：IMU预积分的**核心算法函数**。接收两帧间的IMU数据序列，通过积分计算出相对位姿变换。

#### **2. 前端节点逻辑修改 (`front_end_node.cpp`)**

在主节点的数据处理循环中，关键性地**插入了一次对IMU更新函数的调用**：

```cpp
// 在更新点云位姿之前，先使用IMU数据进行预测
front_end_ptr->UpdateIMUData(imu_data_buff, cloud_data.time);

// 更新预测位姿作为当前估计位姿
Eigen::Matrix4f laser_matrix = front_end_ptr->Update(cloud_data);
```
- **调用时机**：在从缓冲区中取出同步的传感器数据后，在调用 `front_end_ptr->Update()` 执行激光配准**之前**。
- **作用**：确保在激光配准开始前，IMU预积分已经完成，最新的 `imu_predict_pose_` 可供 `Update` 函数使用。

#### **3. 前端核心算法修改 (`front_end.cpp`)**

这是功能实现最集中的部分。

- **`UpdateIMUData` 函数**：
    - **功能**：IMU预积分的**流程控制函数**。
    
    - **实现步骤**：
        1. **清空缓存**：清除上一轮积分遗留的IMU数据。
        
           ```c++
           // 清空之前的IMU缓存
           imu_data_buff_.clear();
           ```
        
        2. **数据提取**：采用**宽松的时间匹配策略**，提取时间戳在 `[last_cloud_time_ - 0.1s, current_cloud_time + 0.3s]` 范围内的IMU数据，以处理传感器时间不同步问题
        
           注意：时间范围的设定需要配合程序的运行速度（不同配准方法的运算速度各不相同），以及ROSbag数据包的播放倍率，这里的参数在0.5的播放倍率下，对于三种配准方法均适用。
        
           ```c++
           // 提取两帧点云之间的IMU数据
           // 由于IMU数据可能延迟到达，我们放宽时间范围
           double time_tolerance_before = 0.1;   // 允许早0.1秒
           double time_tolerance_after = 0.3;    // 允许晚0.3秒（处理传感器时间不同步）
           
           for(const auto& imu_data : imu_data_buff)
           {
               // 放宽时间匹配条件，容忍传感器时间不同步
               if(imu_data.time >= (last_cloud_time_ - time_tolerance_before) && 
                  imu_data.time <= (cloud_time + time_tolerance_after))
               {
                   imu_data_buff_.push_back(imu_data);
               }
           }
           ```
        
        3. **触发积分**：如果提取到的IMU数据数量足够（>1），则调用 `IntegrateIMU` 进行计算；否则，将预测位姿设为单位矩阵，降级为使用运动模型。
        
           ```c++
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
           ```
        
        4. **更新时间戳**：将 `last_cloud_time_` 更新为当前帧时间，为下一轮积分做准备。
        
           ```c++
           // 更新上一帧点云时间戳
           last_cloud_time_ = cloud_time;
           ```
    
- **`IntegrateIMU` 函数**：
    - **功能**：IMU预积分的**核心算法实现**，采用**直接姿态差分+加速度积分**的混合方法，平衡了精度与复杂度。
    
    - **算法流程**：
      
        1. **初始化**：初始化速度、位置和姿态。姿态的初始值取自两帧间**第一个IMU数据**的姿态（来自KITTI数据集本身已包含的姿态信息）。
        
           ```c++
           // 初始化变量
           Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // 速度
           Eigen::Vector3d position = Eigen::Vector3d::Zero();  // 位置
           ```
        
        2. **遍历积分**：对于每一对相邻的IMU数据 `(imu_prev, imu_curr)`：
           - **计算时间间隔 `dt`**。
           - **旋转积分**：直接使用首尾IMU数据的姿态四元数计算相对旋转 `orientation_start.inverse() * orientation_end`，避免了角速度积分带来的漂移问题及累积误差，提高了旋转估计的准确性
             
               ```cpp
               // 计算相对旋转：从第一个到最后一个IMU数据的姿态变化
               Eigen::Quaterniond orientation = orientation_start.inverse() * orientation_end;
               ```
           - **速度与位置积分**：对每个IMU时刻的加速度进行梯形积分，使用**当前时刻的姿态**将加速度转换到世界坐标系，并正确**减去重力加速度(9.81 m/s²)**，这也符合IMU测量的物理特性
             
               ```cpp
               // 转换到世界坐标系
               Eigen::Vector3d accel_world = q_curr * accel_curr;
               
               // 减去重力加速度（假设IMU输出包含重力）
               // KITTI数据集的IMU坐标系：z轴向上
               accel_world.z() -= 9.81;
               
               // 更新速度和位置（梯形积分）
               position += velocity * dt + 0.5 * accel_world * dt * dt;
               velocity += accel_world * dt;
               ```
        
        3. **构造结果**：将积分得到的旋转（四元数转旋转矩阵）和平移组合成4x4变换矩阵 `imu_predict_pose_`。
        
           ```c++
           // 构造变换矩阵
           Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
           transform.block<3,3>(0,0) = orientation.cast<float>().toRotationMatrix();
           transform.block<3,1>(0,3) = position.cast<float>();
           ```
    
- **`Update` 函数的修改**：
  
    - **位姿预测逻辑升级**：
        ```cpp
        // 使用IMU积分结果更新step_pose（相邻两帧的相对运动）
        // 如果IMU数据有效（不是单位矩阵），使用IMU预测；否则使用运动模型
        if((imu_predict_pose_ - Eigen::Matrix4f::Identity()).norm() > 1e-6) {
            step_pose = imu_predict_pose_; // 使用IMU预积分结果
            std::cout << "[IMU] Using IMU prediction for step_pose" << std::endl;
        } else {
            step_pose = last_pose.inverse() * current_frame_.pose; // 退化到运动模型
            std::cout << "[Motion Model] Using motion model for step_pose" << std::endl;
        }
        ```
        
        此逻辑实现了一个**智能切换的故障降级策略**。当IMU数据不足或积分无效时，系统会自动、无缝地切换回原来的恒速运动模型，保证了系统的鲁棒性。

## 程序效果展示

### 任务（1）：**基于PCL与手写优化的点云配准算法实现**

在本任务中，我们通过编写C++代码，成功调用对应代码库实现了三种点云配准算法，此代码框架为后续构建完整的激光里程计奠定了坚实的基础：

- **PCL-NDT**：适合大规模点云，对初始位姿要求相对较低，鲁棒性好。
- **PCL-ICP (SVD)**：经典算法，PCL库实现稳定高效，依赖初始位姿。
- **手写GN-ICP**：深入理解了ICP算法的数学原理和优化过程，灵活性高，可作为进一步研究的基础。

通过程序间的对比，可以分析不同算法在相同数据上的收敛性、精度和效率。在任务（1）的程序设计部分，我们介绍了各算法不同参数设置所代表的含义，此处不再赘述。这里为方便进一步对比实验结果，将程序中设定的配准算法参数进行罗列。请注意，本次实验中选用的参数并没有经过调优，但为保证实验结论的有效性，在大部分相同类型的参数选择上都保持一致，以更好地从实验结果的角度比照不同配准算法的特性。

实验中设置的参数如下表所示：

| 参数类别                                             | PCL-NDT                                                 | 手写GN-ICP                          | PCL-SVD-ICP                                                  |
| :--------------------------------------------------- | :------------------------------------------------------ | :---------------------------------- | :----------------------------------------------------------- |
| **最大迭代次数**<br/>*(Max Iterations)*              | `30`                                                    | `30`                                | `30`                                                         |
| **变换收敛阈值**<br/>*(Transformation Epsilon)*      | `1e-4`                                                  | `1e-4`                              | `1e-4`                                                       |
| **最大对应距离**<br/>*(Max Correspondence Distance)* | **不直接设置**<br/>(由网格分辨率间接影响)               | `0.3`                               | `0.3`                                                        |
| **点云下采样**<br/>*(Pre-processing)*                | **有**<br/>`ApproximateVoxelGrid`<br/>体素尺寸: `0.3m`  | **无**<br/>(在算法内部根据距离过滤) | **无**<br/>(在算法内部根据距离过滤)                          |
| **关键算法特有参数**                                 | **分辨率 (Resolution):** `0.05`<br/>*(NDT网格体素大小)* | **优化方法:** <br/>高斯牛顿法       | **优化方法:** <br/>SVD分解<br/>**欧氏误差阈值:** `1e-4`<br/>*(与变换阈值共同判断收敛)* |

此外，在初始变换矩阵的设置上，NDT方法中我们采用如下代码生成：

```c++
// 初始矩阵：
// ⎡ cos(0.69)  -sin(0.69)  0   1.0 ⎤
// ⎢ sin(0.69)   cos(0.69)  0   0.0 ⎥
// ⎢    0           0        1   0.0 ⎥
// ⎣    0           0        0   1.0 ⎦
Eigen::AngleAxisf init_rotation(0.69, Eigen::Vector3f::UnitZ());
Eigen::Translation3f init_translasition(1.0, 0, 0);
Eigen::Matrix4f init_guss = (init_translasition * init_rotation).matrix();
```

而在两个ICP方法中，我们采用如下代码生成：

```c++
T_predict << 0.765, 0.643, -0.027, -1.472,
        -0.6, 0.765, -0.023, 1.3,
        0.006, 0.035, 0.999, -0.1,
        0, 0, 0, 1;
```

> **参数选择简要说明：**
>
> 1. PCL-NDT (Normal Distributions Transform)
>
>    - **策略分析**：NDT的参数设置体现了 **“先粗后细”** 的策略。
>
>    - **下采样 (`0.3m`)**：为了**速度**。NDT计算代价与网格数量有关，对源点云进行较大程度的下采样可以显著减少计算量，提升配准速度。
>
>    - **分辨率 (`0.05m`)**：为了**精度**。这是NDT的核心参数，它决定了概率分布的网格大小。`0.05m`是一个相对精细的值，能够在保证一定计算效率的同时，捕捉到点云更多的局部结构细节，从而提高配准精度。
>
>    - **变换收敛阈值 (`0.05`)**：相对宽松。这表明NDT算法本身比较鲁棒，允许在迭代过程中有较大的步进，不一定需要收敛到非常精确的值，因为其概率模型本身具有一定的抗干扰能力。
>
> 2. 手写GN-ICP (Gauss-Newton ICP) 与 PCL-SVD-ICP
>
>    - **策略分析**：两种ICP变体的参数设置非常相似，都体现了 **“精确匹配”** 的策略。
>
>    - **最大对应距离 (`0.3m`)**：这是一个**关键的距离约束**。它用于在最近邻搜索后，剔除那些距离过远的无效点对。设置一个合理的阈值（如`0.3m`）可以有效排除外点，防止错误匹配，大大提高算法的鲁棒性和精度。两者取值相同，保证了对比的公平性。
>
>    - **变换收敛阈值 (`1e-4`)**：**非常严格**。这表明ICP算法追求的是高精度的变换矩阵估计。当迭代过程中位姿的增量变化非常微小时，才认为算法已经收敛，确保了输出结果的精确性。
>
>    - **最大迭代次数 (`30`)**：在追求精度的同时兼顾了**实时性**。30次迭代对于大多数场景已经足够收敛，避免了因个别难案例导致的无限循环或过长的计算时间。
>
> - **主要区别**：
>
>   - **NDT**的参数配置更侧重于**效率和鲁棒性**，通过下采样和概率模型来应对较大的初始位移和噪声。
>
>   - **两种ICP**的参数配置则更侧重于**匹配的精确度**，通过严格的距离过滤和收敛条件来求得一个高精度的变换矩阵。手写ICP与PCL-ICP在核心思路上一致，主要区别在于求解最优变换所采用的数学工具。
>

接下来正式开始编译与运行程序，对同一组点云进行配准实验。

编写`CMakeLists.txt`，并使用CMake工具对代码工程进行编译，生成可执行程序：

```cmake
cmake_minimum_required(VERSION 3.10)

project(point_cloud_registration)

set(CMAKE_BUILD_TYPE Debug)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIRS})
include_directories(${PCL_INCLUDE_DIRS})

add_executable(optimized_icp main.cpp optimized_ICP_GN.cpp)
add_executable(ndt_test ndt_test.cpp)
target_link_libraries(optimized_icp ${PCL_LIBRARIES})
target_link_libraries(ndt_test ${PCL_LIBRARIES})
```

```bash
mkdir build
cd build
cmake ..
make
```

成功完成项目构建：

![点云配准项目构建成功](images/3.png)

运行可执行文件 `./optimized_icp`，结果如下（gn_icp方法运算时间较长）：

![icp配准输出](images/4.png)

![icp配准效果可视化](images/5.png)

运行可执行文件 `./ndt_test`，结果如下：

![ndt配准输出](images/6.png)

![ndt配准效果可视化](images/7.png)

在三个方法中，同样都可以调用`GetFitnessScore`函数对于配准效果进行定量描述，该函数运行生成的定量指标`FitnessScore`为配准误差，通过计算所有有效对应点距离的均值来评估配准质量，**该值越小，说明配准精度越高**。上述图片的运行结果展示中也分别给出了三种方法对应的`FitnessScore`:

| Method         | PCL-NDT | GN-ICP   | PCL-SVD-ICP |
| -------------- | ------- | -------- | ----------- |
| `FitnessScore` | 1.54547 | 0.160915 | 0.168887    |

显然，**GN-ICP方法**的点云配准**精度**是**最高**的，但实际测试时可以发现，该方法的**运算时间**也是要**显著长**于另外两个方法的；NDT方法的配准精度在本实验中显著差于ICP的两个方法，但由于所选用的初始变换矩阵有所不同，在有限的30次迭代下，初始变换矩阵对于配准效果的影响更为显著。在后续的里程计实验中您将看到，在相同初始变换矩阵的设定下，NDT方法的效果应介于两种ICP方法之间。

### 任务（2）：**基于KITTI数据集的激光里程计实现**

在任务（1）中，我们已经通过调用现有库中的封装实现了ICP和NDT的点云配准算法。而实际上，切换不同的配准策略对于前端里程计而言只是修改对应的接口，并不需要修改其他框架，因此在程序设计部分，我们虽然为了分别对比三种里程计与GNSS真值之间的差异设置了三个节点，但采用的基本程序框架都是完全一致的。三种算法通过相同的`FrontEnd`接口集成，体现了框架的良好可扩展性。

同样，为方便进一步对比实验结果，将程序中设定的配准算法参数进行罗列。请注意，本次实验中选用的参数并没有经过调优，但为保证实验结论的有效性，在大部分相同类型的参数选择上都保持一致，以更好地从实验结果的角度比照不同配准算法的特性。

实验中设置的参数如下表所示（**后续所有的里程计实验都使用相同的参数**，不再赘述）：

| 参数/特性          | 手写GN-ICP里程计        | PCL-SVD-ICP里程计                   | PCL-NDT里程计                              |
| :----------------- | :---------------------- | :---------------------------------- | :----------------------------------------- |
| **算法核心**       | `OptimizedICPGN::Match` | `pcl::IterativeClosestPoint::align` | `pcl::NormalDistributionsTransform::align` |
| **最大迭代次数**   | 30                      | 30                                  | 30                                         |
| **变换收敛阈值**   | `1e-4`                  | `1e-4`                              | `1e-4`                                     |
| **最大对应距离**   | **`2.0`**               | **`2.0`**                           | N/A                                        |
| **关键特有参数**   | 无                      | 欧氏误差阈值: `1e-4`                | 分辨率 (Resolution): `2.0`                 |
| **点云下采样**     | 输入: `1.5m`            | 输入: `1.5m`                        | 输入: `1.5m`                               |
| **局部地图下采样** | 目标 (≥10KF): `1.0m`    | 目标 (≥10KF): `1.0m`                | 目标 (≥10KF): `1.0m`                       |

> **参数选择简要说明**：
>
> - **最大对应距离 (2.0m)**： 相比任务一（0.3m），此处的阈值**大幅放宽**。这是因为里程计是序列配准，累积误差和运动可能导致两帧间距离较大，放宽阈值可以保证能找到足够的对应点，提高系统的鲁棒性。
> - **NDT分辨率 (2.0m)**： 这是一个**相对粗糙**的值。在里程计中，速度至关重要。较低的网格分辨率减少了需要计算概率分布的网格数量，**显著加快了NDT的速度**，使其能够满足实时性要求，但会牺牲一定的精度。
> - **下采样粒度**： 里程计中点云数据量巨大，因此使用了比任务一（0.3m）**大得多的体素尺寸（1.5m）**进行滤波，这是保证算法能够实时运行的关键步骤。
>

接下来正式开始编译与运行程序，运行基于Kitti数据包的前端里程计。三种配准方法实现的里程计的运行方式完全一样，在此以GN_ICP方法为例进行介绍。

在程序设计与编写时，我们已经完成了ROS基本工作环境的搭建。进入工作环境中的`src`目录下，编写`CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(lio_gn_icp)

#Release:发布版本进行优化，Debug：调试版本不进行优化
set(CMAKE_BUILD_TYPE "Debug") 
set(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall")
set(CMAKE_CXX_STANDARD 14)
# add_compile_options(-std=c++14)
# add_definitions(-std=c++14) 

#发现依赖包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  pcl_ros
  geometry_msgs
  tf
  eigen_conversions
)

#将所有依赖打包，可以避免target_link_libraries后面跟很长一串库的名字，而且库增删减的时候也跟着增删减
set(ALL_TARGET_LIBRARIES "")

#将文件放入cmake文件下，方便管理，在cmake文件中在去找对应的包
include(cmake/glog.cmake)
include(cmake/pcl.cmake)
include(cmake/eigen.cmake)
include(cmake/geographic.cmake)

include_directories(include ${catkin_INCLUDE_DIRS})
include(cmake/global_defination.cmake)
catkin_package()

#整合所有的cpp文件 到 ALL_SRCS
file(GLOB_RECURSE ALL_SRCS "*.cpp")
#整合所有的src/*_node.cpp文件 到 NODE_SRCS
file(GLOB_RECURSE NODE_SRCS "src/*_node.cpp")
#整合所有的third_party/*.cpp文件 到 THIRD_PARTY_SRCS
file(GLOB_RECURSE THIRD_PARTY_SRCS "third_party/*.cpp")
#在 ALL_SRCS 剔除 NODE_SRCS THIRD_PARTY_SRCS 所包含的内容
list(REMOVE_ITEM ALL_SRCS ${NODE_SRCS})
list(REMOVE_ITEM ALL_SRCS ${THIRD_PARTY_SRCS})                                                          

add_executable(test_frame_node src/test_frame_node.cpp  ${ALL_SRCS})
target_link_libraries(test_frame_node ${catkin_LIBRARIES} ${ALL_TARGET_LIBRARIES})

add_executable(front_end_node src/front_end_node.cpp ${ALL_SRCS})
target_link_libraries(front_end_node ${catkin_LIBRARIES} ${ALL_TARGET_LIBRARIES})
```

回到工作空间，使用`catkin_make`构建指令，成功生成可执行程序：

![里程计项目构建成功](images/9.png)

链接对应指令库，启动程序：

```bash
source devel/setup.bash
roslaunch lio_gn_icp front_end.launch
```

此时自动打开Rviz工具，但界面中空空如也；需要重新打开一个终端，运行如下指令，播放Kitti数据包后才能正常订阅ROSbag中的对应节点：

```bash
rosbag play data.bag -r 0.5
```

![ROSbag播放](images/10.png)

此时Rivz中也开始正常运行前端里程计的可视化：

![Rviz前端里程计运行界面](images/11.png)

回到原终端，也开始实时打印`Fitness Score`的信息：

![里程计程序运行](images/12.png)

按照上述步骤，依次运行三个里程计节点，结果依据任务（3）中的代码也随着运行过程实时保存在指定目录中。

在前端里程计完成了对于整个ROSbag中数据的运算与可视化之后，Rviz中会显示全局地图：

GN-ICP配准方法：

![GN-ICP全局地图](images/13.png)

SVD-ICP配准方法：

![SVD-ICP全局地图](images/15.png)

NDT配准方法：

![NDT全局地图](images/14.png)

通过Rviz界面中点选取消地图点云的可视化后，会留下里程计轨迹（红色的为里程计运行结果，黄色的为GNSS真值，下同）：

GN-ICP配准方法：

![GN-ICP里程计轨迹](images/16.png)

SVD-ICP配准方法：

![SVD-ICP里程计轨迹](images/18.png)

NDT配准方法：

![NDT里程计轨迹](images/17.png)

当然，由于任务（3）中除了保存数据之外，还周期性地保存了实时的全局地图，因此我们也可以通过PCL可视化工具命令进行查看：

```bash
pcl_viewer global_map_2760.pcd
```

![GN-ICP全局地图-PCL版](images/19.png)

同样的，由于实时保存了每一帧的里程计数据，也可以通过EVO评估工具来实现里程计轨迹的可视化，这将在任务（3）的效果展示中详细展开，这里先不做展示。

从以上的全局地图和里程计轨迹的运行结果来看，不论是建图效果还是从里程计轨迹与GNSS实际轨迹之间的差异，显然这三种配准方法的效果：**`GN_ICP>NDT>SVD_ICP`**。这样的结果，从感性层面上让我们对于这三种配准方法在实际数据集上的效果有了直观的认识，这也更利于在任务（3）中我们基于实时保存的里程计数据来对三种方法的配准效果进行定量的分析和对比。

### 任务（3）：激光里程计的轨迹保存与评估

在程序设计部分，我们介绍了在原有里程计代码框架上加入数据保存模块的实现方式。通过运行程序，我们在`.ros`目录下保存如下数据：

数据文件位置：

- **ICP**: `saved_data_icp/`
- **GN-ICP**: `saved_data_gn_icp/`
- **NDT**: `saved_data_ndt/`

每个目录包含：

- `laser_odometry_trajectory.txt` - 估计轨迹（TUM格式）
- `gnss_trajectory.txt` - 真值轨迹（TUM格式）
- `global_map_*.pcd` - 全局地图（二维点云）

接下来我们将利用EVO评估工具，对任务（2）中实现的三种激光里程计算法（手写GN-ICP、PCL-SVD-ICP、PCL-NDT）进行定量性能评估。通过计算其轨迹与GNSS/IMU融合真值之间的绝对轨迹误差（ATE）和相对轨迹误差（RPE），客观比较不同算法在KITTI数据集上的精度、鲁棒性和一致性，为算法选择与优化提供数据支撑。

> **评估指标：**
>
> - **绝对轨迹误差（ATE）**：计算整个轨迹的全局一致性，直接估计轨迹与真值之间的差异。反映了里程计的**全局精度**和**累积误差**。
> - **相对轨迹误差（RPE）**：计算固定时间间隔或距离间隔内位姿变化的误差。反映了里程计的**局部精度**和**漂移情况**。

首先安装EVO工具：

```bash
pip install evo --upgrade --no-binary evo
```

验证安装：

```bash
evo_ape --help
```

![EVO工具安装验证](images/20.png)

出现此界面即代表安装成功。

通过查阅[EVO工具官方文档](https://github.com/MichaelGrupp/evo/wiki)，我们采用如下命令对不同配准方法的里程计效果进行评估与对比：

> **常用选项:**
>
> | 选项                        | 说明         |
> | --------------------------- | ------------ |
> | `--plot`                    | 显示图表     |
> | `--verbose`                 | 显示详细信息 |
> | `--save_results <file.zip>` | 保存结果     |
> | `--save_plot <file.pdf>`    | 保存图表     |
> | `--save_table <file.csv>`   | 保存表格     |
> | `--align`                   | SE(3) 对齐   |
>

1. **轨迹可视化对比**

   首先，直观地对比三条激光轨迹与真值轨迹的整体形态：

   ```bash
   evo_traj tum saved_data_gn_icp/laser_odometry_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt saved_data_gn_icp/gnss_trajectory.txt --ref=saved_data_gn_icp/gnss_trajectory.txt -p --plot_mode=xy --align_origin --show_full_names
   ```

   运行命令后，会在终端打印使用到的TUM数据情况：

   ![终端打印数据情况](images/25.png)

   同时会弹出Matplotlib-GUI界面，显示数据的可视化情况：

   ![轨迹形态对比](images/21.png)

   可以看到：

   - **GN-ICP轨迹**：与真值贴合最紧，表现出良好的全局一致性。
   - **SVD-ICP轨迹**：整体趋势正确，但在部分转角路段可能出现明显的漂移，并且随着漂移的逐步累计使得整体的轨迹与真值偏差较大。
   - **NDT轨迹**：表现出较好的平滑性，但在大范围场景中可能是分辨率设置原因，出现一定的精度损失现象，对真值轨迹的贴合效果略差于GN-ICP方法，但总体效果上也很好地还原了运动的基本过程。

   总而言之，这张整体形态对比图直观展示了哪种算法的轨迹在整体形状上与真值最为接近，以及是否存在严重的轨迹形变或尺度漂移。在任务（2）的前端里程计Rviz界面中也呈现出了相同的结果：**`GN-ICP>NDT>SVD-ICP`**，这里只是利用EVO工具将三种里程计以及GNSS真值结果放在一张图片中展示。

   与此同时，运行该命令还生成了以下三张图片，分别为x-y-z三个方向各自的数据可视化、roll-pitch-yaw三个转动方向各自的数据可视化、以及全程速度（两帧之间运动距离/单帧时长）数据可视化：

   ![x-y-z轨迹形态对比](images/22.png)

   ![roll-pitch-yaw轨迹形态对比](images/23.png)

   ![实时速度对比](images/24.png)

   从这三类数据维度也可以直观看到，**GN-ICP与NDT里程计对于GNSS真值的贴合还原效果都是非常好的，而SVD-ICP里程计则出现了明显的偏差**。

2. ##### **绝对轨迹误差（ATE）分析**

   ATE评估的是轨迹的全局一致性，是衡量SLAM算法性能的核心指标。运行如下命令，分别将三种里程计效果与GNSS真值进行比较：

   ```bash
   # 评估GN-ICP
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_gn_icp/laser_odometry_trajectory.txt -va -p --plot_mode=xy
   
   # 评估SVD-ICP
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt -va -p --plot_mode=xy
   
   # 评估NDT
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt -va -p --plot_mode=xy
   ```

   运行命令后，会在终端打印计算出的指标：

   ![APE-GN-ICP打印指标](images/32.png)

   ![APE-SVD-ICP打印指标](images/33.png)

   ![APE-NDT打印指标](images/34.png)

   可以看到，除了打印TUM数据的基本信息之外，还打印了GNSS真值坐标系与标准坐标系之间用于对齐（Aligning）的坐标变换矩阵（Rotation旋转矩阵与Translation位移向量）。但更重要的是下面计算出的APE指标：

   | 指标       | 含义                                                         |
   | ---------- | ------------------------------------------------------------ |
   | **max**    | 最大误差                                                     |
   | **mean**   | 平均误差                                                     |
   | **median** | 中位数误差                                                   |
   | **min**    | 最小误差                                                     |
   | **rmse**   | 均方根误差（最常用），值越小代表全局精度越高                 |
   | **sse**    | 误差平方和                                                   |
   | **std**    | 标准差，反映了误差的离散程度，Std小说明算法稳定性好，输出平滑 |

   将三种方法中的APE指标放入同一张表格中方便对比：

   | 算法            | RMSE (m)   | Mean (m)  | Median (m) | Std (m)   | Min (m)   | Max (m)    | **SSE(m^2)**    |
   | :-------------- | :--------- | :-------- | :--------- | :-------- | :-------- | :--------- | --------------- |
   | **手写GN-ICP**  | 1.711998   | 1.436293  | 1.128181   | 0.931665  | 0.167928  | 4.214515   | 7828.532402     |
   | **PCL-SVD-ICP** | 123.049491 | 99.212843 | 99.212843  | 72.787285 | 22.677600 | 376.806839 | 40426943.027994 |
   | **PCL-NDT**     | 6.386902   | 5.309135  | 4.367760   | 3.550435  | 1.097771  | 19.190057  | 108916.004739   |

   通过对比分析可以发现：

   - **精度**：手写GN-ICP以1.71米RMSE绝对领先，PCL-NDT中等(6.39米)，PCL-SVD-ICP严重失效(123米)
   - **稳定性**：GN-ICP误差波动最小(标准差0.93米)，NDT存在明显峰值，SVD-ICP完全发散
   - **鲁棒性**：GN-ICP最强(误差平方和7,828)，NDT中等，SVD-ICP极差(误差放大5,164倍)
   - **算法特性**：GN-ICP优化精确而成功，NDT因分辨率粗而受限，SVD-ICP因敏感初值而失效

   同时会弹出Matplotlib-GUI界面，以误差曲线图（每一帧里程计与真值之间的误差）的形式，直观展示误差在哪些路段急剧增大，从而便于我们分析算法的弱点（例如：在转弯处、特征稀疏的走廊等）：

   - **GN-ICP**

     ![ATE-GN-ICP](images/26.png)

     ![MAP-GN-ICP](images/27.png)

   - **SVD-ICP**

     ![ATE-SVD-ICP](images/28.png)

     ![MAP-SVD-ICP](images/29.png)

   - **NDT**

     ![ATE-NDT](images/30.png)

     ![MAP-NDT](images/31.png)

   可以看到，里程计与GNSS真值之间的误差主要发生在各个**转角处**，具体的偏差程度因不同的配准方法而产生差异，特别对于**SVD-ICP**方法而言，其里程计的**误差较大**且主要来源于转角处，同时这种**误差还会随着转角的增多而不断累计**，而**另外两种方法在转角处发生较小误差后能够在直线行驶路段及时修正回来**。

   此外，EVO_APE评估工具同时还给出了平移和旋转误差的评估方法，由于其与以上信息本质上是重复的，因此在此仅以SVD-ICP方法为例进行效果展示：

   ```bash
   # 计算平移误差
   evo_ape tum saved_data_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt --pose_relation trans_part --plot
   ```

   ![SVD-ICP平移误差打印](images/44.png)

   ![SVD-ICP平移误差图](images/46.png)

   ```bash
   # 计算旋转误差
   evo_ape tum saved_data_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt --pose_relation angle_deg --plot
   ```

   ![SVD-ICP旋转误差打印](images/45.png)

   ![SVD-ICP旋转误差图](images/47.png)

3. ##### **相对轨迹误差（RPE）分析**

   RPE评估的是里程计的局部漂移，通过评估连续帧之间的相对位姿变化误差，更能体现里程计本身的局部一致性。运行如下命令，分别将三种里程计效果与GNSS真值进行比较：

   ```bash
   # 分别评估每个算法，然后手动汇总结果
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_gn_icp/laser_odometry_trajectory.txt -va -p --plot_mode=xy -u m
   
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt -va -p --plot_mode=xy -u m
   
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt -va -p --plot_mode=xy -u m 
   ```

   运行命令后，会在终端打印计算出的指标：

   ![RPE-GN-ICP打印指标](images/35.png)

   ![RPE-SVD-ICP打印指标](images/36.png)

   ![RPE-NDT打印指标](images/37.png)

   打印的信息及指标内容与APE的完全相同，在此不再赘述。同样将三种方法中的RPE指标放入同一张表格中方便对比：

   | 算法            | RMSE (m) | Mean (m) | Median (m) | Std (m)  | Min (m)  | Max (m)  | **SSE(m^2)** |
   | :-------------- | :------- | :------- | :--------- | :------- | :------- | :------- | ------------ |
   | **手写GN-ICP**  | 0.068706 | 0.060908 | 0.057115   | 0.031971 | 0.001630 | 0.305717 | 7.496129     |
   | **PCL-SVD-ICP** | 0.864452 | 0.628230 | 0.449039   | 0.593804 | 0.010421 | 2.443058 | 1433.277453  |
   | **PCL-NDT**     | 0.068916 | 0.061461 | 0.057049   | 0.031175 | 0.002505 | 0.354420 | 7.508831     |

   通过对比分析可以发现：

   - **局部精度**：GN-ICP与NDT均达到0.068米优秀水平，SVD-ICP落后12倍
   - **漂移控制**：GN-ICP波动范围最小，NDT表现接近，SVD-ICP存在严重漂移
   - **稳定性**：三种方法误差分布集中度相似，但SVD-ICP存在更多大误差段

   同时也会弹出Matplotlib-GUI界面，以误差曲线图（每一帧里程计与真值之间的误差）的形式，直观展示误差在哪些路段急剧增大，从而便于我们分析算法的弱点（例如：在转弯处、特征稀疏的走廊等）：

   - **GN-ICP**

     ![RPE-GN-ICP](images/38.png)

     ![MAP-GN-ICP](images/39.png)

   - **SVD-ICP**

     ![RPE-SVD-ICP](images/40.png)

     ![MAP-SVD-ICP](images/41.png)

   - **NDT**

     ![RPE-NDT](images/42.png)

     ![MAP-NDT](images/43.png)

   可以看到，显然**GN-ICP和NDT两种方法的相对轨迹误差都是非常低且全局都较为稳定的**，这表明这两种方法在Kitti数据包上表现出了**非常好的稳定性**；而**SVD-ICP方法**则出现了明显的**误差累积**现象，即随着时间和里程的不断增加，相对轨迹误差也在不断累积，这表明该方法的性能与稳定性均较差，也与先前的结论保持一致。

综合以上评估与对比过程，可以从定量的角度给出三种配准方法构造的里程计之间的差异结论：

- **全局精度GN-ICP全面领先**：ATE指标显示GN-ICP以1.71米RMSE显著优于NDT(6.39米)和SVD-ICP(123米)，在累积误差控制方面表现最优
- **局部精度GN-ICP与NDT相当**：RPE指标表明两者均达到0.068米优秀水平，在相对运动估计方面性能接近，SVD-ICP落后12倍
- **算法稳定性分层明显**：GN-ICP在长轨迹中保持最佳稳定性，NDT表现可接受，SVD-ICP存在严重发散问题
- **转角处为误差主要来源**：所有算法在转弯路段均出现精度下降，但GN-ICP和NDT能在直线段有效修正，SVD-ICP则持续累积

总而言之，基于以上对比结论，我们认为，**GN-ICP为精度首选方案，NDT可以作为计算效率与精度平衡的备选，而SVD-ICP在当前参数下不适用实际场景**。在整个定量分析过程中，EVO工具的多维度分析(轨迹形态、ATE、RPE)也为算法性能评估提供了全面可靠的量化依据。

### 任务（4）：**基于实车数据的激光里程计系统适配与实现**

按照与任务（2）完全相同的方式启动ROS节点：

```bash
source devel/setup.bash
roslaunch lio_gn_icp front_end.launch
```

同样需要在新终端中播放录制的松灵小车Lidar数据bag包后才能正常订阅ROSbag中的对应节点（只有79s，且数据量较小，不须慢放）：

```bash
rosbag play all.bag
```

![松灵小车ROSbag播放](images/66.png)

按照上述步骤，依次运行三个里程计节点，结果依据任务（3）中的代码也随着运行过程实时保存在指定目录中。

在前端里程计完成了对于整个ROSbag中数据的运算与可视化之后，Rviz中会显示全局地图与里程计轨迹（由于录制的数据包中小车的运动范围较小，全局地图看上去比较淡，呈深蓝色）：

GN-ICP配准方法：

![GN-ICP全局地图](images/52.png)

SVD-ICP配准方法：

![SVD-ICP全局地图](images/53.png)

NDT配准方法：

![NDT全局地图](images/54.png)

由于无GNSS提供绝对位姿初始值，需要使用单位矩阵初始化，因此**轨迹从坐标系原点开始**，**初始面朝方向为x轴正方向**。此时坐标数值在该坐标系内**只具有相对意义**，而并非绝对地理坐标。也因此，世界坐标系world成为任意设定的参考系，在Rviz中也不再显示（左栏红色报错，可忽略）。

可以看到，在松灵小车实机数据包上，三种配准方法构建的里程计均从直观上较好还原了实际的运动轨迹。进一步地，我们可以使用EVO工具对激光里程计数据进行可视化（由于缺失GNSS真值，因此无法通过绝对精度(ATE/RPE)进行各方法的比较，在此仅进行轨迹的可视化）：

```bash
evo_traj tum saved_data_gn_icp/laser_odometry_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt -p --plot_mode=xy --show_full_names
```

运行命令后，会在终端打印使用到的TUM数据情况：

![终端打印数据情况](images/58.png)

同时会弹出Matplotlib-GUI界面，显示数据的可视化情况：

![轨迹形态对比](images/59.png)

可以看到，由于不涉及到大场景尺度下的转弯，即便是前面在Kitti数据包上表现较差的SVD-ICP方法，也能非**常好地还原真实的完整运动轨迹**。整体的轨迹还是较为平滑的，出现的部分锯齿状图线主要是由于录制数据包时选用的采样频率较低导致的。

与此同时，运行该命令还生成了以下三张图片，分别为x-y-z三个方向各自的数据可视化、roll-pitch-yaw三个转动方向各自的数据可视化、以及全程速度（两帧之间运动距离/单帧时长）数据可视化：

![x-y-z轨迹形态对比](images/60.png)

![roll-pitch-yaw轨迹形态对比](images/61.png)

![实时速度对比](images/62.png)

从这三类数据维度可以直观看到，尽管从x-y平面的二维地图层面，SVD-ICP方法的表现与另外两种方法并没有太大差异，但其在**z轴**上仍然较另外二者有**较大的偏差**，同样的问题也反映在**roll和pitch**两个自由度上。三种配准方法在速度和yaw轴上的表现都较为一致，SVD-ICP方法偶有较大偏差。

### 任务（5）：基于IMU预积分的激光里程计位姿预测

同样按照与任务（2）完全相同的方式启动ROS节点：

```bash
source devel/setup.bash
roslaunch lio_gn_icp front_end.launch
```

重新打开一个终端，运行如下指令，播放Kitti数据包后才能正常订阅ROSbag中的对应节点：

```bash
rosbag play data.bag -r 0.5
```

回到原终端，也开始实时打印`Fitness Score`的信息：

![IMU预积分里程计程序运行](images/48.png)

为了直观显示IMU预积分的使用情况，我们在代码中加入了对应的提示信息打印。可以看到，在前几帧中，由于IMU积分需要用到至少两帧的数据，同时在前几帧中车辆的位移并不大，配准速度较快，配准的间隔时长不支持完成宽松时间匹配策略下的IMU积分计算，因此仍然采用的是运动模型进行下一帧的姿态预测，后续的计算过程都可以正常使用IMU预先积分：

![IMU预积分里程计程序运行](images/63.png)

按照上述步骤，依次运行三个里程计节点，结果依据任务（3）中的代码也随着运行过程实时保存在指定目录中。

在前端里程计完成了对于整个ROSbag中数据的运算与可视化之后，Rviz中会显示全局地图：

GN-ICP配准方法：

![GN-ICP全局地图](images/64.png)

SVD-ICP配准方法：

![SVD-ICP全局地图](images/55.png)

NDT配准方法：

![NDT全局地图](images/67.png)

通过Rviz界面中点选取消地图点云的可视化后，会留下里程计轨迹（红色的为里程计运行结果，黄色的为GNSS真值，下同）：

GN-ICP配准方法：

![GN-ICP里程计轨迹](images/65.png)

SVD-ICP配准方法：

![SVD-ICP里程计轨迹](images/56.png)

NDT配准方法：

![NDT里程计轨迹](images/68.png)

从前端里程计反馈的GNSS真值与里程计可视化结果对照来看，由于IMU预积分机制的引入代替了原有的运动模型预测变换矩阵，就**SVD-ICP方法**而言，这样的改进**明显改善了其在各个转弯处因有限的迭代次数带来的误差累计**。从这样的结果也能看出，在变换矩阵的预测上，IMU实时积分相较于运动模型方法，在转角处的预测效果提升显著，这也使得在同样的迭代次数下，SVD-ICP里程计的效果从直观上**得到了明显的改善**，而另外两种方法则变化不大。

同样的，由于实时保存了每一帧的里程计数据，也可以通过EVO评估工具来实现里程计轨迹的可视化，并计算其轨迹与GNSS/IMU融合真值之间的绝对轨迹误差（ATE）和相对轨迹误差（RPE），客观比较不同算法在引入IMU预积分代替运动模型进行位姿预测后的表现，并与任务（3）中的分析结果进行定量比较。

1. **轨迹可视化对比**

   首先，直观地对比三条激光轨迹与真值轨迹的整体形态：

   ```bash
   evo_traj tum saved_data_gn_icp/laser_odometry_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt saved_data_gn_icp/gnss_trajectory.txt --ref=saved_data_gn_icp/gnss_trajectory.txt -p --plot_mode=xy --align_origin --show_full_names
   ```

   在Matplotlib-GUI界面中，显示数据的可视化情况：

   ![轨迹形态对比](images/69.png)

   可以看到，相较于运动模型预测位姿的里程计而言，SVD-ICP里程计在x-y二维地图上的里程计算偏差显著减小，**三种里程计都和真值非常贴合**；但仔细观察也不难发现，在每一次完成转弯动作后，各里程计仍然会相较于真值产生一定偏差，且**两种ICP方法都会偏右（转角偏小）**，而**NDT方法则会偏左（转角偏大）**，整体**NDT方法的偏差幅度相较于两种ICP方法要更大一些**，且**两种ICP方法的运行结果几乎完全重合**。

   与此同时，运行该命令还生成了以下三张图片，分别为x-y-z三个方向各自的数据可视化、roll-pitch-yaw三个转动方向各自的数据可视化、以及全程速度（两帧之间运动距离/单帧时长）数据可视化：

   ![x-y-z轨迹形态对比](images/70.png)

   ![roll-pitch-yaw轨迹形态对比](images/71.png)

   ![实时速度对比](images/72.png)

   从这三类数据维度也可以直观看到，三种里程计在**x轴、y轴、yaw轴**以及**运动速度**这几个指标上都能**非常良好地贴合真值数据**；但在**z轴、roll轴和pitch轴**上都产生了不同程度的**波动**，其中**两种ICP方法仍然保持了高度的一致性**，而**NDT方法则产生了更大的振荡**。

2. ##### **绝对轨迹误差（ATE）分析**

   运行如下命令，分别将三种里程计效果与GNSS真值进行比较，并导出三种方法的APE对比数据表格（对比图略）：

   ```bash
   # 创建结果目录
   mkdir -p analysis
   
   # 评估所有方法并保存结果
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_gn_icp/laser_odometry_trajectory.txt -r trans_part --save_results analysis/gn_icp.zip -va
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt -r trans_part --save_results analysis/svd_icp.zip -va
   evo_ape tum saved_data_gn_icp/gnss_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt -r trans_part --save_results analysis/ndt.zip -va
   
   # 生成对比图和表格
   evo_res results/*.zip -p --save_table analysis/ape_comparison.csv --save_plot analysis/comparison_plot.pdf --use_filenames
   ```

   | 算法            | RMSE (m)         | Mean (m)         | Median (m)       | Std (m)          | Min (m)           | Max (m)          | **SSE(m^2)**     |
   | --------------- | ---------------- | ---------------- | ---------------- | ---------------- | ----------------- | ---------------- | ---------------- |
   | **手写GN-ICP**  | 3.90456800059876 | 3.21348144788518 | 2.72885741240409 | 2.21792431236902 | 0.58024424644423  | 13.5290719646281 | 42093.2431600588 |
   | **PCL-SVD-ICP** | 6.29217745076426 | 5.00552936721935 | 3.71609218864889 | 3.81263331908681 | 0.464869155932811 | 14.9718158217164 | 105392.565205414 |
   | **PCL-NDT**     | 4.50866915296728 | 3.77008391871109 | 3.12502517952785 | 2.47276460197786 | 0.549398681347742 | 15.43336678733   | 56125.8772828664 |

   通过对比分别以运动模型与IMU预积分进行位姿变换预测的三种里程计，分析可以发现：

   - **初始化（坐标变换矩阵预测）方法对性能影响显著**：不同算法对初始化方法的敏感度差异巨大，运动模型初始化对GN-ICP有利，而IMU实时积分初始化对其他两种方法有利，SVD-ICP的效果提升尤为显著；
   - **鲁棒性**：GN-ICP > NDT > SVD-ICP（从最稳定到最不稳定，越不稳定的对变换矩阵预测的要求越高）。

   三种配准方法实现的里程计也各有特点：

   - **手写GN-ICP综合表现最佳**：该配准方法在两种初始化方式下均保持最优性能，且误差分布最集中，稳定性最强；
   - **PCL-SVD-ICP对初始值极度敏感**：在IMU实时积分初始化时表现中等（RMSE 6.29m），而在运动模型初始化则完全失效（RMSE 123.05m），在有限的迭代次数下严重依赖高质量初始估计；
   - **PCL-NDT稳定性中等**：在IMU积分初始化的情况下表现第二好（RMSE 4.51m），在运动模型初始化的情况下性能略低于前者，对初始值的依赖性低于SVD-ICP。

3. ##### **相对轨迹误差（RPE）分析**

   运行如下命令，分别将三种里程计效果与GNSS真值进行比较，并导出三种方法的APE对比数据表格（对比图略）：

   ```bash
   # 评估所有方法
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_gn_icp/laser_odometry_trajectory.txt -r trans_part --save_results analysis/rpe_gn_icp.zip -va
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_icp/laser_odometry_trajectory.txt -r trans_part --save_results analysis/rpe_svd_icp.zip -va
   evo_rpe tum saved_data_gn_icp/gnss_trajectory.txt saved_data_ndt/laser_odometry_trajectory.txt -r trans_part --save_results analysis/rpe_ndt.zip -va
   
   # 生成详细的对比报告
   evo_res results/rpe_*.zip -p --save_table analysis/rpe_comparison.csv --save_plot analysis/rpe_comparison_plot.pdf --use_filenames
   ```

   | 算法            | RMSE (m)          | Mean (m)          | Median (m)        | Std (m)           | Min (m)           | Max (m)           | **SSE(m^2)**     |
   | --------------- | ----------------- | ----------------- | ----------------- | ----------------- | ----------------- | ----------------- | ---------------- |
   | **手写GN-ICP**  | 0.065134500265293 | 0.057255095441537 | 0.051964410892762 | 0.031054100708119 | 0.002401912779159 | 0.261830567638129 | 11.7093086244742 |
   | **PCL-SVD-ICP** | 0.06666583576784  | 0.058168069957383 | 0.053226229006078 | 0.03257006748623  | 0.001898696215302 | 0.288866363051047 | 11.8263718656002 |
   | **PCL-NDT**     | 0.072961087444891 | 0.061891904173833 | 0.055763233234367 | 0.038635637420366 | 0.001628989472385 | 0.682695390534015 | 14.692363975949  |

   通过对比分别以运动模型与IMU预积分进行位姿变换预测的三种里程计，分析可以发现：

   - **IMU积分初始化下三种算法性能相当**：三种配准方式构造的里程计在利用IMU实时积分进行坐标变换矩阵预测时，其RPE的RMSE差异均在毫米级别：0.065-0.073m，都达到了较高的局部精度，这说明在良好的初始化条件下，各算法都能获得不错的局部匹配效果；
   - **所有算法RPE性能显著优于ATE**：RPE误差在厘米级别（0.06-0.08m），而ATE在米级别，这说明各算法局部精度良好，主要问题在于**累积误差**。

   三种配准方法实现的里程计也各有特点：

   - **IMU积分初始化显著提升了SVD-ICP性能**：运动模型下SVD-ICP的RMSE为0.864452m，呈严重发散，而在IMU积分初始化下SVD-ICP的RMSE则下降到了0.066666m，几乎接近最优，改善幅度超过90%；

   - **NDT在IMU积分初始化下性能略有下降**：NDT里程计与GNSS真值间的RPE的RMSE由0.068916m上升到了0.072961m，Max误差也从0.35m增至0.68m，可能存在个别异常匹配；
   - **GN-ICP在不同初始化下表现最稳定**：运动模型初始化时GN-CIP的RMSE为0.068706m，而使用IMU积分进行初始化时其RMSE为0.065135m，两种条件下性能变化很小，鲁棒性最强。

   综合以上评估与对比过程，可以从定量的角度给出以运动模型与IMU预积分进行位姿变换预测的三种里程计之间的差异结论：

   - **GN-ICP在各类场景下均表现出最优的综合性能**，其对初始化方式不敏感，在运动模型和IMU初始化下的ATE和RPE指标均保持最佳或接近最佳，稳定性最强，是实际工程应用中的首选方案；
   - **NDT算法在多数情况下表现稳健**，其性能介于GN-ICP和SVD-ICP之间，对初始化的依赖程度适中，可作为GN-ICP的有效补充或替代方案；
   - **SVD-ICP的性能高度依赖初始化质量**，在IMU初始化下能达到相当精度，但在运动模型初始化下可能完全失效，这表明其在有限迭代次数内收敛性较差，仅适合在能提供高精度初始位姿的场景下使用。

   总而言之，基于以上对比结论，我们认为，**在激光里程计的方案选型中应优先考虑GN-ICP算法，其在各种初始化条件下均能保持稳定性能；当系统能提供高质量初始位姿时，SVD-ICP也可作为备选**。同时，无论采用何种配准算法，都需要重点关注累积误差的控制问题，这往往需要通过多传感器融合或闭环优化来解决。

## 总结和分析

### **（1）实验成果总结**

本实验成功设计并实现了一个模块化、可扩展的激光里程计系统，基于ROS框架集成三种点云配准算法（手写GN-ICP、PCL-SVD-ICP、PCL-NDT），并在KITTI数据集和实车采集数据上进行了系统测试与评估。通过EVO工具定量分析了各算法的精度与稳定性，同时探索了IMU预积分在改善初始位姿预测方面的作用。实验表明：

- **系统功能完整**：实现了实时轨迹估计、局部/全局地图构建、多传感器数据同步与可视化，以及轨迹数据的标准化保存。
- **算法对比清晰**：通过ATE与RPE指标，客观揭示了不同配准算法在长轨迹运行中的精度差异与累积误差特性。
- **IMU融合有效**：验证了IMU预积分在提升配准收敛速度和局部精度方面的积极作用，尤其在改善SVD-ICP等对初始值敏感算法的性能方面效果显著。

### **（2）算法性能分析**

从实验结果来看：

- **手写GN-ICP**在绝大多数场景下表现最优，其ATE（RMSE 1.71m）和RPE（RMSE 0.065m）均显著优于其他方法，且在不同初始化条件下均保持稳定，体现了良好的鲁棒性与精度。
- **PCL-NDT**在保持适中精度的同时，对初始值依赖较低，在特征稀疏或运动剧烈场景下仍能保持稳定输出，是实用场景中可靠的备选方案。
- **PCL-SVD-ICP**对初始位姿极为敏感，在运动模型初始化下易发散，但在IMU预积分提供的良好初值下可达到接近GN-ICP的局部精度，说明其潜力依赖于外部感知辅助。

### **（3）存在问题与改进方向**

尽管系统基本达到预期目标，但仍存在以下可优化之处：

- **实时性不足**：当前系统在处理大规模点云时速度较慢，尽管已经通过数据缓存的方式保证了在设备运存性能足够的情况下能够正常运行里程计，但仍可通过更高效的下采样策略、并行计算或算法加速进行优化。
- **累积误差明显**：尤其在长轨迹运行中，ATE远大于RPE，说明系统缺乏全局校正机制，需引入闭环检测与图优化后端。
- **参数依赖强**：算法性能高度依赖参数设置，未来应实现参数自适应或学习调参机制，同时可以将算法参数移至配置文件中，便于调参。
- **初始化策略需进一步优化**：IMU积分目前仍为松耦合，可考虑紧耦合融合方式，提升系统在剧烈运动中的稳定性。
- **程序可复用性不足**：在任务（4）中，针对于新的数据包，需要通过修改节点程序与Rviz配置文件完成对应适配， 后续可以考虑将对应节点的配置移入外部配置文件中。
- **模块化程度可进一步加强**：可以考虑将里程计节点与里程计数据保存及可视化节点分开，在后者中通过调用前者发布的里程计话题实现再处理功能，增强程序的模块化程度，也便于后续其他SLAM任务的移植。
