#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <Eigen/Dense>
#include <vector>
#include <fstream>
#include <string>
#include <sstream>
#include <Eigen/Geometry>

// 新增参数 is_reverse：true=取逆变换，发布 child->parent
void publishTf(ros::NodeHandle& nh, tf2_ros::StaticTransformBroadcaster& br,
              const std::string& param_prefix,
              const std::string& parent_frame, const std::string& child_frame,
              bool is_reverse = false)
{
    geometry_msgs::TransformStamped ts;

    // 读取平移
    std::vector<double> t_vec;
    if (!nh.getParam(param_prefix + "/extrinsic_T", t_vec) || t_vec.size() != 3)
    {
        ROS_ERROR("Read %s/extrinsic_T failed, need 3 values", param_prefix.c_str());
        return;
    }
    Eigen::Vector3d t(t_vec[0], t_vec[1], t_vec[2]);

    // 读取旋转3x3矩阵
    std::vector<double> r_vec;
    if (!nh.getParam(param_prefix + "/extrinsic_R", r_vec) || r_vec.size() != 9)
    {
        ROS_ERROR("Read %s/extrinsic_R failed, need 9 values", param_prefix.c_str());
        return;
    }
    Eigen::Matrix3d R;
    R << r_vec[0], r_vec[1], r_vec[2],
         r_vec[3], r_vec[4], r_vec[5],
         r_vec[6], r_vec[7], r_vec[8];

    Eigen::Matrix3d R_out = R;
    Eigen::Vector3d t_out = t;

    // 如果需要反向变换：求逆 R^T , t' = -R^T * t
    if (is_reverse)
    {
        R_out = R.transpose();
        t_out = -R_out * t;
    }

    ts.header.stamp = ros::Time::now();
    ts.header.frame_id = parent_frame;
    ts.child_frame_id = child_frame;

    ts.transform.translation.x = t_out(0);
    ts.transform.translation.y = t_out(1);
    ts.transform.translation.z = t_out(2);

    Eigen::Quaterniond q(R_out);
    q.normalize();
    ts.transform.rotation.x = q.x();
    ts.transform.rotation.y = q.y();
    ts.transform.rotation.z = q.z();
    ts.transform.rotation.w = q.w();

    br.sendTransform(ts);
    ROS_INFO("Publish TF: %s -> %s (reverse=%d)", parent_frame.c_str(), child_frame.c_str(), is_reverse);
}
bool computeImuToCam(ros::NodeHandle& nh, Eigen::Matrix3d& R_ic, Eigen::Vector3d& t_ic)
{
    // 1. 读取 T_cam_lidar (lidar -> cam)
    std::vector<double> t_cl_vec, r_cl_vec;
    if (!nh.getParam("T_cam_lidar/extrinsic_T", t_cl_vec) || t_cl_vec.size() != 3) {
        ROS_ERROR("Failed to read T_cam_lidar/extrinsic_T");
        return false;
    }
    if (!nh.getParam("T_cam_lidar/extrinsic_R", r_cl_vec) || r_cl_vec.size() != 9) {
        ROS_ERROR("Failed to read T_cam_lidar/extrinsic_R");
        return false;
    }

    Eigen::Matrix3d R_cl;
    R_cl << r_cl_vec[0], r_cl_vec[1], r_cl_vec[2],
            r_cl_vec[3], r_cl_vec[4], r_cl_vec[5],
            r_cl_vec[6], r_cl_vec[7], r_cl_vec[8];
    Eigen::Vector3d t_cl(t_cl_vec[0], t_cl_vec[1], t_cl_vec[2]);

    // 打印 T_cam_lidar (cam -> lidar)
    ROS_INFO("========== T_cam_lidar (cam -> lidar) ==========");
    ROS_INFO("Translation: [%.6f, %.6f, %.6f]", t_cl(0), t_cl(1), t_cl(2));
    ROS_INFO("Rotation Matrix:");
    ROS_INFO("[%.6f, %.6f, %.6f]", R_cl(0,0), R_cl(0,1), R_cl(0,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_cl(1,0), R_cl(1,1), R_cl(1,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_cl(2,0), R_cl(2,1), R_cl(2,2));
    Eigen::Quaterniond q_cl(R_cl);
    ROS_INFO("Quaternion xyzw: [%.6f, %.6f, %.6f, %.6f]", q_cl.x(), q_cl.y(), q_cl.z(), q_cl.w());

    // 构造齐次矩阵 T_cl (cam -> lidar)
    Eigen::Matrix4d T_cl = Eigen::Matrix4d::Identity();
    T_cl.block<3,3>(0,0) = R_cl;
    T_cl.block<3,1>(0,3) = t_cl;

    // 2. 读取 T_imu_lidar (imu -> lidar)
    std::vector<double> t_il_vec, r_il_vec;
    if (!nh.getParam("T_imu_lidar/extrinsic_T", t_il_vec) || t_il_vec.size() != 3) {
        ROS_ERROR("Failed to read T_imu_lidar/extrinsic_T");
        return false;
    }
    if (!nh.getParam("T_imu_lidar/extrinsic_R", r_il_vec) || r_il_vec.size() != 9) {
        ROS_ERROR("Failed to read T_imu_lidar/extrinsic_R");
        return false;
    }

    Eigen::Matrix3d R_il;
    R_il << r_il_vec[0], r_il_vec[1], r_il_vec[2],
            r_il_vec[3], r_il_vec[4], r_il_vec[5],
            r_il_vec[6], r_il_vec[7], r_il_vec[8];
    Eigen::Vector3d t_il(t_il_vec[0], t_il_vec[1], t_il_vec[2]);

    // 打印 T_imu_lidar (imu -> lidar)
    ROS_INFO("========== T_imu_lidar (imu -> lidar) ==========");
    ROS_INFO("Translation: [%.6f, %.6f, %.6f]", t_il(0), t_il(1), t_il(2));
    ROS_INFO("Rotation Matrix:");
    ROS_INFO("[%.6f, %.6f, %.6f]", R_il(0,0), R_il(0,1), R_il(0,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_il(1,0), R_il(1,1), R_il(1,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_il(2,0), R_il(2,1), R_il(2,2));
    Eigen::Quaterniond q_il(R_il);
    ROS_INFO("Quaternion xyzw: [%.6f, %.6f, %.6f, %.6f]", q_il.x(), q_il.y(), q_il.z(), q_il.w());

    // 构造齐次矩阵 T_il (imu -> lidar)
    Eigen::Matrix4d T_il = Eigen::Matrix4d::Identity();
    T_il.block<3,3>(0,0) = R_il;
    T_il.block<3,1>(0,3) = t_il;

    // 3. 计算 T_imu_cam = T_imu_lidar * T_cam_lidar.inverse()
    //    即：imu -> lidar -> cam
    ROS_INFO("========== Computing T_imu_cam ==========");
    Eigen::Matrix4d T_cl_inv = T_cl.inverse();  // imu -> lidar
    Eigen::Matrix4d T_ic = T_il * T_cl_inv;     // imu -> cam

    // 4. 拆分旋转平移输出
    R_ic = T_ic.block<3,3>(0,0);
    t_ic = T_ic.block<3,1>(0,3);

    // 打印计算结果
    ROS_INFO("========== Result T_imu_cam (imu -> cam) ==========");
    ROS_INFO("Translation: [%.6f, %.6f, %.6f]", t_ic(0), t_ic(1), t_ic(2));
    ROS_INFO("Rotation Matrix:");
    ROS_INFO("[%.6f, %.6f, %.6f]", R_ic(0,0), R_ic(0,1), R_ic(0,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_ic(1,0), R_ic(1,1), R_ic(1,2));
    ROS_INFO("[%.6f, %.6f, %.6f]", R_ic(2,0), R_ic(2,1), R_ic(2,2));
    Eigen::Quaterniond q_ic(R_ic);
    ROS_INFO("Quaternion xyzw: [%.6f, %.6f, %.6f, %.6f]", q_ic.x(), q_ic.y(), q_ic.z(), q_ic.w());

    return true;
}

bool writeImuCamToYaml(const std::string& yaml_path, const Eigen::Matrix3d& R_ic, const Eigen::Vector3d& t_ic)
{
    // 先读取原文件全部内容
    std::ifstream read_file(yaml_path);
    if (!read_file.is_open())
    {
        ROS_ERROR("Cannot open yaml file: %s", yaml_path.c_str());
        return false;
    }
    std::stringstream content_ss;
    content_ss << read_file.rdbuf();
    std::string file_content = content_ss.str();
    read_file.close();

    std::stringstream append_ss;
    append_ss << "\nT_imu_cam:\n";
    append_ss << "    extrinsic_T: [ "
              << t_ic(0) << ", " << t_ic(1) << ", " << t_ic(2) << "]\n";
    append_ss << "    extrinsic_R: [ "
              << R_ic(0,0) << ", " << R_ic(0,1) << ", " << R_ic(0,2) << ",\n"
              << "                   "
              << R_ic(1,0) << ", " << R_ic(1,1) << ", " << R_ic(1,2) << ",\n"
              << "                   "
              << R_ic(2,0) << ", " << R_ic(2,1) << ", " << R_ic(2,2) << "]\n";
    std::string append_text = append_ss.str();

    // 检测是否已存在T_imu_cam，存在则替换，不存在则末尾追加
    size_t pos = file_content.find("T_imu_cam:");
    if (pos != std::string::npos)
    {
        // 覆盖原有T_imu_cam区块
        size_t end_pos = file_content.find("\nT_", pos + 10);
        if (end_pos == std::string::npos)
            end_pos = file_content.size();
        file_content = file_content.substr(0, pos) + append_text;
    }
    else
    {
        // 末尾追加
        file_content += append_text;
    }

    // 写回文件
    std::ofstream write_file(yaml_path);
    if (!write_file.is_open())
    {
        ROS_ERROR("Cannot write yaml file: %s", yaml_path.c_str());
        return false;
    }
    write_file << file_content;
    write_file.close();
    ROS_INFO("Success write T_imu_cam to yaml: %s", yaml_path.c_str());
    ROS_INFO("Generated T_imu_cam extrinsic_T: [%.6f, %.6f, %.6f]", t_ic(0), t_ic(1), t_ic(2));
    return true;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "tf_pub");
    ros::NodeHandle nh("/");

    std::string yaml_path;
    if (!nh.getParam("extrinsic_path", yaml_path))
    {
        ROS_ERROR("Param extrinsic_path not found in launch!");
        return -1;
    }
    // 计算imu->cam外参
    Eigen::Matrix3d R_ic;
    Eigen::Vector3d t_ic;
    if (!computeImuToCam(nh, R_ic, t_ic))
    {
        ROS_ERROR("Compute T_imu_cam failed");
        return -1;
    }

    // 写入yaml文件
    if (!writeImuCamToYaml(yaml_path, R_ic, t_ic))
    {
        return -1;
    }

    tf2_ros::StaticTransformBroadcaster br;

    ros::Rate rate(0.2); // 5秒补发一次，解决rviz瞬时警告

    while(ros::ok())
    {
        // 1. livox_frame -> camera_link  T_lidar_cam
        publishTf(nh, br, "T_cam_lidar",  "livox_frame", "camera_link", true);
        // 2. livox_frame -> imu_link    T_Lidar_imu
        publishTf(nh, br, "T_imu_lidar",  "imu_link", "livox_frame", false);
        rate.sleep();
    }
    return 0;
}