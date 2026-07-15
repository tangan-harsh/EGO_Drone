// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <algorithm>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <cerrno>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <quadrotor_msgs/msg/altitude.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>
#include "distributedMapping.h"

#ifdef USE_LIVOX_ROS_DRIVER2
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

inline builtin_interfaces::msg::Time to_ros_time(double sec)
{
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(sec);
    t.nanosec = static_cast<uint32_t>((sec - t.sec) * 1e9);
    return t;
}

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
bool   mapping_backend_enable = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

/***dcl-slam define***/
string name;
int number_of_cores = 4;
pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr kdtree_surrounding_keyposes(new pcl::KdTreeFLANN<pcl::PointXYZI>());
/***dcl-slam define***/

string root_dir = ROOT_DIR;
string lid_topic, imu_topic, pcd_save_directory = "maps/site_001";

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

// Global ROS2 node pointer
rclcpp::Node::SharedPtr node;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomHigh_speed;   

enum class LaserAltitudeState
{
    TRACKING = 0,
    SUSPENDED = 1,
    RECOVERING = 2
};

struct AltitudeCorrectionState
{
    bool enable = true;
    bool zero_started = false;
    bool calibrated = false;
    double zero_window_s = 5.0;
    double max_alt_age_s = 0.15;
    double laser_bias_alpha = 0.01;
    double slow_bias_alpha = 0.001;
    double low_speed_threshold = 0.30;
    double max_tilt_rad = 1.00;
    double laser_jump_threshold_m = 0.40;
    double laser_innovation_gate_m = 0.45;
    double laser_suspend_s = 1.5;
    double laser_recover_stable_s = 0.8;
    double laser_recover_std_m = 0.3;
    double zero_start_s = 0.0;
    double first_lio_z = 0.0;
    double z_lio0_sum = 0.0;
    double laser0_sum = 0.0;
    double baro0_sum = 0.0;
    double fus0_sum = 0.0;
    int z_lio0_count = 0;
    int alt0_count = 0;
    double z_lio0 = 0.0;
    double laser0 = 0.0;
    double baro0 = 0.0;
    double fus0 = 0.0;
    double z_bias = 0.0;
    double last_ref_rel = 0.0;
    bool has_last_ref = false;
    LaserAltitudeState laser_state = LaserAltitudeState::TRACKING;
    double last_laser_rel = 0.0;
    bool has_last_laser_rel = false;
    double laser_suspended_until_s = 0.0;
    double laser_stable_start_s = 0.0;
    double laser_recover_sum = 0.0;
    double laser_recover_sq_sum = 0.0;
    int laser_recover_count = 0;
    int64_t last_zero_alt_stamp_ns = 0;
    int64_t last_bias_alt_stamp_ns = 0;
    quadrotor_msgs::msg::Altitude latest_alt;
    bool has_alt = false;
};

AltitudeCorrectionState alt_corr;
std::mutex alt_corr_mtx;

struct LaserHeightUpdateState
{
    bool enable = true;
    bool zero_started = false;
    bool calibrated = false;
    bool zero_world_z = true;
    bool use_motion_gate = false;
    double zero_window_s = 1.0;
    double max_age_s = 0.15;
    double cov = 0.0004;
    double static_cov = 1e-6;
    double static_speed_threshold = 0.05;
    double static_ref_gate_m = 0.20;
    double static_laser_step_gate_m = 0.03;
    double min_valid_laser_m = 0.0;
    double innovation_gate_m = 0.35;
    double max_laser_step_m = 0.25;
    double low_speed_threshold = 0.30;
    double max_tilt_rad = 3.14;
    double scale = 1.0;
    double zero_start_s = 0.0;
    double z_lio0_sum = 0.0;
    double laser0_sum = 0.0;
    int z_lio0_count = 0;
    int laser0_count = 0;
    double z_lio0 = 0.0;
    double laser0 = 0.0;
    double last_zero_lidar_time = -1.0;
    int64_t last_zero_alt_stamp_ns = 0;
    double last_r_z = 0.0;
    double last_z_ref = 0.0;
    double last_weight = 1.0;
    double last_laser_rel = 0.0;
    bool has_last_laser_rel = false;
    bool last_used = false;
};

struct LaserHeightObservation
{
    bool valid = false;
    double residual = 0.0;
    double weight = 1.0;
    double z_ref = 0.0;
    double cov = 0.0004;
    double laser_step = 0.0;
    bool is_static = false;
};

LaserHeightUpdateState laser_height_update;
std::mutex laser_height_update_mtx;

struct HighFreqPredictorState
{
    bool enable = true;
    bool initialized = false;
    bool imu_seeded = false;
    bool fallback_to_lio_velocity = true;
    double max_dt = 0.02;
    double max_speed = 1.0;
    double max_acc = 5.0;
    double velocity_lpf_alpha = 0.35;
    double time = 0.0;
    double imu_acc_norm_factor = 1.0;
    V3D pos = Zero3d;
    V3D vel = Zero3d;
    V3D ba = Zero3d;
    V3D bg = Zero3d;
    V3D gravity = Zero3d;
    V3D last_acc = Zero3d;
    V3D last_gyr = Zero3d;
    V3D lio_pos = Zero3d;
    V3D lio_vel = Zero3d;
    V3D filtered_vel = Zero3d;
    M3D rot = Eye3d;
    M3D lio_rot = Eye3d;
};

HighFreqPredictorState high_freq_predictor;
std::mutex high_freq_predictor_mtx;

bool isFiniteVector(const V3D &v)
{
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

V3D limitedVector(const V3D &v, double max_norm)
{
    if (max_norm <= 0.0 || !std::isfinite(max_norm))
    {
        return v;
    }

    const double norm = v.norm();
    if (!std::isfinite(norm) || norm <= max_norm)
    {
        return v;
    }

    return v * (max_norm / norm);
}

void altitudeCallback(const quadrotor_msgs::msg::Altitude::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(alt_corr_mtx);
    alt_corr.latest_alt = *msg;
    alt_corr.has_alt = true;
}

bool copyFreshLaserAltitude(double now_s, double max_age_s, quadrotor_msgs::msg::Altitude &alt)
{
    std::lock_guard<std::mutex> lock(alt_corr_mtx);
    if (!alt_corr.has_alt)
    {
        return false;
    }

    alt = alt_corr.latest_alt;
    const rclcpp::Time stamp(alt.header.stamp);
    const double age_s = now_s - stamp.seconds();
    return std::isfinite(age_s) && age_s >= 0.0 && age_s <= max_age_s;
}

bool prepareLaserHeightObservation(const state_ikfom &s, LaserHeightObservation &obs)
{
    obs = LaserHeightObservation();
    if (!laser_height_update.enable || !node)
    {
        return false;
    }

    const double now_s = node->now().seconds();
    quadrotor_msgs::msg::Altitude alt;
    const bool alt_fresh = copyFreshLaserAltitude(now_s, laser_height_update.max_age_s, alt);
    const bool laser_basic_valid = alt_fresh && (alt.valid_mask & 0x01) && std::isfinite(alt.laser_alt_m);
    const int64_t alt_stamp_ns = alt_fresh ? rclcpp::Time(alt.header.stamp).nanoseconds() : 0;

    std::lock_guard<std::mutex> lock(laser_height_update_mtx);
    auto &lh = laser_height_update;
    lh.last_used = false;
    double laser_alt_m = laser_basic_valid ? alt.laser_alt_m : 0.0;
    if (laser_basic_valid && laser_alt_m < lh.min_valid_laser_m)
    {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
            "LASER-HEIGHT clamp: reason=clamp_laser laser=%.3f min_valid=%.3f",
            laser_alt_m, lh.min_valid_laser_m);
        laser_alt_m = lh.min_valid_laser_m;
    }
    const bool laser_valid = laser_basic_valid;

    if (!lh.zero_started)
    {
        lh.zero_started = true;
        lh.zero_start_s = now_s;
    }

    if (!lh.calibrated)
    {
        if (lh.last_zero_lidar_time != lidar_end_time)
        {
            lh.z_lio0_sum += s.pos(2);
            lh.z_lio0_count++;
            lh.last_zero_lidar_time = lidar_end_time;
        }
        if (laser_valid && alt_stamp_ns != lh.last_zero_alt_stamp_ns)
        {
            lh.laser0_sum += laser_alt_m;
            lh.laser0_count++;
            lh.last_zero_alt_stamp_ns = alt_stamp_ns;
        }

        if ((now_s - lh.zero_start_s) < lh.zero_window_s)
        {
            return false;
        }

        if (lh.z_lio0_count == 0 || lh.laser0_count == 0)
        {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                "LASER-HEIGHT zero wait: lio_samples=%d laser_samples=%d laser_valid=%d",
                lh.z_lio0_count, lh.laser0_count, laser_valid ? 1 : 0);
            return false;
        }

        lh.z_lio0 = lh.z_lio0_sum / static_cast<double>(lh.z_lio0_count);
        lh.laser0 = lh.laser0_sum / static_cast<double>(lh.laser0_count);
        lh.calibrated = true;
        RCLCPP_INFO(node->get_logger(),
            "LASER-HEIGHT zero calibrated: z_lio0=%.3f laser0=%.3f zero_world_z=%d samples=(%d,%d)",
            lh.z_lio0, lh.laser0, lh.zero_world_z ? 1 : 0, lh.z_lio0_count, lh.laser0_count);
    }

    if (!laser_valid)
    {
        RCLCPP_DEBUG_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
            "LASER-HEIGHT skip: laser_valid=0");
        return false;
    }

    const double z_ref = (laser_alt_m - lh.laser0) * lh.scale;
    const double z_state_rel = lh.zero_world_z ? s.pos(2) : s.pos(2) - lh.z_lio0;
    const double r_z = z_state_rel - z_ref;
    lh.last_r_z = r_z;
    lh.last_z_ref = z_ref;

    const V3D euler = SO3ToEuler(s.rot);
    const bool tilt_gate_enable = lh.use_motion_gate && lh.max_tilt_rad < 3.13;
    const bool motion_ok =
        !lh.use_motion_gate ||
        (s.vel.norm() <= lh.low_speed_threshold &&
         (!tilt_gate_enable ||
          (std::fabs(euler.x()) <= lh.max_tilt_rad &&
           std::fabs(euler.y()) <= lh.max_tilt_rad)));
    if (!motion_ok)
    {
        RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
            "LASER-HEIGHT skip: motion_gate speed=%.3f roll=%.3f pitch=%.3f tilt_gate=%d use_motion_gate=%d",
            s.vel.norm(), euler.x(), euler.y(), tilt_gate_enable ? 1 : 0,
            lh.use_motion_gate ? 1 : 0);
        return false;
    }

    double laser_step = 0.0;
    if (lh.has_last_laser_rel)
    {
        laser_step = std::fabs(z_ref - lh.last_laser_rel);
    }

    if (lh.max_laser_step_m > 0.0 && lh.has_last_laser_rel)
    {
        const double prev_laser_rel = lh.last_laser_rel;
        if (std::isfinite(laser_step) && laser_step > lh.max_laser_step_m)
        {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                "LASER-HEIGHT skip: laser_step step=%.3f gate=%.3f z_ref=%.3f last_accepted_z_ref=%.3f r_z=%.3f",
                laser_step, lh.max_laser_step_m, z_ref, prev_laser_rel, r_z);
            return false;
        }
    }

    if (!std::isfinite(r_z) || std::fabs(r_z) > lh.innovation_gate_m)
    {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
            "LASER-HEIGHT skip: innovation r_z=%.3f gate=%.3f z_ref=%.3f z_state_rel=%.3f",
            r_z, lh.innovation_gate_m, z_ref, z_state_rel);
        return false;
    }

    const bool laser_stable_for_static =
        !lh.has_last_laser_rel ||
        (std::isfinite(laser_step) && laser_step <= lh.static_laser_step_gate_m);
    const bool is_static_height =
        std::fabs(z_ref) <= lh.static_ref_gate_m ;
    const double obs_cov = is_static_height ? lh.static_cov : lh.cov;
    const double safe_cov = std::max(obs_cov, 1e-9);
    const double weight = std::sqrt(LASER_POINT_COV / safe_cov);
    lh.last_weight = weight;
    lh.last_used = true;
    lh.last_laser_rel = z_ref;
    lh.has_last_laser_rel = true;

    obs.valid = true;
    obs.residual = r_z;
    obs.weight = weight;
    obs.z_ref = z_ref;
    obs.cov = safe_cov;
    obs.laser_step = laser_step;
    obs.is_static = is_static_height;
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
        "LASER-HEIGHT used: r_z=%.3f z_ref=%.3f z_state_rel=%.3f weight=%.3f cov=%.6f static=%d speed=%.3f laser_step=%.3f laser=%.3f laser0=%.3f zero_world_z=%d use_motion_gate=%d",
        r_z, z_ref, z_state_rel, weight, safe_cov, is_static_height ? 1 : 0,
        s.vel.norm(), laser_step, laser_alt_m, lh.laser0,
        lh.zero_world_z ? 1 : 0,
        lh.use_motion_gate ? 1 : 0);
    return true;
}

void publishHighFreqOdometry(double t, const V3D &pos, const M3D &rot,
                             const V3D &linear_vel, const V3D &angular_vel)
{
    if (!odomHigh_speed)
    {
        return;
    }

    nav_msgs::msg::Odometry odomHigh;
    Eigen::Quaterniond quadrotor_Q = Eigen::Quaterniond(rot);
    odomHigh.header.stamp = to_ros_time(t);
    odomHigh.header.frame_id = name +"/"+ "camera_init";
    odomHigh.child_frame_id = name +"/"+ "body";
    odomHigh.pose.pose.position.x = pos.x();
    odomHigh.pose.pose.position.y = pos.y();
    odomHigh.pose.pose.position.z = pos.z();
    odomHigh.pose.pose.orientation.x = quadrotor_Q.x();
    odomHigh.pose.pose.orientation.y = quadrotor_Q.y();
    odomHigh.pose.pose.orientation.z = quadrotor_Q.z();
    odomHigh.pose.pose.orientation.w = quadrotor_Q.w();
    odomHigh.twist.twist.linear.x = linear_vel.x();
    odomHigh.twist.twist.linear.y = linear_vel.y();
    odomHigh.twist.twist.linear.z = linear_vel.z();
    odomHigh.twist.twist.angular.x = angular_vel.x();
    odomHigh.twist.twist.angular.y = angular_vel.y();
    odomHigh.twist.twist.angular.z = angular_vel.z();

    odomHigh_speed->publish(odomHigh);
}

void updateLatestStates()
{
    std::lock_guard<std::mutex> lock(high_freq_predictor_mtx);

    high_freq_predictor.time = lidar_end_time;
    high_freq_predictor.pos = state_point.pos;
    high_freq_predictor.vel = state_point.vel;
    high_freq_predictor.rot = state_point.rot;
    high_freq_predictor.ba = state_point.ba;
    high_freq_predictor.bg = state_point.bg;
    high_freq_predictor.gravity = V3D(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
    high_freq_predictor.lio_pos = state_point.pos;
    high_freq_predictor.lio_vel = state_point.vel;
    high_freq_predictor.lio_rot = state_point.rot;
    high_freq_predictor.filtered_vel = state_point.vel;
    high_freq_predictor.imu_seeded = false;
    high_freq_predictor.initialized = true;

    const double mean_acc_norm = p_imu->get_mean_acc_norm();
    high_freq_predictor.imu_acc_norm_factor =
        (std::isfinite(mean_acc_norm) && mean_acc_norm > 1e-3) ? G_m_s2 / mean_acc_norm : 1.0;
}

void publishHighFreqFallbackLocked(double t, const V3D &gyr)
{
    V3D output_vel = high_freq_predictor.fallback_to_lio_velocity
                         ? high_freq_predictor.lio_vel
                         : high_freq_predictor.filtered_vel;
    output_vel = limitedVector(output_vel, high_freq_predictor.max_speed);
    high_freq_predictor.filtered_vel = output_vel;

    publishHighFreqOdometry(t, high_freq_predictor.lio_pos, high_freq_predictor.lio_rot,
                            output_vel, gyr - high_freq_predictor.bg);
}

void fastPredictIMU(double t, V3D acc, V3D gyr)
{
    std::lock_guard<std::mutex> lock(high_freq_predictor_mtx);

    if (!high_freq_predictor.enable || !high_freq_predictor.initialized || !std::isfinite(t))
    {
        return;
    }

    if (!isFiniteVector(acc) || !isFiniteVector(gyr))
    {
        return;
    }

    if (!high_freq_predictor.imu_seeded)
    {
        high_freq_predictor.time = t;
        high_freq_predictor.last_acc = acc;
        high_freq_predictor.last_gyr = gyr;
        high_freq_predictor.imu_seeded = true;
        return;
    }

    // 将上一时刻的高频预测状态推进到当前 IMU 时间戳。
    double dt = t - high_freq_predictor.time;
    if (dt <= 0.0)
    {
        high_freq_predictor.last_acc = acc;
        high_freq_predictor.last_gyr = gyr;
        return;
    }

    if (dt > high_freq_predictor.max_dt)
    {
        high_freq_predictor.time = t;
        high_freq_predictor.pos = high_freq_predictor.lio_pos;
        high_freq_predictor.vel = high_freq_predictor.lio_vel;
        high_freq_predictor.rot = high_freq_predictor.lio_rot;
        high_freq_predictor.last_acc = acc;
        high_freq_predictor.last_gyr = gyr;
        publishHighFreqFallbackLocked(t, gyr);
        return;
    }

    // 使用 IMU 初始化得到的重力尺度因子对加速度做归一化。
    V3D acc_normalized = acc * high_freq_predictor.imu_acc_norm_factor;
    V3D last_acc_normalized = high_freq_predictor.last_acc * high_freq_predictor.imu_acc_norm_factor;

    // 采用中点积分：先计算上一采样时刻在世界系下的加速度。
    V3D un_acc_0 = high_freq_predictor.rot * (last_acc_normalized - high_freq_predictor.ba)
                   + high_freq_predictor.gravity;
    V3D un_gyr = 0.5 * (high_freq_predictor.last_gyr + gyr) - high_freq_predictor.bg;

    // 用去偏后的角速度积分姿态。
    M3D predicted_rot = high_freq_predictor.rot * Exp(un_gyr, dt);

    // 计算当前采样时刻加速度，并与上一时刻取均值以提高数值稳定性。
    V3D un_acc_1 = predicted_rot * (acc_normalized - high_freq_predictor.ba)
                   + high_freq_predictor.gravity;
    V3D un_acc = 0.5 * (un_acc_0 + un_acc_1);

    V3D predicted_vel = high_freq_predictor.vel + dt * un_acc;
    V3D predicted_pos = high_freq_predictor.pos + dt * high_freq_predictor.vel + 0.5 * dt * dt * un_acc;

    const bool prediction_ok = isFiniteVector(un_acc) && isFiniteVector(predicted_vel) &&
                               isFiniteVector(predicted_pos) &&
                               un_acc.norm() <= high_freq_predictor.max_acc &&
                               predicted_vel.norm() <= high_freq_predictor.max_speed;

    high_freq_predictor.time = t;
    high_freq_predictor.last_acc = acc;
    high_freq_predictor.last_gyr = gyr;

    if (!prediction_ok)
    {
        high_freq_predictor.pos = high_freq_predictor.lio_pos;
        high_freq_predictor.vel = high_freq_predictor.lio_vel;
        high_freq_predictor.rot = high_freq_predictor.lio_rot;
        publishHighFreqFallbackLocked(t, gyr);
        return;
    }

    // 在世界坐标系下更新位置和速度。
    high_freq_predictor.pos = predicted_pos;
    high_freq_predictor.vel = predicted_vel;
    high_freq_predictor.rot = predicted_rot;

    const double alpha = std::clamp(high_freq_predictor.velocity_lpf_alpha, 0.0, 1.0);
    high_freq_predictor.filtered_vel =
        alpha * predicted_vel + (1.0 - alpha) * high_freq_predictor.filtered_vel;
    high_freq_predictor.filtered_vel =
        limitedVector(high_freq_predictor.filtered_vel, high_freq_predictor.max_speed);

    publishHighFreqOdometry(t, high_freq_predictor.pos, high_freq_predictor.rot,
                            high_freq_predictor.filtered_vel, gyr - high_freq_predictor.bg);
}

void SigHandle(int sig)
{
    flg_exit = true;
    printf("catch sig %d\n", sig);
    rclcpp::shutdown();
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi, Eigen::Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) 
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    double msg_time = get_time_sec(msg->header.stamp);
    if (msg_time < last_timestamp_lidar)
    {
        RCLCPP_ERROR(node->get_logger(), "lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(msg_time);
    last_timestamp_lidar = msg_time;
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
#ifdef USE_LIVOX_ROS_DRIVER2
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) 
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    double msg_time = get_time_sec(msg->header.stamp);
    if (msg_time < last_timestamp_lidar)
    {
        RCLCPP_ERROR(node->get_logger(), "lidar loop back, clear buffer");
        lidar_buffer.clear();
    }
    last_timestamp_lidar = msg_time;
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}
#endif

void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr msg_in) 
{
    publish_count ++;
    auto msg = std::make_shared<sensor_msgs::msg::Imu>(*msg_in);

    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        double corrected_time = timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp);
        msg->header.stamp.sec = static_cast<int32_t>(corrected_time);
        msg->header.stamp.nanosec = static_cast<uint32_t>((corrected_time - msg->header.stamp.sec) * 1e9);
    }

    double timestamp = get_time_sec(msg->header.stamp);

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        RCLCPP_WARN(node->get_logger(), "imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();

    fastPredictIMU(timestamp,
    V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z),
    V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z));
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            printf("Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = get_time_sec(imu_buffer.front()->header.stamp);
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = get_time_sec(imu_buffer.front()->header.stamp);
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());

bool ensureDirectory(const string& path)
{
    if (path.empty()) return false;

    string current;
    size_t pos = 0;
    if (path[0] == '/')
    {
        current = "/";
        pos = 1;
    }

    while (pos <= path.size())
    {
        size_t next = path.find('/', pos);
        string part = path.substr(pos, next == string::npos ? string::npos : next - pos);
        if (!part.empty())
        {
            if (current.size() > 1 && current.back() != '/') current += "/";
            current += part;
            if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST)
            {
                return false;
            }
        }
        if (next == string::npos) break;
        pos = next + 1;
    }

    return true;
}

string resolveMapSaveDirectory()
{
    if (pcd_save_directory.empty()) return string(WORKSPACE_DIR) + "/maps/site_001";
    if (pcd_save_directory[0] == '/') return pcd_save_directory;
    return string(WORKSPACE_DIR) + "/" + pcd_save_directory;
}

string pcdChunkDirectory()
{
    string dir = resolveMapSaveDirectory() + "/pcd_chunks";
    ensureDirectory(dir);
    return dir;
}
void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = to_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = name +"/"+ "camera_init";
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(pcdChunkDirectory() + "/scans_" + to_string(pcd_index) + ".pcd");
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to " << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = to_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = name +"/"+ "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = to_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = name +"/"+ "camera_init";
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudMap)
{
    sensor_msgs::msg::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = to_ros_time(lidar_end_time);
    laserCloudMap.header.frame_id = name +"/"+ "camera_init";
    pubLaserCloudMap->publish(laserCloudMap);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pubOdomAftMapped,
                      std::unique_ptr<tf2_ros::TransformBroadcaster> & br)
{
    odomAftMapped.header.frame_id = name +"/"+ "camera_init";
    odomAftMapped.child_frame_id = name +"/"+ "body";
    odomAftMapped.header.stamp = to_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    odomAftMapped.twist.twist.linear.x = state_point.vel(0);
    odomAftMapped.twist.twist.linear.y = state_point.vel(1);
    odomAftMapped.twist.twist.linear.z = state_point.vel(2);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3 + 12;
        odomAftMapped.twist.covariance[i*6 + 0] = P(k, 12);
        odomAftMapped.twist.covariance[i*6 + 1] = P(k, 13);
        odomAftMapped.twist.covariance[i*6 + 2] = P(k, 14);
        odomAftMapped.twist.covariance[i*6 + 3] = P(k, 15);
        odomAftMapped.twist.covariance[i*6 + 4] = P(k, 16);
        odomAftMapped.twist.covariance[i*6 + 5] = P(k, 17);
    }
    pubOdomAftMapped->publish(odomAftMapped);
    // auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = odomAftMapped.header.stamp;
    transform_stamped.header.frame_id = name +"/"+ "camera_init";
    transform_stamped.child_frame_id = name +"/"+ "body";
    transform_stamped.transform.translation.x = odomAftMapped.pose.pose.position.x;
    transform_stamped.transform.translation.y = odomAftMapped.pose.pose.position.y;
    transform_stamped.transform.translation.z = odomAftMapped.pose.pose.position.z;
    transform_stamped.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    transform_stamped.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    transform_stamped.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    transform_stamped.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    br->sendTransform(transform_stamped);
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = to_ros_time(lidar_end_time);
    msg_body_pose.header.frame_id = name +"/"+ "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> distance(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, distance);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : distance[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    LaserHeightObservation height_obs;
    const bool use_laser_height = prepareLaserHeightObservation(s, height_obs);
    const int height_obs_rows = use_laser_height ? 1 : 0;

    if (effct_feat_num < 1 && !use_laser_height)
    {  
        ekfom_data.valid = false;
        printf("No Effective Points!\n");
        return;
    }

    if (effct_feat_num > 0)
    {
        res_mean_last = total_residual / effct_feat_num;
    }
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();

    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num + height_obs_rows, 12); //23
    ekfom_data.h.resize(effct_feat_num + height_obs_rows);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    if (use_laser_height)
    {
        const int row = effct_feat_num;
        ekfom_data.h_x(row, 2) = height_obs.weight;
        ekfom_data.h(row) = -height_obs.residual * height_obs.weight;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

PointCloudXYZI::Ptr transformPointCloud(PointCloudXYZI::Ptr cloud, PointPose6D* pose)
{
	PointCloudXYZI::Ptr cloud_out(new PointCloudXYZI());

	int cloud_size = cloud->size();
	cloud_out->resize(cloud_size);

	Eigen::Affine3f tf_cur = pcl::getTransformation(pose->x, pose->y, pose->z, pose->roll, pose->pitch, pose->yaw);
	
	#pragma omp parallel for num_threads(number_of_cores)
	for (int i = 0; i < cloud_size; ++i)
	{
		const auto &p_from = cloud->points[i];
		cloud_out->points[i].x = tf_cur(0,0) * p_from.x + tf_cur(0,1) * p_from.y + tf_cur(0,2) * p_from.z + tf_cur(0,3);
		cloud_out->points[i].y = tf_cur(1,0) * p_from.x + tf_cur(1,1) * p_from.y + tf_cur(1,2) * p_from.z + tf_cur(1,3);
		cloud_out->points[i].z = tf_cur(2,0) * p_from.x + tf_cur(2,1) * p_from.y + tf_cur(2,2) * p_from.z + tf_cur(2,3);
		cloud_out->points[i].intensity = p_from.intensity;
	}
	return cloud_out;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    node = std::make_shared<rclcpp::Node>("laserMapping");

	distributedMapping dm;

	// Robot info
	std::string ns = node->get_namespace();
	if(ns.length() != 2)
	{
		RCLCPP_ERROR(node->get_logger(), "Invalid robot prefix (should be either 'a-z' or 'A-Z'): %s", ns.c_str());
		rclcpp::shutdown();
		return 1;
	}
	name = ns.substr(1, 1);

	std::thread visualize_map_thread(&distributedMapping::globalMapThread, &dm);

    // Declare and get parameters
    node->declare_parameter<bool>("publish.path_en", true);
    node->declare_parameter<bool>("publish.scan_publish_en", true);
    node->declare_parameter<bool>("publish.dense_publish_en", true);
    node->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
    node->declare_parameter<int>("max_iteration", 4);
    node->declare_parameter<std::string>("common.lid_topic", "/livox/lidar");
    node->declare_parameter<std::string>("common.imu_topic", "/livox/imu");
    node->declare_parameter<bool>("common.time_sync_en", false);
    node->declare_parameter<double>("filter_size_corner", 0.5);
    node->declare_parameter<double>("filter_size_surf", 0.5);
    node->declare_parameter<double>("filter_size_map", 0.5);
    node->declare_parameter<double>("cube_side_length", 200.0);
    node->declare_parameter<double>("mapping.det_range", 260.0);
    node->declare_parameter<double>("mapping.fov_degree", 100.0);
    node->declare_parameter<double>("mapping.gyr_cov", 0.1);
    node->declare_parameter<double>("mapping.acc_cov", 0.1);
    node->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
    node->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
    node->declare_parameter<double>("preprocess.blind", 4.0);
    node->declare_parameter<int>("preprocess.lidar_type", AVIA);
    node->declare_parameter<int>("preprocess.scan_line", 6);
    node->declare_parameter<int>("preprocess.timestamp_unit", US);
    node->declare_parameter<int>("preprocess.scan_rate", 10);
    node->declare_parameter<int>("point_filter_num", 2);
    node->declare_parameter<bool>("feature_extract_enable", false);
    node->declare_parameter<bool>("runtime_pos_log_enable", false);
    node->declare_parameter<bool>("mapping.extrinsic_est_en", true);
    node->declare_parameter<bool>("mapping_backend.enable", true);
    node->declare_parameter<bool>("pcd_save.pcd_save_en", true);
    node->declare_parameter<int>("pcd_save.interval", -1);
    node->declare_parameter<std::string>("save_directory", "maps/site_001");
    node->declare_parameter<bool>("high_freq_predict.enable", true);
    node->declare_parameter<double>("high_freq_predict.max_dt", 0.02);
    node->declare_parameter<double>("high_freq_predict.max_speed", 1.0);
    node->declare_parameter<double>("high_freq_predict.max_acc", 5.0);
    node->declare_parameter<double>("high_freq_predict.velocity_lpf_alpha", 0.35);
    node->declare_parameter<bool>("high_freq_predict.fallback_to_lio_velocity", true);
    node->declare_parameter<bool>("altitude_correction.enable", true);
    node->declare_parameter<double>("altitude_correction.zero_window_s", 1.0);
    node->declare_parameter<double>("altitude_correction.max_alt_age_s", 0.15);
    node->declare_parameter<double>("altitude_correction.laser_bias_alpha", 0.01);
    node->declare_parameter<double>("altitude_correction.slow_bias_alpha", 0.003);
    node->declare_parameter<double>("altitude_correction.low_speed_threshold", 0.20);
    node->declare_parameter<double>("altitude_correction.max_tilt_rad", 0.35);
    node->declare_parameter<double>("altitude_correction.laser_jump_threshold_m", 0.30);
    node->declare_parameter<double>("altitude_correction.laser_innovation_gate_m", 0.35);
    node->declare_parameter<double>("altitude_correction.laser_suspend_s", 1.5);
    node->declare_parameter<double>("altitude_correction.laser_recover_stable_s", 0.8);
    node->declare_parameter<double>("altitude_correction.laser_recover_std_m", 0.03);
    node->declare_parameter<bool>("laser_height_update.enable", true);
    node->declare_parameter<bool>("laser_height_update.zero_world_z", true);
    node->declare_parameter<bool>("laser_height_update.use_motion_gate", false);
    node->declare_parameter<double>("laser_height_update.zero_window_s", 1.0);
    node->declare_parameter<double>("laser_height_update.max_age_s", 0.15);
    node->declare_parameter<double>("laser_height_update.cov", 0.0004);
    node->declare_parameter<double>("laser_height_update.static_cov", 0.000001);
    node->declare_parameter<double>("laser_height_update.static_speed_threshold", 0.05);
    node->declare_parameter<double>("laser_height_update.static_ref_gate_m", 0.20);
    node->declare_parameter<double>("laser_height_update.static_laser_step_gate_m", 0.03);
    node->declare_parameter<double>("laser_height_update.min_valid_laser_m", 0.0);
    node->declare_parameter<double>("laser_height_update.innovation_gate_m", 0.35);
    node->declare_parameter<double>("laser_height_update.max_laser_step_m", 0.25);
    node->declare_parameter<double>("laser_height_update.low_speed_threshold", 0.30);
    node->declare_parameter<double>("laser_height_update.max_tilt_rad", 3.14);
    node->declare_parameter<double>("laser_height_update.scale", 1.0);
    node->declare_parameter<std::vector<double>>("mapping.extrinsic_T", std::vector<double>{0.0, 0.0, 0.0});
    node->declare_parameter<std::vector<double>>("mapping.extrinsic_R", std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});

    node->get_parameter("publish.path_en", path_en);
    node->get_parameter("publish.scan_publish_en", scan_pub_en);
    node->get_parameter("publish.dense_publish_en", dense_pub_en);
    node->get_parameter("publish.scan_bodyframe_pub_en", scan_body_pub_en);
    node->get_parameter("max_iteration", NUM_MAX_ITERATIONS);
    node->get_parameter("common.lid_topic", lid_topic);
    node->get_parameter("common.imu_topic", imu_topic);
    node->get_parameter("common.time_sync_en", time_sync_en);
    node->get_parameter("filter_size_corner", filter_size_corner_min);
    node->get_parameter("filter_size_surf", filter_size_surf_min);
    node->get_parameter("filter_size_map", filter_size_map_min);
    node->get_parameter("cube_side_length", cube_len);
    double det_range_d = 260.0;
    node->get_parameter("mapping.det_range", det_range_d);
    DET_RANGE = static_cast<float>(det_range_d);
    node->get_parameter("mapping.fov_degree", fov_deg);
    node->get_parameter("mapping.gyr_cov", gyr_cov);
    node->get_parameter("mapping.acc_cov", acc_cov);
    node->get_parameter("mapping.b_gyr_cov", b_gyr_cov);
    node->get_parameter("mapping.b_acc_cov", b_acc_cov);
    node->get_parameter("preprocess.blind", p_pre->blind);
    node->get_parameter("preprocess.lidar_type", p_pre->lidar_type);
    node->get_parameter("preprocess.scan_line", p_pre->N_SCANS);
    node->get_parameter("preprocess.timestamp_unit", p_pre->time_unit);
    node->get_parameter("preprocess.scan_rate", p_pre->SCAN_RATE);
    node->get_parameter("point_filter_num", p_pre->point_filter_num);
    node->get_parameter("feature_extract_enable", p_pre->feature_enabled);
    node->get_parameter("runtime_pos_log_enable", runtime_pos_log);
    node->get_parameter("mapping.extrinsic_est_en", extrinsic_est_en);
    node->get_parameter("mapping_backend.enable", mapping_backend_enable);
    node->get_parameter("pcd_save.pcd_save_en", pcd_save_en);
    node->get_parameter("pcd_save.interval", pcd_save_interval);
    node->get_parameter("save_directory", pcd_save_directory);
    node->get_parameter("high_freq_predict.enable", high_freq_predictor.enable);
    node->get_parameter("high_freq_predict.max_dt", high_freq_predictor.max_dt);
    node->get_parameter("high_freq_predict.max_speed", high_freq_predictor.max_speed);
    node->get_parameter("high_freq_predict.max_acc", high_freq_predictor.max_acc);
    node->get_parameter("high_freq_predict.velocity_lpf_alpha", high_freq_predictor.velocity_lpf_alpha);
    node->get_parameter("high_freq_predict.fallback_to_lio_velocity", high_freq_predictor.fallback_to_lio_velocity);
    node->get_parameter("altitude_correction.enable", alt_corr.enable);
    node->get_parameter("altitude_correction.zero_window_s", alt_corr.zero_window_s);
    node->get_parameter("altitude_correction.max_alt_age_s", alt_corr.max_alt_age_s);
    node->get_parameter("altitude_correction.laser_bias_alpha", alt_corr.laser_bias_alpha);
    node->get_parameter("altitude_correction.slow_bias_alpha", alt_corr.slow_bias_alpha);
    node->get_parameter("altitude_correction.low_speed_threshold", alt_corr.low_speed_threshold);
    node->get_parameter("altitude_correction.max_tilt_rad", alt_corr.max_tilt_rad);
    node->get_parameter("altitude_correction.laser_jump_threshold_m", alt_corr.laser_jump_threshold_m);
    node->get_parameter("altitude_correction.laser_innovation_gate_m", alt_corr.laser_innovation_gate_m);
    node->get_parameter("altitude_correction.laser_suspend_s", alt_corr.laser_suspend_s);
    node->get_parameter("altitude_correction.laser_recover_stable_s", alt_corr.laser_recover_stable_s);
    node->get_parameter("altitude_correction.laser_recover_std_m", alt_corr.laser_recover_std_m);
    node->get_parameter("laser_height_update.enable", laser_height_update.enable);
    node->get_parameter("laser_height_update.zero_world_z", laser_height_update.zero_world_z);
    node->get_parameter("laser_height_update.use_motion_gate", laser_height_update.use_motion_gate);
    node->get_parameter("laser_height_update.zero_window_s", laser_height_update.zero_window_s);
    node->get_parameter("laser_height_update.max_age_s", laser_height_update.max_age_s);
    node->get_parameter("laser_height_update.cov", laser_height_update.cov);
    node->get_parameter("laser_height_update.static_cov", laser_height_update.static_cov);
    node->get_parameter("laser_height_update.static_speed_threshold", laser_height_update.static_speed_threshold);
    node->get_parameter("laser_height_update.static_ref_gate_m", laser_height_update.static_ref_gate_m);
    node->get_parameter("laser_height_update.static_laser_step_gate_m", laser_height_update.static_laser_step_gate_m);
    node->get_parameter("laser_height_update.min_valid_laser_m", laser_height_update.min_valid_laser_m);
    node->get_parameter("laser_height_update.innovation_gate_m", laser_height_update.innovation_gate_m);
    node->get_parameter("laser_height_update.max_laser_step_m", laser_height_update.max_laser_step_m);
    node->get_parameter("laser_height_update.low_speed_threshold", laser_height_update.low_speed_threshold);
    node->get_parameter("laser_height_update.max_tilt_rad", laser_height_update.max_tilt_rad);
    node->get_parameter("laser_height_update.scale", laser_height_update.scale);
    high_freq_predictor.max_dt = std::max(0.0, high_freq_predictor.max_dt);
    high_freq_predictor.max_speed = std::max(0.0, high_freq_predictor.max_speed);
    high_freq_predictor.max_acc = std::max(0.0, high_freq_predictor.max_acc);
    high_freq_predictor.velocity_lpf_alpha = std::clamp(high_freq_predictor.velocity_lpf_alpha, 0.0, 1.0);
    alt_corr.zero_window_s = std::max(0.0, alt_corr.zero_window_s);
    alt_corr.max_alt_age_s = std::max(0.0, alt_corr.max_alt_age_s);
    alt_corr.laser_bias_alpha = std::clamp(alt_corr.laser_bias_alpha, 0.0, 1.0);
    alt_corr.slow_bias_alpha = std::clamp(alt_corr.slow_bias_alpha, 0.0, 1.0);
    alt_corr.low_speed_threshold = std::max(0.0, alt_corr.low_speed_threshold);
    alt_corr.max_tilt_rad = std::max(0.0, alt_corr.max_tilt_rad);
    alt_corr.laser_jump_threshold_m = std::max(0.0, alt_corr.laser_jump_threshold_m);
    alt_corr.laser_innovation_gate_m = std::max(0.0, alt_corr.laser_innovation_gate_m);
    alt_corr.laser_suspend_s = std::max(0.0, alt_corr.laser_suspend_s);
    alt_corr.laser_recover_stable_s = std::max(0.0, alt_corr.laser_recover_stable_s);
    alt_corr.laser_recover_std_m = std::max(0.0, alt_corr.laser_recover_std_m);
    laser_height_update.zero_window_s = std::max(0.0, laser_height_update.zero_window_s);
    laser_height_update.max_age_s = std::max(0.0, laser_height_update.max_age_s);
    laser_height_update.cov = std::max(1e-9, laser_height_update.cov);
    laser_height_update.static_cov = std::max(1e-9, laser_height_update.static_cov);
    laser_height_update.static_speed_threshold = std::max(0.0, laser_height_update.static_speed_threshold);
    laser_height_update.static_ref_gate_m = std::max(0.0, laser_height_update.static_ref_gate_m);
    laser_height_update.static_laser_step_gate_m = std::max(0.0, laser_height_update.static_laser_step_gate_m);
    if (!std::isfinite(laser_height_update.min_valid_laser_m))
    {
        laser_height_update.min_valid_laser_m = 0.0;
    }
    laser_height_update.innovation_gate_m = std::max(0.0, laser_height_update.innovation_gate_m);
    laser_height_update.max_laser_step_m = std::max(0.0, laser_height_update.max_laser_step_m);
    laser_height_update.low_speed_threshold = std::max(0.0, laser_height_update.low_speed_threshold);
    laser_height_update.max_tilt_rad = std::max(0.0, laser_height_update.max_tilt_rad);
    node->get_parameter("mapping.extrinsic_T", extrinT);
    node->get_parameter("mapping.extrinsic_R", extrinR);

    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<" "<<p_pre->N_SCANS<<endl;
    
    path.header.stamp = node->now();
    path.header.frame_id = name +"/"+ "camera_init";

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001);
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS2 subscribe initialization ***/
    rclcpp::QoS qos(rclcpp::KeepLast(200000));
    qos.best_effort();

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl;
#ifdef USE_LIVOX_ROS_DRIVER2
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_livox;
    if (p_pre->lidar_type == AVIA) {
        sub_livox = node->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            lid_topic, qos, livox_pcl_cbk);
    } else
#endif
    {
        sub_pcl = node->create_subscription<sensor_msgs::msg::PointCloud2>(
            lid_topic, qos, standard_pcl_cbk);
    }

    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, qos, imu_cbk);
    auto sub_altitude = node->create_subscription<quadrotor_msgs::msg::Altitude>(
        "altitude_raw", rclcpp::QoS(20).best_effort(), altitudeCallback);

    auto cloud_qos = rclcpp::QoS(1).best_effort().durability_volatile();
    auto pubLaserCloudFull = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_registered", cloud_qos);
    auto pubLaserCloudFull_body = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_registered_body", cloud_qos);
    auto pubLaserCloudEffect = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_effected", cloud_qos);
    auto pubLaserCloudMap = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "Laser_map", cloud_qos);

    auto odom_qos = rclcpp::QoS(1).best_effort();
    auto pubOdomAftMapped = node->create_publisher<nav_msgs::msg::Odometry>(
        "Odometry", odom_qos);
    odomHigh_speed = node->create_publisher<nav_msgs::msg::Odometry>(
        "Odom_high_fre", odom_qos);

    auto path_qos = rclcpp::QoS(5).best_effort();
    auto pubPath = node->create_publisher<nav_msgs::msg::Path>(
        "path", path_qos);
    auto tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*node);

//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    rclcpp::Rate rate(5000);
    while (rclcpp::ok())
    {
        if (flg_exit) break;
        rclcpp::spin_some(node);
        if(sync_packages(Measures)) 
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                continue;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                printf("No point, skip this scan\n");
                continue;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;

            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                    cout<<"[ mapping ]: ikdtree initialized with "<<feats_down_size<<" points, map valid: "<<ikdtree.validnum()<<endl;
                }
                else
                {
                    cout<<"[ mapping ]: ikdtree init skipped, feats_down_size="<<feats_down_size<<endl;
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                printf("No point, skip this scan!\n");
                continue;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            if(mapping_backend_enable)
            {
			    /*** dcl-slam ***/
                gtsam::Pose3 pose_to = Pose3(
                        Rot3::Quaternion(state_point.rot.coeffs()[3], state_point.rot.coeffs()[0],
                        state_point.rot.coeffs()[1], state_point.rot.coeffs()[2]),
                        Point3(state_point.pos(0), state_point.pos(1), state_point.pos(2)));
                if(dm.saveFrame(pose_to) == true)
                {
                    // keyframe
                    pcl::PointCloud<pcl::PointXYZI>::Ptr keyframe(new pcl::PointCloud<pcl::PointXYZI>());
                    pcl::copyPointCloud(*feats_undistort, *keyframe);

                    dm.performDistributedMapping(pose_to, keyframe, rclcpp::Time(to_ros_time(lidar_end_time)));

                    if(dm.updatePoses())
                    {
                        // surrounding poses
                        pcl::PointCloud<pcl::PointXYZI>::Ptr surrounding_keyposes(new pcl::PointCloud<pcl::PointXYZI>());
                        static double search_radius = 5;
                        std::vector<int> indice;
                        std::vector<float> distance;
                        kdtree_surrounding_keyposes->setInputCloud(dm.getLocalKeyposesCloud3D()); 
                        kdtree_surrounding_keyposes->radiusSearch(
                            dm.getLocalKeyposesCloud3D()->back(), search_radius, indice, distance);
                        for(int i = 0; i < (int)indice.size(); ++i)
                        {
                            int index = indice[i];
                            surrounding_keyposes->push_back(dm.getLocalKeyposesCloud3D()->points[index]);
                        }

                        // surrounding map
                        PointCloudXYZI::Ptr surrounding_map(new PointCloudXYZI());
                        for(int i = 0; i < (int)surrounding_keyposes->size(); ++i)
                        {
                            int key = surrounding_keyposes->points[i].intensity;
                            PointCloudXYZI::Ptr keyframe_tmp2(new PointCloudXYZI());
                            PointCloudXYZI::Ptr keyframesTmp2(new PointCloudXYZI());
                            pcl::copyPointCloud(dm.getLocalKeyframe(key), *keyframesTmp2);
                            downSizeFilterMap.setInputCloud(keyframesTmp2);
                            downSizeFilterMap.filter(*keyframe_tmp2);

                            *surrounding_map += *transformPointCloud(keyframe_tmp2, &(dm.getLocalKeyposesCloud6D()->points[key]));
                        }
                        // downsample
                        downSizeFilterMap.setInputCloud(surrounding_map);
                        downSizeFilterMap.filter(*surrounding_map);

                        // recontruct ikd tree
                        ikdtree.reconstruct(surrounding_map->points);
                    }
                    // save updated transform
                    state_ikfom state_updated = kf.get_x();
                    gtsam::Pose3 latest_estimate = dm.getLatestEstimate();
                    Eigen::Quaterniond lastPoseQuat(
                        latest_estimate.rotation().toQuaternion().w(),
                        latest_estimate.rotation().toQuaternion().x(),
                        latest_estimate.rotation().toQuaternion().y(),
                        latest_estimate.rotation().toQuaternion().z());
                    Eigen::Vector3d lastPoseQuatPos(
                        latest_estimate.translation().x(),
                        latest_estimate.translation().y(),
                        latest_estimate.translation().z());
                    state_updated.rot = lastPoseQuat;
                    state_updated.pos = lastPoseQuatPos;
                    kf.change_x(state_updated);

                    dm.makeDescriptors();

                    dm.publishPath();
                }
                dm.publishTransformation(rclcpp::Time(to_ros_time(lidar_end_time)));
			    /*** dcl-slam ***/
            }

            updateLatestStates();

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped, tf_broadcaster);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }

        rate.sleep();
    }

	visualize_map_thread.join();

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(pcdChunkDirectory() + "/" + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to " << all_points_dir << endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
