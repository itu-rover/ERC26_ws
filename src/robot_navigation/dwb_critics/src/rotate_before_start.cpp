#include <dwb_critics/rotate_before_start.h>
#include <pluginlib/class_list_macros.h>
#include <angles/angles.h>
#include <dwb_critics/rotate_to_goal.h>
#include <nav_2d_utils/parameters.h>


PLUGINLIB_EXPORT_CLASS(dwb_critics::RotateBeforeStartCritic, dwb_local_planner::TrajectoryCritic)

inline double hypot_sq(double dx, double dy)
{
  return dx * dx + dy * dy;
}

namespace dwb_critics
{
    void RotateBeforeStartCritic::onInit(){
        //get parameters and indicate that we are at the start of the navigation.
        ROS_WARN_NAMED("RotateBeforeStart", "Basliyoz haaa");
        start_yaw_tolerance_ = nav_2d_utils::searchAndGetParam(critic_nh_, "start_yaw_tolerance", 0.5);
        start_yaw_tolerance_sq = start_yaw_tolerance_ * start_yaw_tolerance_;
        is_start_ = true;
    }

    void RotateBeforeStartCritic::reset(){
        ROS_WARN_NAMED("RotateBeforeStart", "reset works");
        is_start_ = true;
    }
bool RotateBeforeStartCritic::prepare(const geometry_msgs::Pose2D& pose, const nav_2d_msgs::Twist2D& vel, 
                                      const geometry_msgs::Pose2D& goal, const nav_2d_msgs::Path2D& global_plan) {
    current_pose_ = pose;
    
    if (is_start_) {
        if (global_plan.poses.size() < 2) return true; // Yeterli veri yok

        start_pose_ = global_plan.poses[0];
        // 10. indeksi kontrol ederek al, yoksa sonuncu pose'u al
        size_t index = std::min((size_t)10, global_plan.poses.size() - 1);
        start_pose_2 = global_plan.poses[index];
        
        start_yaw_ = atan2(start_pose_2.y - start_pose_.y, start_pose_2.x - start_pose_.x);

        double dist_to_goal_sq = hypot_sq(pose.x - goal.x, pose.y - goal.y);
        double yaw_diff = fabs(angles::shortest_angular_distance(pose.theta, start_yaw_));

        // Eğer hedefe çok yakınsak veya açı zaten uygunsa dönme modundan çık
        if (dist_to_goal_sq <= start_yaw_tolerance_sq || yaw_diff < 0.2) {
            is_start_ = false;
        }
    }
    return true;
}

double RotateBeforeStartCritic::scoreTrajectory(const dwb_msgs::Trajectory2D& traj) {
    if (!is_start_) return 0.0;

    double yaw_diff = fabs(angles::shortest_angular_distance(current_pose_.theta, start_yaw_));

    // Robot hareket etmeye çalışıyorsa (linear x veya y > 0) büyük ceza ver
    // Sadece yerinde dönmeye zorla
    if (std::abs(traj.velocity.x) > 0.01 || std::abs(traj.velocity.y) > 0.01) {
        return 1000.0; // Ağır ceza
    }

    // Açı farkı hala büyükse ve robot dönmüyorsa ceza ver
    if (yaw_diff > 0.1 && std::abs(traj.velocity.theta) < 0.2) {
        return 500.0;
    }

    return yaw_diff; 
}
}//namespace dwb_critics
