#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Point, Quaternion, Twist, Vector3, PoseStamped
from tf.transformations import euler_from_quaternion
from sensor_msgs.msg import Imu, LaserScan
from math import pi, sin, cos, isinf
from visualization_msgs.msg import MarkerArray, Marker
import tf

import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial import KDTree


class Search():
    def __init__(self):
        rospy.init_node("gauss_search")

        self.rate = rospy.Rate(10)
        self.rng = np.ndarray([10,10])
        self.pos = Point()
        self.grid = {}
        self.weights = {}
        self.grids = []
        self.markers = MarkerArray()
        self.id = 0
        self.yaw = 0
        self.current_grid = ""
        self.tree = KDTree(np.array([(1,1)]))
        self.counter = 0
        self.cost_grids = set()
        self.range = 3
        self.last_goal = MoveBaseGoal()
        self.goal_start_time = None
        self.elapsed_time = 0

        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.client.wait_for_server()

        rospy.Subscriber("/odometry/wheel", Odometry, self.odom_cb)
        rospy.Subscriber("/imu/data", Imu, self.imu_cb)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb)

        self.marker_pub = rospy.Publisher('/weight_markers', MarkerArray, queue_size=100)
        self.pos_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=100)

        self.create_distribution()
        


    def create_distribution(self):
        # Define grid size
        size = 100  
        sigma = size / 6  # Scale sigma relative to grid size

        # Create coordinate grid
        x = np.linspace(0, size-1, size)  # X goes Up
        y = np.linspace(size-1, 0, size)  # Y goes Right
        X, Y = np.meshgrid(x, y)

        # 2D Gaussian function centered at the middle
        # Z = np.exp(-((X - size/2)**2 + (Y - size/2)**2) / (2 * sigma**2))
        size = 100
        lam = 5.0 

        # Generate a 2D array where each pixel is a random Poisson variable
        Z = np.random.poisson(lam, size=(size, size))


        # Normalize values between 0 and 1
        Z = (Z - np.min(Z)) / (np.max(Z) - np.min(Z))

        # Transpose to make X go UP and Y go Left
        Z = Z.T  

        self.rng = Z

        self.assign_values()

        # # Plot the grid
        # plt.imshow(self.rng, cmap='viridis', origin='upper')

        # # Correct tick labels
        # plt.xticks(ticks=np.linspace(0, size-1, 5), labels=np.linspace(size-1, 0, 5, dtype=int))
        # plt.yticks(ticks=np.linspace(0, size-1, 5), labels=np.linspace(0, size-1, 5, dtype=int))

        # # Swap labels to reflect the new axis orientation
        # plt.xlabel("Y-axis (<--)")
        # plt.ylabel("X-axis (-->)")
        # plt.colorbar(label="Assigned Value")
        # plt.title(f"2D Gaussian Distribution Over {size}x{size} Grid (X Up, Y Sideways)")
        # plt.show()

    def assign_values(self):
        initial_odom:Odometry = rospy.wait_for_message("/odometry/wheel", Odometry)
        initial_point = initial_odom.pose.pose.position
        self.pos = initial_odom.pose.pose.position

        current_x = 0
        current_y = 0
        for i in range(0,100):
            current_x = self.pos.x + 1/10*i
            for k in range(0,100):
                self.grid[f"{i},{k}"] = Point(current_x,current_y,0)
                current_y = self.pos.y + 1/10*k

                self.weights[f"{i},{k}"] = self.rng[i][k]

        grid_points = np.array([(p.x, p.y) for p in self.grid.values()])
        self.tree = KDTree(grid_points)
        self.grids = list(self.grid.keys())

        self.publish_markers()
        self.run()

        # [print(f"{key}: {value}") for key, value in self.grid.items()]
        # print(self.weights[f"{50},{50}"])

    def detect_grid(self):
        positions = list(self.grid.values())

        dist, index = self.tree.query([self.pos.x, self.pos.y])

        self.current_grid = self.grids[index]
        # print(f"{self.current_grid}")

        
        for k in range(-45,46):
            dir = np.array([cos(self.yaw), sin(self.yaw),0]) 
            rad = np.deg2rad(k)
            new_dir = np.array([(dir[0] * cos(rad)) + (dir[1] * -sin(rad)), (dir[0] * sin(rad)) + (dir[1] * cos(rad)), 0])
            for i in range(0,int(10*self.range)):
                pos = Point()
                pos.x = self.pos.x + new_dir[0]*i*0.1
                pos.y = self.pos.y + new_dir[1]*i*0.1
                
                dist, index = self.tree.query([pos.x, pos.y])

                if self.grids[index] in self.cost_grids:
                    self.weights[self.grids[index]] = 0
                    break # prevent deleting behind objects
                else:
                    self.weights[self.grids[index]] = 0
                    # print(f"Zeroed {grids[index]} --> {self.weights[grids[index]]}")

        # self.cost_grids.clear()

        # Convert dictionary to a list of (key, value) pairs
        weight_pairs = list(self.weights.items())
        
        # Sort in descending order
        sorted_weight_pairs = self.quick_sort_pairs_desc(weight_pairs)

        # Reconstruct sorted self.weights and self.grids
        weights = {key: value for key, value in sorted_weight_pairs}
        grids = [key for key, _ in sorted_weight_pairs]  # Maintain order consistency
        dist, index = self.tree.query([self.grid[grids[0]].x, self.grid[grids[0]].y])

        self.publish_goal(self.grid[grids[0]].x, self.grid[grids[0]].y, grid=self.grids[index])

    def quick_sort_pairs_desc(self, pairs):
        if len(pairs) <= 1:
            return pairs  # Base case: already sorted

        pivot = pairs[len(pairs) // 2][1]  # Choose pivot based on weight value
        left = [pair for pair in pairs if pair[1] > pivot]  # Higher values first
        middle = [pair for pair in pairs if pair[1] == pivot]
        right = [pair for pair in pairs if pair[1] < pivot]

        return self.quick_sort_pairs_desc(left) + middle + self.quick_sort_pairs_desc(right)
    

    def odom_cb(self, msg:Odometry):
        self.pos = msg.pose.pose.position

    def scan_cb(self, msg:LaserScan):
        for i in range(0, len(msg.ranges)):
            if not isinf(msg.ranges[i]):
                dir1 = np.array([cos(self.yaw), sin(self.yaw),0]) 
                dir = np.array([(dir1[0] * cos(msg.angle_min)) + (dir1[1] * -sin(msg.angle_min)), (dir1[0] * sin(msg.angle_min)) + (dir1[1] * cos(msg.angle_min)), 0])
                rad = i*msg.angle_increment
                new_dir = np.array([(dir[0] * cos(rad)) + (dir[1] * -sin(rad)), (dir[0] * sin(rad)) + (dir[1] * cos(rad)), 0])
                vector = msg.ranges[i] * new_dir

                pos = Point()
                pos.x = self.pos.x + vector[0]
                pos.y = self.pos.y + vector[1]
                
                dist, index = self.tree.query([pos.x, pos.y])
                
                if (index <= len(self.grids)-1): self.cost_grids.add(self.grids[index])
                

        # print(self.cost_grids)
        
    def imu_cb(self, msg:Imu):
        self.yaw = euler_from_quaternion([msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w])[2]


    def publish_markers(self):
        self.markers.markers = []
        marker = Marker()
        marker.header.frame_id = 'odom' 
        marker.action = marker.DELETEALL

        self.markers.markers.append(marker)
        self.marker_pub.publish(self.markers)
        rospy.sleep(1.)
        
        counter = 0
        self.markers.markers = []
        for i in range(0,100):
            for k in range(0,100):
                marker = Marker()
                marker.header.frame_id = 'odom'
                marker.action = marker.ADD 
                marker.scale.x = 0.4
                marker.scale.y = 0.4 
                marker.scale.z = (10 * self.weights[f"{i},{k}"])/2
                marker.type = marker.CYLINDER
                marker.color.a = 1 
                marker.color.r = 0.89
                marker.color.g = 0.24
                marker.color.b = 0.58
                
                marker.pose.position.x = self.grid[f"{i},{k}"].x
                marker.pose.position.y = self.grid[f"{i},{k}"].y
                marker.pose.position.z = (10 * self.weights[f"{i},{k}"])/4
                marker.pose.orientation.x = 0
                marker.pose.orientation.y = 0
                marker.pose.orientation.z = 0
                marker.pose.orientation.w = 1
                marker.id = counter
                counter += 1
                
                self.markers.markers.append(marker)
        self.marker_pub.publish(self.markers)


    def publish_goal(self, x, y, z=0, yaw=0, roll=0, pitch=0, grid = ""):
        quaternion = tf.transformations.quaternion_from_euler(roll, pitch, yaw)

        goal = PoseStamped()
        goal.header.frame_id = 'odom' 
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.x = quaternion[0]
        goal.pose.orientation.y = quaternion[1]
        goal.pose.orientation.z = quaternion[2]
        goal.pose.orientation.w = quaternion[3]

        # self.pos_pub.publish(goal)


        # Send goal with timeout
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'odom'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.w = 1.0

        if self.last_goal and (self.last_goal.target_pose.pose.position.x == x and self.last_goal.target_pose.pose.position.y == y):
            print(self.elapsed_time)
        else:
            self.goal_start_time = rospy.Time.now()
            self.client.send_goal(goal)

        self.last_goal = goal
        timeout = 10

        if self.goal_start_time == None:
            self.goal_start_time = rospy.Time.now()
        else:
            self.elapsed_time = rospy.Time.now().to_sec() - self.goal_start_time.to_sec()

        if self.elapsed_time >= timeout:
            self.client.cancel_goal()
            self.weights[grid] = 0
            self.goal_start_time = None
            self.elapsed_time = 0
            rospy.logwarn("Timed out achieving goal")

        
    def run(self):
        while not rospy.is_shutdown():
            # # Convert dictionary to a list of (key, value) pairs
            # weight_pairs = list(self.weights.items())

            # # Sort in descending order
            # sorted_weight_pairs = self.quick_sort_pairs_desc(weight_pairs)

            # # Reconstruct sorted self.weights and self.grids
            # weights = {key: value for key, value in sorted_weight_pairs}
            # grids = [key for key, _ in sorted_weight_pairs]  # Maintain order consistency

            if self.counter == 30:
                self.publish_markers()
                rospy.logwarn("Updated")
                # self.publish_goal(self.grid[grids[0]].x, self.grid[grids[0]].y) 
                self.counter = 0
            else:
                self.counter += 1

            self.detect_grid()
            self.rate.sleep()



if __name__ == '__main__':
    Search()

#insertion sort