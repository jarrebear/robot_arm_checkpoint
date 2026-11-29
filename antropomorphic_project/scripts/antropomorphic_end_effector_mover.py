#!/usr/bin/env python3
import rospy
from planar_3dof_control.msg import EndEffector
from geometry_msgs.msg import Vector3

import ik_antropomorphic_arm
import move_joints
import rviz_marker

MarkerBasics = rviz_marker.context['MarkerBasics']
inverse_kinematics = ik_antropomorphic_arm.context['inverse_kinematics']
JointMover = move_joints.context['JointMover']

class AntropomorphicEndEffectorMover(object):

    def __init__(self, wait_reach_goal=True):

        # Start the RVIZ marker pblisher
        self.markerbasics_object = MarkerBasics()
        self.unique_marker_index = 0

        # We start the mover
        self.robot_mover = JointMover()
        # We subscribe to a topic for EE Pose commands

        ee_pose_commands_topic = "/ee_pose_commands"

        rospy.Subscriber(ee_pose_commands_topic, EndEffector, self.ee_pose_commands_clb)   

        ee_pose_commands_data = None

        while ee_pose_commands_data is None and not rospy.is_shutdown():
            try:
                ee_pose_commands_data = rospy.wait_for_message(ee_pose_commands_topic, EndEffector, timeout=0.5)
            except:
                rospy.logwarn("Waiting for first EE command Pose in topic =" + str(ee_pose_commands_topic))
                pass
        
        self.Pee_x = ee_pose_commands_data.ee_xy_theta.x
        self.Pee_y = ee_pose_commands_data.ee_xy_theta.y
        self.Pee_z = ee_pose_commands_data.ee_xy_theta.z

        self.elbow_pol = ee_pose_commands_data.elbow_policy.data        


        # We susbcribe to the Real P_3 pose
        end_effector_real_pose_topic = "/end_effector_real_pose"
        rospy.Subscriber(end_effector_real_pose_topic, Vector3, self.end_effector_real_pose_clb)
        end_effector_real_pose_data = None
        while end_effector_real_pose_data is None and not rospy.is_shutdown():
            try:
                end_effector_real_pose_data = rospy.wait_for_message(end_effector_real_pose_topic, Vector3, timeout=0.5)
            except:
                rospy.logwarn("Waiting for first EE command Pose in topic =" + str(end_effector_real_pose_topic))
                pass
        
        self.Pee_x_real = end_effector_real_pose_data.x
        self.Pee_y_real = end_effector_real_pose_data.y
        self.Pee_z_real = end_effector_real_pose_data.z

    def end_effector_real_pose_clb(self,msg):

        self.Pee_x_real = msg.x
        self.Pee_y_real = msg.y
        self.Pee_z_real = msg.z

        rospy.loginfo("Pxx_REAL=["+str(self.Pee_x_real)+","+str(self.Pee_y_real)+","+str(self.Pee_z_real)+"]")
        rospy.loginfo("Pxx_OBJE=["+str(self.Pee_x)+","+str(self.Pee_y)+","+str(self.Pee_z)+"]")

    def ee_pose_commands_clb(self, msg):

        self.Pee_x = msg.ee_xy_theta.x
        self.Pee_y = msg.ee_xy_theta.y
        self.Pee_z = msg.ee_xy_theta.z

        self.elbow_pol = msg.elbow_policy.data

        r2 = 1.0
        r3 = 1.0

        solutions = inverse_kinematics(self.Pee_x, self.Pee_y, self.Pee_z, r2, r3, print_cmd=False)

        policy1, policy2 = self.elbow_pol.split("-", 1)

        if (policy1 == "plus") and (policy2 == "plus"):
            chosen_solution = solutions[0]
        elif (policy1 == "plus") and (policy2 == "minus"):
            chosen_solution = solutions[1]
        elif (policy1 == "minus") and (policy2 == "plus"):
            chosen_solution = solutions[2]
        elif (policy1 == "minus") and (policy2 == "minus"):
            chosen_solution = solutions[3]
        else:
            rospy.logerr("Invalid elbow policy: " + self.elbow_pol)
            return

        if (chosen_solution["possible_solution"] == True):
            theta_1 = chosen_solution["theta1"]
            theta_2 = chosen_solution["theta2"]
            theta_3 = chosen_solution["theta3"]

            self.robot_mover.move_all_joints(theta_1, theta_2, theta_3)
            self.markerbasics_object.publish_point(self.Pee_x, self.Pee_y, self.Pee_z, index=self.unique_marker_index)
            self.unique_marker_index += 1 
        else:
            rospy.logerr("NO POSSIBLE SOLUTION FOUND, Robot Cant reach that pose")
    
def main():
    rospy.init_node('antropomorphic_end_effector_mover')

    antropomorphic_object = AntropomorphicEndEffectorMover()
    rospy.spin()



if __name__ == '__main__':
    main()