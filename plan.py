import subprocess
import argparse
import numpy as np
import rospy
import threading  # 确保导入 threading 模块


from franka_robot import FrankaRobot
from collision_boxes_publisher import CollisionBoxesPublisher
from rrt import RRT
from rrt_connect import RRTConnect
from prm import PRM
from ob_prm import OBPRM


def str2bool(v):
    if isinstance(v, bool):
        return v
    if v.lower() in ('yes', 'true', 't', 'y', '1'):
        return True
    elif v.lower() in ('no', 'false', 'f', 'n', '0'):
        return False
    else:
        raise argparse.ArgumentTypeError('Boolean value expected.')


if __name__ == '__main__':
    rospy.init_node('planner')  # 确保 ROS 节点在任何操作之前初始化
    
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', '-s', type=int, default=0)
    parser.add_argument('--rrt', '-rrt', type=str2bool, const=True, nargs='?', default=False, help="Use RRT?")
    parser.add_argument('--rrtc', '-rrtc', type=str2bool, const=True, nargs='?', default=False, help="Use RRT-Connect?")
    parser.add_argument('--prm', '-prm', type=str2bool, const=True, nargs='?', default=False, help="Use PRM?")
    parser.add_argument('--obprm', '-obprm', type=str2bool, const=True, nargs='?', default=False, help="Use OBPRM?")
    parser.add_argument('--map2', '-map2', type=str2bool, const=True, nargs='?', default=False, help="Use map 2?")
    parser.add_argument('--map3', '-map3', type=str2bool, const=True, nargs='?', default=False, help="Use map 3?")
    parser.add_argument('--reuse_graph', '-reuse_graph', type=str2bool, const=True, nargs='?', default=False, help="Reuse the graph for PRM?")
    args = parser.parse_args()

    # Kill the joint_state_publisher node if it is running
    
    try:
        subprocess.run(['rosnode', 'kill', '/joint_state_publisher'], check=True)
    except subprocess.CalledProcessError as e:
        print("joint_state_publisher node was not running or could not be killed.")

    np.random.seed(args.seed)
    fr = FrankaRobot()

    rospy.init_node('planner')

    # 使用线程异步处理 ROS 回调
    def ros_spin():
        rospy.spin()

    ros_spin_thread = threading.Thread(target=ros_spin)
    ros_spin_thread.start()

    '''
    TODO: Replace obstacle box w/ the box specs in your workspace:
    [x, y, z, r, p, y, sx, sy, sz]
    '''
    boxes = np.array([
        [0.5, 0, 0.5, 0, 0, 0, 0.21, 0.41, 1],  # 原有障碍物
        [0, 0, -0.05, 0, 0, 0, 1, 1, 0.1]  # 新的障碍物
    ])




    def is_in_collision(joints):
        if fr.check_self_collision(joints):
            return True
        for box in boxes:
            if fr.check_box_collision(joints, box):
                return True
        return False


    desired_ee_rp = fr.ee(fr.home_joints)[3:5]


    def ee_upright_constraint(q):
        '''
        TODO: Implement constraint function and its gradient.

        This constraint should enforce the end-effector stays upright.
        Hint: Use the roll and pitch angle in desired_ee_rp. The end-effector is upright in its home state.

        Input:
            q - a joint configuration

        Output:
            err - a non-negative scalar that is 0 when the constraint is satisfied
            grad - a vector of length 6, where the ith element is the derivative of err w.r.t. the ith element of ee
        '''
        ee = fr.ee(q)
        err = np.sum((np.asarray(desired_ee_rp) - np.asarray(ee[3:5])) ** 2)
        grad = np.asarray([0, 0, 0, 2 * (ee[3] - desired_ee_rp[0]), 2 * (ee[4] - desired_ee_rp[1]), 0])
        return err, grad

    def get_plan_quality(plan):
        dist = 0
        for i in range(len(plan) - 1):
            dist += np.linalg.norm(np.array(plan[i+1]) - np.array(plan[i]))
        return dist
        
    def write_joint_angles_to_file(joints, filename='joint_angles.txt', is_first_write=False):
    	"""
    	Write the joint angles to a file. If it's the first write, add a header.
   	 """
    	with open(filename, 'a') as file:
            if is_first_write:
                file.write("Joint1, Joint2, Joint3, Joint4, Joint5, Joint6, Joint7\n")
            file.write(','.join([f"{angle:.6f}" for angle in joints]) + '\n')

    def write_ee_pose_to_file(ee_pose, filename='ee_pose.txt', is_first_write=False):
        """
        Write the end-effector position and orientation (pose) to a file. If it's the first write, add a header.
        """
        with open(filename, 'a') as file:
            if is_first_write:
                file.write("X, Y, Z, Roll, Pitch, Yaw\n")
            file.write(','.join([f"{pose_element:.6f}" for pose_element in ee_pose]) + '\n')


    '''
    TODO: Fill in start and target joint positions
    '''
    joints_start = np.array([-0.761, 0.511, -0.317, -1.069, 0.152, 1.569, 0.427])
    # joints_start = np.array([-np.deg2rad(45), 3*np.pi/8, 0, -np.pi / 8, 0, np.pi / 2, np.pi / 4])
    joints_target = np.array([0.865, 0.833, 0.438, -0.542, -0.334, 1.332, 1.556])
    # joints_target = np.array([-np.deg2rad(45), 0, 0, -np.pi / 4, 0, np.pi / 4, np.pi / 4])
    
    # 设置机械臂速度和加速度限制
    fr.group.set_max_velocity_scaling_factor(0.2)  # 限制最大速度为20%
    fr.group.set_max_acceleration_scaling_factor(0.1)  # 限制最大加速度为10%
    
    # 让机械臂移动到 joints_start
    print("Moving robot to the start position...")
    current_joints = fr.get_current_joints()  # 获取当前关节位置
    intermediate_positions = np.linspace(current_joints, joints_start, num=10)  # 分成 步

    for pos in intermediate_positions:
        result = fr.move_to_joints(pos, time_to_reach=3.0)  # 每步花费3秒
        if not result:
            print("Failed to move robot to intermediate position.")
            break


    if args.rrt:
        print("RRT: RRT planner is selected!")
        planner = RRT(fr, is_in_collision)
    elif args.rrtc:
        print("RRTC: RRT Connect planner is selected!")
        planner = RRTConnect(fr, is_in_collision)
    elif args.prm:
        print("PRM: PRM planner is selected!")
        planner = PRM(fr, is_in_collision)
    elif args.obprm:
        print("OB_PRM: OB_PRM planner is selected!")
        planner = OBPRM(fr, is_in_collision)

    constraint = ee_upright_constraint
    if args.prm or args.obprm:
        plan = planner.plan(joints_start, joints_target, constraint, args)
    else:
        plan = planner.plan(joints_start, joints_target, constraint)

    path_quality = get_plan_quality(plan)
    print("Path quality: {}".format(path_quality))

    collision_boxes_publisher = CollisionBoxesPublisher('collision_boxes')
    rate = rospy.Rate(10)
    
    i = 0
    first_write = True  # Set this flag to track whether it's the first write
    while not rospy.is_shutdown() and i < len(plan):
        rate.sleep()
        # joints = plan[i % len(plan)]
        joints = plan[i]
        
        # 获取末端执行器姿态
        ee_pose = fr.ee(joints)  # 获取当前关节配置下的末端执行器位姿
    
        # 将关节角度写入文件
        write_joint_angles_to_file(joints, is_first_write=first_write)
    
        # 将末端执行器位姿写入文件
        write_ee_pose_to_file(ee_pose, is_first_write=first_write)
    
        # 之后将首次写入标志设为 False
        first_write = False
        
        # 将关节位置发送给真实机械臂
        result = fr.move_to_joints(joints)
        if result:
            print(f"Successfully moved to step {i}")
        else:
            print(f"Failed to move to step {i}")
        
        # fr.publish_joints(joints)
        fr.publish_collision_boxes(joints)
        collision_boxes_publisher.publish_boxes(boxes)
        
        i += 1
        
    # 当到达最后一步时打印成功消息
    if np.allclose(joints, joints_target, atol=1e-2):
        print("Successfully moved to joints_target")
    else:
        print("Failed to move to joints_target")
