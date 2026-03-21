import argparse
from frankapy import FrankaArm
from frankapy.franka_constants import FrankaConstants as FC
from autolab_core import RigidTransform

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--use_pose', '-u', action='store_true')
    parser.add_argument('--close_gripper', '-c', action='store_true')
    parser.add_argument('--with_gripper', '-g', action='store_true')
    parser.add_argument('--robot_num', '-n', type=int, default=1, help='Robot number to use (default: 1)')
    args = parser.parse_args()

    print('Starting robot')
    fa = FrankaArm(with_gripper=args.with_gripper, robot_num=args.robot_num)

    if args.use_pose:
        print('Reset with pose')
        fa.reset_pose()
    else:
        print('Reset with joints')
        fa.reset_joints()
        
    if args.with_gripper:
        print('Configuring gripper')
        if args.close_gripper:
            print('Closing Grippers')
            fa.close_gripper()
        else:
            print('Opening Grippers')
            fa.open_gripper()
    
    new_pose = FC.HOME_POSE.copy() 
    print(new_pose)
    new_pose.translation[2] -= 0.2
    fa.goto_pose(new_pose)