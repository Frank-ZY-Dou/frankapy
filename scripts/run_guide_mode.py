import argparse
from frankapy import FrankaArm

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--time', '-t', type=float, default=100)
    parser.add_argument('--open_gripper', '-o', action='store_true')
    parser.add_argument('--with_gripper', '-g', action='store_true')
    parser.add_argument('--robot_num', '-n', type=int, default=1, help='Robot number to use (default: 1)')

    args = parser.parse_args()

    print('Starting robot')
    fa = FrankaArm(with_gripper=args.with_gripper, robot_num=args.robot_num)
    
    if args.open_gripper:
        fa.open_gripper()
    print('Applying 0 force torque control for {}s'.format(args.time))
    fa.run_guide_mode(args.time)