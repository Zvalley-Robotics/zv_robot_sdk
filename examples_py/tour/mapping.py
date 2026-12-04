"""准备导览地图并记录点位，机器人可用遥控器移动。"""
import json
import math
from pathlib import Path
import sys
import time

sys.path.append(str(Path(__file__).resolve().parents[1]))
from example_runtime import load_sdk, stop_event

from dds_options import ChineseArgumentParser


def point(data):
    error = float(data['pose_error'])
    pose = data['global_pose']
    x, y = float(pose['position']['x']), float(pose['position']['y'])
    q = pose.get('orientation')
    if q is not None:
        qx, qy, qz, qw = (float(q[k]) for k in ('q_x', 'q_y', 'q_z', 'q_w'))
        norm = qx*qx + qy*qy + qz*qz + qw*qw
        if not math.isfinite(norm):
            raise ValueError('Invalid quaternion')
        yaw = math.atan2(2*(qw*qz + qx*qy), norm - 2*(qy*qy + qz*qz)) if norm > 0 else float(pose['euler_angle']['y'])
    else:
        yaw = float(pose['euler_angle']['y'])
    if error >= 1000 or not all(math.isfinite(v) for v in (x, y, yaw, error)):
        raise ValueError('Localization pose is unavailable or invalid')
    return dict(coordinateX=x, coordinateY=y, coordinateA=yaw)


def check(code, operation):
    if code not in (0, 1):
        raise RuntimeError(f'{operation} failed, code={code}')


def main(argv=None):
    parser = ChineseArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--action', choices=('start', 'stop', 'init', 'point'), required=True)
    parser.add_argument('--scene_id', required=True)
    parser.add_argument('--name', default='p1')
    parser.add_argument('--timeout', type=int, default=60)
    parser.add_argument('--use_config', action='store_true')
    parser.add_argument('--network_interface', default='')
    args = parser.parse_args(argv)
    if not args.name or not 1 <= args.timeout <= 86400:
        parser.error('name must not be empty; timeout must be 1..86400 seconds')
    sdk = load_sdk()
    stopped = stop_event()
    if args.use_config:
        sdk.ChannelFactory.Instance().Init(str(Path(__file__).resolve().parents[1] / 'config/dds.json'))
    else:
        sdk.ChannelFactory.Instance().Init(0, args.network_interface)
    client = sdk.SlamClient()
    client.Init()
    client.SetTimeout(10.)

    def state():
        code, current, scene = client.GetState(True)
        check(code, 'GetState')
        return current, scene

    def wait(expected):
        deadline = time.monotonic() + args.timeout
        while not stopped.is_set():
            current, scene = state()
            if current != 'IDLE' and scene != args.scene_id:
                raise RuntimeError(f'SLAM scene mismatch: {scene}')
            if current == expected and scene == args.scene_id:
                print(f'state={expected}, scene_id={scene}')
                return
            if time.monotonic() >= deadline:
                break
            stopped.wait(.5)
        raise RuntimeError(f'Interrupted or timed out waiting for {expected}')

    if args.action == 'start':
        code, data = client.StartMapping(args.scene_id, 'indoor')
        check(code, 'StartMapping')
        print(data)
        wait('MAPPING_RUNNING')
        print('Mapping started; move the robot with the remote controller.')
    elif args.action == 'stop':
        code, data = client.StopMapping(args.scene_id)
        check(code, 'StopMapping')
        print(data)
        if code == 0:
            print('Stop accepted; map saving is not yet confirmed. Check SLAM result before init.')
            return 0
        print(f'Map saved. Backend map_path: data/maps/{args.scene_id}/ '
              '(relative to the SLAM deployment data root; not a local download)')
        code, files = client.QueryMap()
        check(code, 'QueryMap')
        for item in files:
            if item.name.startswith(args.scene_id + '/'):
                print(f'{item.name} -> {item.path}')
        print('Run --action=init before recording points.')
    elif args.action == 'init':
        if state() != ('NAV_READY', args.scene_id):
            code, data = client.InitPose(args.scene_id, True, sdk.NavPose())
            check(code, 'InitPose')
            print(data)
        wait('NAV_READY')
        print('Localization ready; points and navigation may now be used.')
    else:
        if state() != ('NAV_READY', args.scene_id):
            raise RuntimeError('Run init for this scene and wait for NAV_READY before recording points')
        code, data = client.GetPoseState()
        check(code, 'GetPoseState')
        values = point(json.loads(data))
        print(f"{args.name}: {{x: {values['coordinateX']:.4f}, y: {values['coordinateY']:.4f}, a: {values['coordinateA']:.4f}}}")
        print('tour waypoint: ' + json.dumps(dict(name=args.name, **values), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, ValueError, KeyError, TypeError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
