"""A fake hoverboard mainboard on a pseudo-terminal, for trying the serial path
(ugv_base_node or the ugv_hoverboard_hardware ros2_control plugin) without the board.

  ros2 run ugv_base fake_mainboard --link /tmp/hoverboard_fake [--layout 18|22|26]

Point the port parameter at the --link path. The board behaves like
hoverboard.FakeMainboard: 18 bytes = upstream VLT_MODE (needs speed_loop: true),
22/26 = hall counters; --mode overrides vlt/spd.
"""

import argparse
import os
import pty
import select
import signal
import sys
import tty

from ugv_base.hoverboard import FakeMainboard, LAYOUTS, LEN_UPSTREAM


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--link', default='/tmp/hoverboard_fake')
    parser.add_argument('--layout', type=int, default=LEN_UPSTREAM, choices=LAYOUTS)
    parser.add_argument('--mode', choices=['vlt', 'spd'], default='')
    parser.add_argument('--battery', type=float, default=38.0)
    args, _ = parser.parse_known_args(argv)     # ignore ROS arguments from launch

    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)   # a full buffer (port not open) drops frames, never blocks
    name = os.ttyname(slave)
    if os.path.lexists(args.link):
        os.remove(args.link)
    os.symlink(name, args.link)
    mode = args.mode or ('vlt' if args.layout == LEN_UPSTREAM else 'spd')
    board = FakeMainboard(layout=args.layout, mode=mode, battery_v=args.battery)
    print(f'fake mainboard ({args.layout} bytes, {mode}) on {args.link} -> {name}', flush=True)

    def stop(*_):
        if os.path.islink(args.link):
            os.remove(args.link)
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    while True:
        ready, _, _ = select.select([master], [], [], 0.002)
        if ready:
            try:
                board.write(os.read(master, 4096))
            except OSError:          # nobody has the port open yet
                pass
        out = board.read(board.in_waiting)
        if out:
            try:
                os.write(master, out)
            except OSError:
                pass


if __name__ == '__main__':
    main()
