"""ugv_base_node parameters: defaults and YAML loading helpers.

The same definitions are used by both the ROS node and the ROS-free hw_check
tool, so both read the same hardware.yaml.

drive: hbridge   - H-bridge motors (GPIO/PWM) + quadrature encoders, PI loop here.
       hoverboard - hoverboard mainboard on a UART (ugv_base/hoverboard.py); the
                    board (or its speed loop) takes wheel RPM, odometry comes from
                    its hall counters / measured RPM. The hbridge keys are unused.
Pin: "GPIO22" (T3 Gemstone O1 line name) or "gpiochipN:line". PWM: "ecap0", "epwm1:1".
Empty string = unused.
NOTE (ROS 2): give float parameters a decimal value in YAML (1.0, not 1).
"""

DEFAULTS = {
    'backend': 'gpiod',               # gpiod | mock (simulation without hardware)
    'drive': 'hbridge',               # hbridge | hoverboard
    'motor_driver': 'in_in_pwm',      # in_in_pwm (L298N/TB6612) | dir_pwm
    'brake_on_stop': False,
    'pwm_period_ns': 1_000_000,

    'left.in1': '', 'left.in2': '', 'left.pwm': '', 'left.invert': False,
    'right.in1': '', 'right.in2': '', 'right.pwm': '', 'right.invert': False,

    'encoder.mode': 'x4',             # x4 | x2 | none
    'encoder.bias': 'as-is',          # as-is | pull-up | pull-down | disabled
    'encoder.ppr': 0.0,               # channel A pulses per WHEEL (output shaft) revolution
    'left.enc_a': '', 'left.enc_b': '', 'left.enc_invert': False,
    'right.enc_a': '', 'right.enc_b': '', 'right.enc_invert': False,

    'wheel_radius': 0.0425,           # the launch file passes it from robot.yaml
    'wheel_separation': 0.17,
    'max_wheel_speed': 0.5,           # wheel speed at 100% duty [m/s]
    'max_accel': 0.6,                 # [m/s^2]
    'control_rate': 50.0,
    'state_rate': 10.0,          # /joint_states and ~/wheels (visualization/tuning only)
    'cmd_timeout': 0.5,
    'speed_filter_alpha': 0.5,

    'pid.kp': 60.0,                   # [duty % / (m/s)]
    'pid.ki': 300.0,
    'pid.kff': 1.0,
    'pid.min_duty': 0.0,
    'pid.max_duty': 100.0,
    'pid.i_limit': 30.0,              # upper limit of the integral's duty contribution [%]

    # drive: hoverboard (see hoverboard.py; ints stay ints, floats need a decimal point)
    'hoverboard.port': '/dev/ttyS3',          # UART-MAIN1: O1 TX pin 8, RX pin 10
    'hoverboard.baudrate': 115200,
    'hoverboard.speed_loop': True,            # true: VLT_MODE board (upstream default);
                                              # false: SPD_MODE (hoverboard-robotics fork)
    'hoverboard.ticks_per_rev': 90,           # 15 pole pairs x 6 hall states
    'hoverboard.encoder_wrap': 9000,
    'hoverboard.swap_wheels': False,          # the board's left is the robot's right
    'hoverboard.invert_left': False,          # robot wheel runs backwards
    'hoverboard.invert_right': False,
    'hoverboard.mainboard.invert_left': False,   # the board's INVERT_L_DIRECTION
    'hoverboard.mainboard.invert_right': False,  # the board's INVERT_R_DIRECTION
    'hoverboard.mainboard.speed_coeff': 1.0,     # SPEED_COEFFICIENT
    'hoverboard.mainboard.steer_coeff': 0.5,     # STEER_COEFFICIENT
    'hoverboard.mainboard.n_mot_max': 1000.0,    # rpm that cmd 1000 means in SPD_MODE
    'hoverboard.mainboard.counter_invert_left': False,   # hall counter counts backwards
    'hoverboard.mainboard.counter_invert_right': False,
    'hoverboard.min_rpm': 0.0,                # lift small targets past the board's ~5 rpm
                                              # blind spot (useful without counters)
    'hoverboard.slow_rpm': 10.0,              # below this, measure speed from the counters
    'hoverboard.cmd_period': 0.05,
    'hoverboard.cmd_timeout': 1.0,
    'hoverboard.loop.static': 60.0,           # speed loop, board command units
    'hoverboard.loop.kff': 1.0,
    'hoverboard.loop.kp': 2.0,
    'hoverboard.loop.ki': 8.0,
    'hoverboard.loop.i_max': 300.0,
    'hoverboard.loop.u_max': 500.0,
    'hoverboard.battery.protect': True,
    'hoverboard.battery.cells': 10,
    'hoverboard.battery.low': 3.55,           # V/cell: wheel targets x low_speed_scale
    'hoverboard.battery.critical': 3.45,      # V/cell: wheels held at zero
    'hoverboard.battery.recover': 3.70,       # V/cell: back to normal
    'hoverboard.battery.low_speed_scale': 0.5,
    'hoverboard.mock_layout': 18,             # backend: mock: 18 (upstream, VLT) | 22 (fork, SPD)

    'odom_frame': 'odom',
    'base_frame': 'base_link',
    'publish_tf': False,
}


def flatten(tree: dict, prefix: str = '') -> dict:
    flat = {}
    for key, value in tree.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten(value, name + '.'))
        else:
            flat[name] = value
    return flat


def load_yaml_params(path: str, node_name: str = 'ugv_base_node') -> dict:
    """Returns this node's settings from a ROS parameter YAML as a flat dict."""
    import yaml
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
    section = doc.get(node_name, doc.get(f'/{node_name}', {}))
    cfg = dict(DEFAULTS)
    cfg.update(flatten(section.get('ros__parameters', {})))
    return cfg
