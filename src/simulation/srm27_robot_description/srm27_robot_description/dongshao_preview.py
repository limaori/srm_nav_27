"""Mode settings for an isolated, kinematic preview of the dongshao model."""

import math


def preview_settings(modes, mode, passage_yaw_lower='', passage_yaw_upper=''):
    """Return xacro mappings, publisher parameters and a preview notice.

    Holding is confined to joint_state_publisher parameters. The physical pitch
    joints remain revolute, independent and available for transitions in cad mode.
    No command from this preview is sent to a robot controller.
    """
    if mode not in modes:
        raise ValueError(f'Unknown dongshao preview mode {mode!r}')
    selected = modes[mode]
    positions = selected['positions']
    if not all(math.isfinite(float(value)) for value in positions.values()):
        raise ValueError('Mode angles must be finite')
    parameters = {f'zeros.{joint}': float(angle) for joint, angle in positions.items()}
    mappings = {}
    notice = ''

    def hold(joint):
        # A zero factor holds the requested angle without a URDF mimic joint.
        # small_yaw provides the publisher source and can itself be held by the preview node.
        parameters[f'dependent_joints.{joint}.parent'] = 'small_yaw_joint'
        parameters[f'dependent_joints.{joint}.factor'] = 0.0
        parameters[f'dependent_joints.{joint}.offset'] = float(positions[joint])

    if selected.get('hold_small_yaw', False):
        parameters['held_positions.small_yaw_joint'] = float(positions['small_yaw_joint'])
    if selected['hold_pitch']:
        hold('big_pitch_joint')
        hold('small_pitch_joint')
    lower_given = passage_yaw_lower != ''
    upper_given = passage_yaw_upper != ''
    if lower_given != upper_given:
        raise ValueError('Supply both passage_yaw_lower and passage_yaw_upper in radians')
    if mode != 'passage':
        if lower_given:
            raise ValueError('Passage yaw bounds apply only with mode:=passage')
        return mappings, parameters, notice

    limits = selected.get('big_yaw_limits_rad')
    if lower_given:
        limits = [float(passage_yaw_lower), float(passage_yaw_upper)]
    if limits is None:
        # A stationary screenshot preview while the real range is unknown.
        # This is not a declaration that the mechanical joint is locked.
        hold('gimbal_yaw_joint')
        notice = (
            'Passage yaw limits are unknown. Preview holds the screenshot yaw '
            f'{positions["gimbal_yaw_joint"]:.3f} rad. This does not imply a '
            'mechanical yaw lock. Supply passage_yaw_lower and passage_yaw_upper '
            'to inspect the measured range. No hardware control is performed.'
        )
    else:
        lower, upper = map(float, limits)
        yaw = float(positions['gimbal_yaw_joint'])
        if not (math.isfinite(lower) and math.isfinite(upper)
                and lower < upper and upper - lower < 2 * math.pi):
            raise ValueError('Passage yaw interval must be finite with width between 0 and 2*pi')
        if not lower <= yaw <= upper:
            raise ValueError(f'Passage yaw interval must include the screenshot pose {yaw} rad')
        mappings.update(big_yaw_joint_type='revolute', big_yaw_lower=str(lower),
                        big_yaw_upper=str(upper))
    return mappings, parameters, notice
