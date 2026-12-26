"""One bounded odometry step for a debug-console simulation, without access to GT."""
import json
import math
import random
import re
import time

from std_msgs.msg import String
from std_srvs.srv import Trigger


def random_delta(rng=random):
    radius = rng.uniform(.42, .64)
    angle = rng.uniform(-math.pi, math.pi)
    return (radius * math.cos(angle), radius * math.sin(angle),
            rng.choice((-1, 1)) * rng.uniform(3., 6.))


class SimDisturbance:
    """All callbacks run in the same mutually exclusive group as the bridge frames."""

    def __init__(self, bridge, session, automatic):
        if (not re.fullmatch(r'sim_[a-f0-9]{16}', session)
                or not bridge.backend_enabled or not bridge.get_parameter('use_sim_time').value):
            raise ValueError('随机定位扰动仅允许调试台托管的后端仿真')
        self.bridge = bridge
        self.session = session
        self.automatic = automatic
        self.stable_since = None
        self.first_trusted = None
        self.stable_epoch = None
        self.latest = None
        self.wall = None
        self.status = 'INITIALIZING'
        self.count = 0
        self.last = None
        self.pub = bridge.create_publisher(String, 'zlio_bridge/sim_disturbance', 1)
        bridge.create_subscription(String, 'backend_node/localization_state', self.on_state, 20)
        bridge.create_service(Trigger, '/nav_debug/disturb_' + session, self.trigger)
        bridge.create_timer(.20, self.tick)

    def now(self):
        return self.bridge.get_clock().now().nanoseconds * 1.e-9

    def on_state(self, msg):
        fields = dict(v.split('=', 1) for v in msg.data.split(';') if '=' in v)
        self.status = fields.get('status', 'UNKNOWN')
        now = self.now()
        if (self.last and self.status in ('SUSPECT', 'LOST')
                and now - self.last['sim_s'] <= 8.):
            self.last.setdefault('frozen_s', now - self.last['sim_s'])
            if self.status == 'LOST':
                self.last.setdefault('lost_s', now - self.last['sim_s'])
        if (self.status != 'NORMAL' or fields.get('pose_trusted') != 'true'
                or fields.get('tf_frozen') != 'false'
                or fields.get('epoch') != str(self.bridge.epoch)):
            self.stable_since = None
            return
        if fields.get('tf_published') != 'true':
            return
        try:
            stamp = int(fields['stamp_ns']) * 1.e-9
        except (KeyError, ValueError, OverflowError):
            self.stable_since = None
            return
        if not 0 <= now - stamp <= .25 or stamp <= 0:
            self.stable_since = None
            return
        if self.first_trusted is None:
            self.first_trusted = stamp
        if (self.stable_since is None or self.latest is None or self.stable_epoch != self.bridge.epoch
                or not 0 <= stamp - self.latest <= .25):
            self.stable_since = stamp
            self.stable_epoch = self.bridge.epoch
        self.latest = stamp
        self.wall = time.monotonic()
        if self.last and 'frozen_s' in self.last and stamp - self.stable_since >= .5:
            self.last.setdefault('trusted_s', self.stable_since - self.last['sim_s'])

    def blocked(self, now):
        node = self.bridge
        if (not node.get_parameter('use_sim_time').value or node.last_stamp is None
                or node.last_raw is None or node.t_off is None or node.epoch != node._session_epoch
                or node.epoch != self.stable_epoch
                or not 0 <= now - node.last_stamp.nanoseconds * 1.e-9 <= .25
                or self.wall is None or time.monotonic() - self.wall > .75
                or not 0 <= now - self.latest <= .25 or self.stable_since is None
                or self.latest - self.stable_since < 1.):
            return '等待定位连续可信 1 秒'
        # 让启动时的 LIO 自检和云台、底盘自转先完成，随后只触发一次。
        if self.automatic and now - self.first_trusted < 8.:
            return '等待导航启动稳定'
        if self.last and now - self.last['sim_s'] < 8.:
            return '冷却中'
        return ''

    def apply(self, now):
        dx, dy, yaw = random_delta()
        self.bridge.perturb_odometry(dx, dy, yaw)
        self.count += 1
        self.last = dict(sim_s=now, dx=dx, dy=dy, yaw_deg=yaw, epoch=int(self.bridge.epoch),
                         automatic=self.automatic, sequence=self.count)
        self.automatic = False
        self.stable_since = None
        self.bridge.get_logger().warn('仿真定位扰动 ' + json.dumps(self.last))
        return self.last

    def trigger(self, request, response):
        now = self.now()
        reason = '已安排启动扰动' if self.automatic else self.blocked(now)
        response.success = not reason
        response.message = reason or json.dumps(self.apply(now))
        return response

    def tick(self):
        now = self.now()
        reason = self.blocked(now)
        if self.automatic and not reason:
            self.apply(now)
            reason = self.blocked(now)
        info = dict(session=self.session, status=self.status, automatic=self.automatic,
                    blocked=reason, last=self.last, sim_s=now)
        self.pub.publish(String(data=json.dumps(info, allow_nan=False)))
