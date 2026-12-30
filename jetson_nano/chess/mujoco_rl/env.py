"""MuJoCo environment for fixed-speed scoring on the 3 m x 2 m pitch.

The environment deliberately separates physics from observations.  MuJoCo
sees both vehicles, all pieces, the floor and the boundary walls.  The policy
gets a noisy camera-like piece list and a 360 degree radar scan.  The radar
scan intentionally omits the rival vehicle while the collision geometry still
includes it, matching the failure mode being tested.

This is a training model, so masses, friction and motor lag are exposed as
parameters.  They must be identified from the real chassis before a trained
policy is sent to Jetson.
"""

from __future__ import annotations

import math
import random
from pathlib import Path
from typing import Any

import numpy as np

try:
    import gymnasium as gym
    from gymnasium import spaces
except ImportError as exc:  # pragma: no cover - import message is more useful
    raise ImportError(
        "MuJoCo RL needs gymnasium. Install requirements-mujoco-rl.txt first."
    ) from exc

try:
    import mujoco
    try:
        import mujoco.viewer as mujoco_viewer
    except ImportError:  # pragma: no cover - headless installs may omit GLFW
        mujoco_viewer = None
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "MuJoCo RL needs the mujoco Python package. Install requirements-mujoco-rl.txt first."
    ) from exc


ROOT = Path(__file__).resolve().parents[1]


def _quat_z(yaw: float) -> np.ndarray:
    return np.array((math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)), dtype=float)


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _inside_goal(x: float, y: float, team: str, radius: float) -> bool:
    if team == "white":
        x, y = 3.0 - x, 2.0 - y
    return radius < x < 0.4 - radius and 0.7 + radius < y < 1.3 - radius


def _scatter(seed: int, radius: float, count: int = 32) -> list[tuple[float, float]]:
    """Generate the same central random pile style used by the existing sim."""
    rng = random.Random(seed)
    result: list[tuple[float, float]] = []
    for _ in range(10000):
        p = (1.5 + rng.uniform(radius - 0.30, 0.30 - radius),
             1.0 + rng.uniform(radius - 0.30, 0.30 - radius))
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= 2.0 * radius for q in result):
            result.append(p)
            if len(result) == count:
                return result
    raise RuntimeError("could not place the 32 pieces")


def _xml(cfg: dict[str, Any]) -> str:
    """Create a compact planar MuJoCo model with real contacts."""
    r = float(cfg["piece_radius"])
    h = float(cfg["piece_height"]) / 2.0
    body_r = float(cfg["body_radius"])
    board_x, board_y = 3.0, 2.0
    wall_h = 0.12
    wall_t = 0.04
    pieces = cfg["pieces"]
    piece_bodies = []
    for i, (x, y, color) in enumerate(pieces):
        # The color is encoded in the body name and read from cfg.  Material
        # colours only affect rendering and are not used by the policy.
        material = "red_piece" if color == "red" else "white_piece"
        piece_bodies.append(
            f'<body name="piece_{i}" pos="{x:.7f} {y:.7f} {h:.7f}">'
            f'<freejoint name="piece_joint_{i}"/>'
            f'<geom name="piece_geom_{i}" type="cylinder" size="{r:.7f} {h:.7f}" '
            f'rgba="0.8 0.1 0.1 1" material="{material}" mass="0.035"/>'
            f'</body>'
        )
    return f'''
<mujoco model="fixed_speed_chess">
  <compiler angle="radian" coordinate="local" inertiafromgeom="true"/>
  <option timestep="{cfg["physics_dt"]:.7f}" gravity="0 0 -9.81" integrator="RK4"
          cone="elliptic" density="0" viscosity="0.0001"/>
  <size njmax="6000" nconmax="2000"/>
  <default>
    <geom contype="1" conaffinity="1" condim="3" friction="0.85 0.25 0.02"/>
  </default>
  <asset>
    <material name="floor_mat" rgba="0.18 0.18 0.18 1"/>
    <material name="red_piece" rgba="0.8 0.08 0.08 1"/>
    <material name="white_piece" rgba="0.9 0.9 0.9 1"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.02" material="floor_mat"/>
    <geom name="wall_left" type="box" pos="{-wall_t/2:.4f} {board_y/2:.4f} {wall_h/2:.4f}"
          size="{wall_t/2:.4f} {board_y/2:.4f} {wall_h/2:.4f}"/>
    <geom name="wall_right" type="box" pos="{board_x+wall_t/2:.4f} {board_y/2:.4f} {wall_h/2:.4f}"
          size="{wall_t/2:.4f} {board_y/2:.4f} {wall_h/2:.4f}"/>
    <geom name="wall_near" type="box" pos="{board_x/2:.4f} {-wall_t/2:.4f} {wall_h/2:.4f}"
          size="{board_x/2:.4f} {wall_t/2:.4f} {wall_h/2:.4f}"/>
    <geom name="wall_far" type="box" pos="{board_x/2:.4f} {board_y+wall_t/2:.4f} {wall_h/2:.4f}"
          size="{board_x/2:.4f} {wall_t/2:.4f} {wall_h/2:.4f}"/>
    <body name="ego" pos="0.24 0.24 0.065">
      <freejoint name="ego_joint"/>
      <geom name="ego_geom" type="cylinder" size="{body_r:.7f} 0.055" rgba="0.1 0.5 0.9 1" mass="1"/>
      <geom name="ego_bar" type="box" pos="0.15 0 0" size="0.035 0.14 0.045"
            rgba="0.1 0.7 0.9 1" mass="0.2"/>
    </body>
    <body name="rival" pos="2.76 1.76 0.065">
      <freejoint name="rival_joint"/>
      <geom name="rival_geom" type="cylinder" size="{body_r:.7f} 0.055" rgba="0.85 0.4 0.1 1" mass="1"/>
      <geom name="rival_bar" type="box" pos="0.15 0 0" size="0.035 0.14 0.045"
            rgba="0.95 0.6 0.1 1" mass="0.2"/>
    </body>
    {''.join(piece_bodies)}
  </worldbody>
</mujoco>
'''


class ChessMuJoCoEnv(gym.Env):
    """Fixed-speed omnidirectional vehicle environment.

    Action components are a body-relative travel direction in ``[-pi, pi]``
    and normalized yaw rate in ``[-1, 1]``.  Translational speed is fixed by
    ``speed`` and cannot be increased by the agent.
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 25}

    def __init__(
        self,
        *,
        team: str = "red",
        speed: float = 0.40,
        seconds: float = 60.0,
        seed: int | None = None,
        render_mode: str | None = None,
        sensor_noise: float = 0.015,
        radar_beams: int = 36,
        radar_ignores_rival: bool = True,
        collision_penalty: float = 0.02,
        domain_randomization: bool = True,
    ) -> None:
        super().__init__()
        if team not in ("red", "white", "random"):
            raise ValueError("team must be 'red', 'white' or 'random'")
        self.random_team = team == "random"
        if self.random_team:
            team = "red"
        if not 0.05 <= speed <= 1.0:
            raise ValueError("speed must be between 0.05 and 1.0 m/s")
        self.team = team
        self.rival_team = "white" if team == "red" else "red"
        self.speed = float(speed)
        self._command_speed = self.speed
        self.seconds = float(seconds)
        self.render_mode = render_mode
        self.sensor_noise = float(sensor_noise)
        self.radar_beams = int(radar_beams)
        self.radar_ignores_rival = bool(radar_ignores_rival)
        self.collision_penalty = float(collision_penalty)
        self.domain_randomization = bool(domain_randomization)
        self.max_steps = max(1, round(self.seconds / 0.04))
        self.physics_dt = 0.01
        self.control_dt = 0.04
        self.substeps = round(self.control_dt / self.physics_dt)
        self.body_radius = 0.205
        self.piece_radius = 0.0335
        self.piece_height = 0.017
        self.yaw_rate_limit = 1.8
        self.rng = np.random.default_rng(seed)
        self._seed = seed
        self.model: mujoco.MjModel | None = None
        self.data: mujoco.MjData | None = None
        self._piece_qadr: list[int] = []
        self._piece_colors: list[str] = []
        self._ego_qadr = -1
        self._rival_qadr = -1
        self._ego_dadr = -1
        self._rival_dadr = -1
        self._ego_geom: set[int] = set()
        self._rival_geom: set[int] = set()
        self._last_contacts: set[tuple[int, int]] = set()
        self._ego_pos = np.array((0.24, 0.24) if team == "red" else (2.76, 1.76), dtype=float)
        self._ego_yaw = 0.0 if team == "red" else math.pi
        self._rival_pos = np.array((2.76, 1.76) if team == "red" else (0.24, 0.24), dtype=float)
        self._rival_yaw = math.pi if team == "red" else 0.0
        self._ego_velocity = np.zeros(2, dtype=float)
        self._rival_velocity = np.zeros(2, dtype=float)
        self._ego_command_velocity = np.zeros(2, dtype=float)
        self._rival_command_velocity = np.zeros(2, dtype=float)
        self._rival_waypoint = 0
        self._steps = 0
        self._own_score = 0
        self._rival_score = 0
        self._scored: set[int] = set()
        self._last_collision = 0
        self._collision_count = 0
        # 2 pose features, 2 velocity features, 2 scores, time, collision,
        # radar beams, and 32 piece records of (visible, color, x, y).
        obs_dim = 9 + self.radar_beams + 32 * 4
        self.observation_space = spaces.Box(-1.0, 1.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self._build_model()

    def _build_model(self) -> None:
        # Initial locations are replaced at every reset, but the XML needs a
        # valid set of bodies to allocate MuJoCo addresses.
        points = _scatter(0, self.piece_radius)
        pieces = [(x, y, "red" if i % 2 == 0 else "white") for i, (x, y) in enumerate(points)]
        cfg = {
            "piece_radius": self.piece_radius,
            "piece_height": self.piece_height,
            "body_radius": self.body_radius,
            "physics_dt": self.physics_dt,
            "pieces": pieces,
        }
        self.model = mujoco.MjModel.from_xml_string(_xml(cfg))
        self.data = mujoco.MjData(self.model)
        self._ego_qadr = self.model.jnt_qposadr[self.model.joint("ego_joint").id]
        self._rival_qadr = self.model.jnt_qposadr[self.model.joint("rival_joint").id]
        self._ego_dadr = self.model.jnt_dofadr[self.model.joint("ego_joint").id]
        self._rival_dadr = self.model.jnt_dofadr[self.model.joint("rival_joint").id]
        self._piece_qadr = [self.model.jnt_qposadr[self.model.joint(f"piece_joint_{i}").id]
                            for i in range(32)]
        self._ego_geom = {self.model.geom(f"ego_geom").id, self.model.geom(f"ego_bar").id}
        self._rival_geom = {self.model.geom(f"rival_geom").id, self.model.geom(f"rival_bar").id}

    def _set_body_pose(self, qadr: int, xy: np.ndarray, yaw: float) -> None:
        assert self.data is not None
        self.data.qpos[qadr:qadr + 7] = (xy[0], xy[1], 0.065, *_quat_z(yaw))

    def _set_body_velocity(self, dadr: int, velocity: np.ndarray, yaw_rate: float) -> None:
        assert self.data is not None
        self.data.qvel[dadr:dadr + 6] = (velocity[0], velocity[1], 0.0, 0.0, 0.0, yaw_rate)

    def _limit_planar_speed(self, dadr: int, limit: float) -> None:
        """Approximate the real chassis velocity loop after contact impulses."""
        assert self.data is not None
        velocity = self.data.qvel[dadr:dadr + 2]
        magnitude = float(np.linalg.norm(velocity))
        if magnitude > limit:
            self.data.qvel[dadr:dadr + 2] = velocity * (limit / magnitude)

    @staticmethod
    def _yaw_from_quat(quat: np.ndarray) -> float:
        return math.atan2(2.0 * (quat[0] * quat[3] + quat[1] * quat[2]),
                          1.0 - 2.0 * (quat[2] * quat[2] + quat[3] * quat[3]))

    def _piece_xy(self) -> np.ndarray:
        assert self.data is not None
        return np.asarray([(self.data.qpos[q], self.data.qpos[q + 1]) for q in self._piece_qadr])

    def _update_scores(self) -> tuple[int, int]:
        points = self._piece_xy()
        own, rival = 0, 0
        for i, (x, y) in enumerate(points):
            color = self._piece_colors[i]
            if color == self.team and _inside_goal(x, y, self.team, self.piece_radius):
                own += 1
            if color == self.rival_team and _inside_goal(x, y, self.rival_team, self.piece_radius):
                rival += 1
            if color == self.team and _inside_goal(x, y, self.team, self.piece_radius):
                self._scored.add(i)
        old_own, old_rival = self._own_score, self._rival_score
        self._own_score, self._rival_score = own, rival
        return own - old_own, rival - old_rival

    def _own_goal_potential(self) -> float:
        """Dense potential used only to make sparse scoring learnable."""
        points = self._piece_xy()
        goal_x = 0.2 if self.team == "red" else 2.8
        return -sum(
            math.hypot(float(x) - goal_x, float(y) - 1.0)
            for i, (x, y) in enumerate(points)
            if self._piece_colors[i] == self.team and i not in self._scored
        )

    def _contacts(self) -> set[tuple[int, int]]:
        assert self.data is not None
        result: set[tuple[int, int]] = set()
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            result.add((min(c.geom1, c.geom2), max(c.geom1, c.geom2)))
        return result

    def _collision_events(self) -> int:
        contacts = self._contacts()
        events = 0
        for pair in contacts - self._last_contacts:
            if (pair[0] in self._ego_geom and pair[1] in self._rival_geom) or (
                pair[1] in self._ego_geom and pair[0] in self._rival_geom
            ):
                events += 1
        self._last_contacts = contacts
        self._collision_count += events
        self._last_collision = min(1, events)
        return events

    def _rival_command(self) -> tuple[np.ndarray, float]:
        # The rival follows a perimeter/centre route and has the same fixed
        # travel speed with a small randomized speed ratio.
        waypoints = np.array(((2.80, 1.80), (2.20, 1.15), (2.75, 0.35),
                              (1.55, 0.95), (0.45, 0.35), (0.55, 1.65)))
        if self.team == "white":
            waypoints = np.column_stack((3.0 - waypoints[:, 0], 2.0 - waypoints[:, 1]))
        target = waypoints[self._rival_waypoint]
        delta = target - self._rival_pos
        if np.linalg.norm(delta) < 0.08:
            self._rival_waypoint = (self._rival_waypoint + 1) % len(waypoints)
            target = waypoints[self._rival_waypoint]
            delta = target - self._rival_pos
        direction = delta / max(np.linalg.norm(delta), 1e-6)
        yaw = math.atan2(direction[1], direction[0])
        ratio = 0.85
        return direction * self._command_speed * ratio, _wrap(yaw - self._rival_yaw)

    def _ray_circle(self, origin: np.ndarray, direction: np.ndarray,
                    centre: np.ndarray, radius: float) -> float | None:
        rel = centre - origin
        along = float(np.dot(rel, direction))
        if along <= 0:
            return None
        perp2 = float(np.dot(rel, rel) - along * along)
        rr = radius * radius
        if perp2 > rr:
            return None
        hit = along - math.sqrt(max(0.0, rr - perp2))
        return hit if hit >= 0 else None

    def _radar(self) -> np.ndarray:
        # A planar scan that sees pieces and the walls.  The rival is omitted
        # by construction even though its MuJoCo geoms collide with the ego.
        points = self._piece_xy()
        ranges = np.full(self.radar_beams, 3.5, dtype=float)
        origin = self._ego_pos + 0.09 * np.array((math.cos(self._ego_yaw), math.sin(self._ego_yaw)))
        for i in range(self.radar_beams):
            theta = self._ego_yaw + 2.0 * math.pi * i / self.radar_beams
            direction = np.array((math.cos(theta), math.sin(theta)))
            # Axis-aligned board wall intersections.
            candidates: list[float] = []
            if abs(direction[0]) > 1e-8:
                for x in (0.0, 3.0):
                    t = (x - origin[0]) / direction[0]
                    y = origin[1] + t * direction[1]
                    if t > 0 and 0 <= y <= 2:
                        candidates.append(t)
            if abs(direction[1]) > 1e-8:
                for y in (0.0, 2.0):
                    t = (y - origin[1]) / direction[1]
                    x = origin[0] + t * direction[0]
                    if t > 0 and 0 <= x <= 3:
                        candidates.append(t)
            for point in points:
                hit = self._ray_circle(origin, direction, point, self.piece_radius)
                if hit is not None:
                    candidates.append(hit)
            if not self.radar_ignores_rival:
                hit = self._ray_circle(origin, direction, self._rival_pos, self.body_radius)
                if hit is not None:
                    candidates.append(hit)
            if candidates:
                ranges[i] = min(ranges[i], min(candidates))
        # Dropouts and range noise mimic the existing 160 ms / noisy sensor.
        dropout = self.rng.random(self.radar_beams) < 0.04
        ranges += self.rng.normal(0.0, self.sensor_noise, size=self.radar_beams)
        ranges[dropout] = 3.5
        return np.clip(ranges / 3.5, 0.0, 1.0)

    def _camera_pieces(self) -> np.ndarray:
        points = self._piece_xy()
        result = np.zeros((32, 4), dtype=float)
        forward = np.array((math.cos(self._ego_yaw), math.sin(self._ego_yaw)))
        left = np.array((-forward[1], forward[0]))
        for i, point in enumerate(points):
            rel = point - self._ego_pos
            distance = np.linalg.norm(rel)
            bearing = math.atan2(float(np.dot(rel, left)), float(np.dot(rel, forward)))
            visible = distance < 1.75 and abs(bearing) < math.radians(72.0)
            # The rival can occlude pieces from the camera, while it remains
            # absent from radar.  This creates a partial-observation failure.
            to_rival = self._rival_pos - self._ego_pos
            if visible and np.linalg.norm(to_rival) < distance:
                # 2-D scalar cross product.  NumPy 2.0 removed the old
                # implicit 2-D behaviour of np.cross.
                cross = abs(float(to_rival[0] * rel[1] - to_rival[1] * rel[0])) \
                    / max(np.linalg.norm(to_rival), 1e-6)
                visible = cross > self.body_radius * 0.70
            if visible and self.rng.random() < 0.055:
                visible = False
            result[i, 0] = 1.0 if visible else 0.0
            result[i, 1] = 1.0 if self._piece_colors[i] == self.team else -1.0
            if visible:
                result[i, 2] = float(np.dot(rel, forward)) / 1.75
                result[i, 3] = float(np.dot(rel, left)) / 1.75
        return result.reshape(-1)

    def _observation(self) -> np.ndarray:
        own_norm = self._own_score / 16.0
        rival_norm = self._rival_score / 16.0
        obs = np.concatenate((
            np.array((self._ego_pos[0] / 3.0 * 2.0 - 1.0,
                      self._ego_pos[1] / 2.0 * 2.0 - 1.0,
                      math.sin(self._ego_yaw), math.cos(self._ego_yaw),
                      self._ego_velocity[0] / max(self._command_speed, 1e-6),
                      self._ego_velocity[1] / max(self._command_speed, 1e-6),
                      own_norm, rival_norm,
                      1.0 - self._steps / self.max_steps), dtype=float),
            self._radar(),
            self._camera_pieces(),
        ))
        return np.clip(obs, -1.0, 1.0).astype(np.float32)

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        if self.random_team:
            self.team = "red" if int(self.rng.integers(0, 2)) == 0 else "white"
            self.rival_team = "white" if self.team == "red" else "red"
        assert self.model is not None and self.data is not None
        mujoco.mj_resetData(self.model, self.data)
        points = _scatter(int(self.rng.integers(0, 2**31 - 1)), self.piece_radius)
        self._piece_colors = [self.team if i % 2 == 0 else self.rival_team for i in range(32)]
        self._command_speed = self.speed * (
            float(self.rng.uniform(0.97, 1.03)) if self.domain_randomization else 1.0
        )
        for i, (x, y) in enumerate(points):
            q = self._piece_qadr[i]
            self.data.qpos[q:q + 7] = (x, y, self.piece_height / 2.0, 1.0, 0.0, 0.0, 0.0)
        self._ego_pos = np.array((0.24, 0.24) if self.team == "red" else (2.76, 1.76), dtype=float)
        self._ego_yaw = 0.0 if self.team == "red" else math.pi
        self._rival_pos = np.array((2.76, 1.76) if self.team == "red" else (0.24, 0.24), dtype=float)
        self._rival_yaw = math.pi if self.team == "red" else 0.0
        self._ego_velocity.fill(0.0)
        self._rival_velocity.fill(0.0)
        self._ego_command_velocity.fill(0.0)
        self._rival_command_velocity.fill(0.0)
        self._rival_waypoint = 0
        self._steps = 0
        self._own_score = self._rival_score = 0
        self._scored.clear()
        self._last_contacts.clear()
        self._last_collision = 0
        self._collision_count = 0
        self._set_body_pose(self._ego_qadr, self._ego_pos, self._ego_yaw)
        self._set_body_pose(self._rival_qadr, self._rival_pos, self._rival_yaw)
        self._set_body_velocity(self._ego_dadr, self._ego_velocity, 0.0)
        self._set_body_velocity(self._rival_dadr, self._rival_velocity, 0.0)
        mujoco.mj_forward(self.model, self.data)
        return self._observation(), {"score": 0, "rival_score": 0, "collisions": 0}

    def step(self, action: np.ndarray):
        assert self.model is not None and self.data is not None
        action = np.asarray(action, dtype=float).reshape(2)
        action = np.clip(action, -1.0, 1.0)
        body_direction = float(action[0]) * math.pi
        yaw_rate = float(action[1]) * self.yaw_rate_limit
        desired_yaw = self._ego_yaw + yaw_rate * self.control_dt
        world_direction = self._ego_yaw + body_direction
        desired_velocity = self._command_speed * np.array((math.cos(world_direction), math.sin(world_direction)))
        tau = 0.075
        alpha = self.control_dt / (self.control_dt + tau)
        self._ego_command_velocity += alpha * (desired_velocity - self._ego_command_velocity)
        self._ego_yaw = _wrap(desired_yaw)

        rival_v, rival_turn = self._rival_command()
        self._rival_command_velocity += alpha * (rival_v - self._rival_command_velocity)
        if np.linalg.norm(self._rival_velocity) > 1e-5:
            self._rival_yaw = _wrap(self._rival_yaw + np.clip(rival_turn, -0.35, 0.35))
        potential_before = self._own_goal_potential()
        collisions = 0
        ego_command_velocity = self._ego_command_velocity.copy()
        rival_command_velocity = self._rival_command_velocity.copy()
        rival_yaw_rate = float(np.clip(rival_turn / self.control_dt, -self.yaw_rate_limit,
                                       self.yaw_rate_limit))
        for _ in range(self.substeps):
            # This is the low-level fixed-speed velocity loop.  Contacts are
            # still solved by MuJoCo during the step, then the controller
            # restores the commanded speed on the next physics tick.
            self._set_body_velocity(self._ego_dadr, ego_command_velocity, yaw_rate)
            self._set_body_velocity(self._rival_dadr, rival_command_velocity, rival_yaw_rate)
            mujoco.mj_step(self.model, self.data)
            self._limit_planar_speed(self._ego_dadr, self._command_speed * 1.25)
            self._limit_planar_speed(self._rival_dadr, self._command_speed * 1.25)
            # A fast impact can be resolved before the control interval ends,
            # so inspect contacts at every physics substep instead of only at
            # the final pose.
            collisions += self._collision_events()
        self._ego_pos = self.data.qpos[self._ego_qadr:self._ego_qadr + 2].copy()
        self._rival_pos = self.data.qpos[self._rival_qadr:self._rival_qadr + 2].copy()
        self._ego_yaw = self._yaw_from_quat(self.data.qpos[self._ego_qadr + 3:self._ego_qadr + 7])
        self._rival_yaw = self._yaw_from_quat(self.data.qpos[self._rival_qadr + 3:self._rival_qadr + 7])
        self._ego_velocity = self.data.qvel[self._ego_dadr:self._ego_dadr + 2].copy()
        self._rival_velocity = self.data.qvel[self._rival_dadr:self._rival_dadr + 2].copy()
        own_delta, rival_delta = self._update_scores()
        potential_after = self._own_goal_potential()
        self._steps += 1
        reward = 12.0 * own_delta - 5.0 * rival_delta
        reward += 0.25 * (potential_after - potential_before)
        reward -= self.collision_penalty * collisions
        reward -= 0.001
        terminated = self._own_score >= 16 or self._steps >= self.max_steps
        truncated = False
        info = {
            "score": self._own_score,
            "rival_score": self._rival_score,
            "team": self.team,
            "collisions": self._collision_count,
            "radar_ignores_rival": self.radar_ignores_rival,
            "speed": float(np.linalg.norm(self._ego_velocity)),
        }
        return self._observation(), float(reward), terminated, truncated, info

    def render(self):  # pragma: no cover - rendering depends on local OpenGL
        if self.render_mode == "rgb_array":
            raise NotImplementedError("Use the optional viewer for RGB rendering")
        if self.render_mode == "human":
            try:
                if mujoco_viewer is None:
                    raise RuntimeError("mujoco.viewer is unavailable")
                if not hasattr(self, "_viewer"):
                    self._viewer = mujoco_viewer.launch_passive(self.model, self.data)
                self._viewer.sync()
            except Exception as exc:
                raise RuntimeError("MuJoCo viewer could not be opened") from exc

    def close(self):
        viewer = getattr(self, "_viewer", None)
        if viewer is not None:
            viewer.close()
            self._viewer = None

