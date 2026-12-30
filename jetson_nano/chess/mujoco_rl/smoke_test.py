"""Fast local checks for the MuJoCo environment."""

from __future__ import annotations

import numpy as np
import mujoco

from env import ChessMuJoCoEnv


def main() -> None:
    env = ChessMuJoCoEnv(speed=0.40, seconds=2.0, seed=7)
    observation, info = env.reset(seed=7)
    assert observation.shape == env.observation_space.shape
    for _ in range(5):
        observation, _, terminated, truncated, info = env.step(np.zeros(2, dtype=np.float32))
        assert not terminated and not truncated
    assert abs(info["speed"]) < 0.75, info

    # Put both cars into contact and verify that collision events are still
    # generated although radar does not report the rival body.
    env._ego_pos[:] = (1.0, 1.0)
    env._rival_pos[:] = (1.3, 1.0)
    env._set_body_pose(env._ego_qadr, env._ego_pos, 0.0)
    env._set_body_pose(env._rival_qadr, env._rival_pos, np.pi)
    mujoco.mj_forward(env.model, env.data)
    _, _, _, _, info = env.step(np.zeros(2, dtype=np.float32))
    assert info["collisions"] > 0, info
    assert info["radar_ignores_rival"] is True
    blind = ChessMuJoCoEnv(speed=0.40, seconds=2.0, seed=7,
                           sensor_noise=0.0, radar_ignores_rival=True)
    blind.reset(seed=7)
    visible = ChessMuJoCoEnv(speed=0.40, seconds=2.0, seed=7,
                             sensor_noise=0.0, radar_ignores_rival=False)
    visible.reset(seed=7)
    for candidate in (blind, visible):
        candidate._ego_pos[:] = (1.0, 1.0)
        candidate._rival_pos[:] = (1.8, 1.0)
        candidate._set_body_pose(candidate._ego_qadr, candidate._ego_pos, 0.0)
        candidate._set_body_pose(candidate._rival_qadr, candidate._rival_pos, np.pi)
        # Keep pieces away from the east beam so the only difference is the
        # rival vehicle itself.
        for q in candidate._piece_qadr:
            candidate.data.qpos[q:q + 2] = (1.0, 1.7)
        mujoco.mj_forward(candidate.model, candidate.data)
    blind_range = float(blind._radar()[0])
    visible_range = float(visible._radar()[0])
    assert visible_range < blind_range, (blind_range, visible_range)
    blind.close()
    visible.close()
    print("MuJoCo smoke test passed", info)


if __name__ == "__main__":
    main()
