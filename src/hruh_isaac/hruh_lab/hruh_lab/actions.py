"""Arm/hand joint-position actions: gravity-compensated, and rate-limited for the hand."""
import torch
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction

from .gravity import compensate_gravity


class GravityCompensatedJointPositionAction(JointPositionAction):
    """Position targets for the PD drives plus the feed-forward torque g(q) on the arm joints
    (see gravity.py). Hand joints get none: their g(q) is <= 0.1 N*m, and feeding it into the
    mimic-coupled fingers made the lift simulation blow up (finger speeds ~1e20 rad/s)."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        from .joints import ARM_JOINTS
        arm = set(ARM_JOINTS["left"] + ARM_JOINTS["right"])
        ids = self._joint_ids if not isinstance(self._joint_ids, slice) else range(self._asset.num_joints)
        self._gravity_ids = [int(i) for i in ids if self._asset.joint_names[int(i)] in arm]

    def apply_actions(self):
        super().apply_actions()
        if self._gravity_ids:
            compensate_gravity(self._asset, self._gravity_ids)     # every physics step: g(q) follows the arm


class RateLimitedJointPositionAction(GravityCompensatedJointPositionAction):
    """Rate-limited hand targets prevent instantaneous finger closure at reset."""
    rate_limit = 0.8  # rad/s, below the URDF hand/arm speed limit

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.previous_target = self._asset.data.default_joint_pos.torch[:, self._joint_ids].clone()

    def process_actions(self, actions):
        super().process_actions(actions)
        delta = self.rate_limit * self._env.step_dt
        self._processed_actions = torch.clamp(self._processed_actions,
            min=self.previous_target - delta, max=self.previous_target + delta)
        self.previous_target.copy_(self._processed_actions)

    def reset(self, env_ids=None):
        super().reset(env_ids)
        ids = slice(None) if env_ids is None else env_ids
        self.previous_target[ids] = self._asset.data.default_joint_pos.torch[ids][:, self._joint_ids]
