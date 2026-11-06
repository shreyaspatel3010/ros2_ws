"""Gravity compensation for the arm drives (feed-forward torque g(q) on top of the PD servo).

Without it the arm PD (stiffness 60 N*m/rad) sags under its own 2.8 kg: the wrist ends
4.5-6.9 cm below every commanded reach pose, and the reach policy stalled at ~2.7 cm
(gate 2.5 cm) trying to learn that offset. Real humanoid arm controllers add g(q) the
same way, and the ROS-side Isaac sim (isaac/hruh_isaac_sim.py) applies it too, so a
policy sees identical arm behaviour in training and deployment.
"""
import torch


def compensate_gravity(robot, joint_ids):
    """Set the effort target of `joint_ids` to the torque that holds them against gravity."""
    g = robot.data.gravity_compensation_forces.torch          # (envs, base dofs + joints)
    g = g[:, g.shape[1] - robot.num_joints:]                  # joint columns (floating base: 6 come first)
    if isinstance(joint_ids, slice):
        joint_ids = torch.arange(robot.num_joints, device=g.device)[joint_ids]
    ids = torch.as_tensor(joint_ids, device=g.device, dtype=torch.long)
    robot.actuators.target_command.set_effort_index(value=g[:, ids].contiguous(), joint_ids=ids)
