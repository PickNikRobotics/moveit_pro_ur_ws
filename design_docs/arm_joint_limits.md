# Arm Joint Limits

## What it does, at a glance

The UR5e's planning limits for every config in this workspace come from one file, [`picknik_009_ur5e_config/config/moveit/joint_limits.yaml`](../src/picknik_009_ur5e_config/config/moveit/joint_limits.yaml), which the sim, the hardware base and both gripper leaves inherit. The policy config generates its own copy from it at build time ([`policy_session_config.md`](policy_session_config.md)). The file is read when the stack starts, so a change takes a stack restart and no build (it is symlinked into `install/`).

## Why this shape

- **`wrist_3_joint` is narrower than the robot allows, but not by much.** The UR turns `wrist_3` a full turn either way; the planning limit is kept tighter so a plan cannot wind the gripper's and the wrist camera's cables around the wrist. It was widened on 2026-12-03 after a jello grasp on the IQ10 ended exactly at the old limit: the approach planner had taken the IK solution one full turn up from an equally good one well inside the limits, and every move after the close (the straight back-out, every carry) needs `wrist_3` to move a fraction of a degree. All failed with "Joint wrist_3_joint is at a position limit", and the arm had to be jogged out with the product in the gripper. A wider limit gives those straight moves room without letting a plan wind the cables much further.

## Notes and gotchas

- **`wrist_1_joint` was widened the same way, to the same range.** A jello turned by an earlier pick was planned with a turned grasp, leaned forward because the straight-in did not plan, and ended with `wrist_1` at the old limit. Every back-out and carry then failed IK there, and the pick handed over to teleoperation with the product in the fingers (IQ10, 2026-12-07). The cable caveat below applies to it too.
- **Check the cables before widening `wrist_3` again.** Nothing records how much slack the gripper's RS-485 and the wrist Orbbec's USB cables have; the current limit is a judgement, not a measurement.
- **A wider limit does not stop the planner choosing a solution near it.** The approach still takes whichever IK solution it finds, so a grasp can again end close to the new limit. If "at a position limit" comes back, the fix is to keep the approach's final state away from the limits, not to widen further.
- **The policy config's copy is generated at build time,** so it keeps the old limits until `picknik_009_ur5e_2f85_policy_config` is rebuilt.
