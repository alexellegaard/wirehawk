# Command to N motors, one entry per motor (same order as MotorState).
# Units: FREE-SPAN cable length [m] (anchor/pulley -> TCP). The bridge converts
# this to drive encoder counts via the spool model + zero + mast_run.
#
# ctrl_word is RESERVED for the drive lifecycle (enable / fault-reset / estop /
# brake-release). It is not used yet: the bench enables on bridge start and
# resets by power cycle. It lives in the message now so adding the lifecycle
# later is not a wire-breaking change.
#
# gravity_torque is the per-cable gravity-compensation feed-forward, in the SAME
# units as 0x6071 target torque (0.1% of rated). The bridge adds it directly
# inside the impedance law, so all-zeros disables gravity compensation (the GUI
# toggle). Slow, trajectory-rate feed-forward from mass + geometry — not feedback.
std_msgs/Header header     # stamp for command freshness; frame_id unused
uint8 ctrl_word            # RESERVED (0 = default)
float32[] position         # target free-span length [m]  (= L_target)
float32[] gravity_torque   # per-cable gravity feed-forward, 0.1% rated (0 = off)
