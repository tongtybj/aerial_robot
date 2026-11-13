The firmware about the d_boad flight controller, which is based on STM32F7. The main project is Keil uvision and TrueStudio

## Pseudo-inverse and inertia encoding

`PMatrixPseudoInverseWithInertia` carries IEEE 754 binary16 (FP16) bit patterns
in its existing `int16` fields, without x1000 scaling. Both the pseudo-inverse
roll/pitch/yaw entries and the six inertia entries use this encoding.
ROS programs use `aerial_robot_msgs::Float32ToFloat16(float)` and
`aerial_robot_msgs::float16ToFloat32(int16_t)` from
[aerial_robot_msgs/float16.h](../../aerial_robot_msgs/include/aerial_robot_msgs/float16.h).
Spinal uses the independent, namespace-free `Float32ToFloat16(float)` and
`float16ToFloat32(int16_t)` from
[util/float16.h](mcu_project/lib/Jsk_Lib/util/float16.h). Keep the implementations
identical; aerial_robot_msgs' codec tests verify both versions against each other.
The signed integer is only a bit container; do not numerically cast it to float.

The tests evaluate numerical round-trip error in both ROS-to-spinal and
spinal-to-ROS directions. For finite inputs with magnitude at most 65504,
normal inputs (magnitude >= 2^-14) must have relative error <= 2^-11
(about 0.0488%); smaller inputs must have absolute error <= 2^-25.
They report maximum observed errors across a dense range of positive and
negative inputs. Tiny inputs may round to zero, so a relative-error bound is
not appropriate there. Exact values, rounding boundaries, and special values
are also checked numerically.

The encoder rounds to nearest with ties to even, preserves signed zero and
infinity, and maps NaNs to quiet NaNs. Overflow rounds to infinity. FP16 has a
maximum finite magnitude of 65504 and a minimum positive subnormal of 2^-24.
The controller rejects non-finite values and magnitudes above 65504 before
publishing; spinal rejects non-finite decoded values without updating its state.
Other control messages retain their existing scaling unless specified below.

The message definitions and ROS MD5 are unchanged. The FP16 interpretation
described here supersedes the legacy x1000 comments in the unchanged message
files. The payload layout is unchanged, but its numerical interpretation is
incompatible with the previous x1000 protocol. ROS cannot detect this mismatch
through MD5 negotiation. Rebuild the PC packages and rebuild and flash the
firmware together. Do not mix old and new binaries.

## Gain encoding

All seven fields of `RollPitchYawTerm` always carry IEEE 754 binary16 bit
patterns. There is no encoding selector or x1000 fallback. This applies to
all controllers' roll P/I/D, pitch P/I/D, and yaw D gains, `rpy/pid` telemetry,
and standalone `rpy/feedback_state`. ROS consumers must decode with
`aerial_robot_msgs::float16ToFloat32`, including Dragon's attitude feedback.
Other message types retain their existing formats.

Controllers reject non-finite gains and magnitudes above 65504 before publishing.
The LQI controller no longer rescales gains to the legacy 32.767 limit;
the obsolete `clamp_gain` parameter is removed. Gains within the FP16 range
are sent without that rescaling (subject only to FP16 rounding), while
non-finite or out-of-range values are logged and rejected rather than clamped.
The unencoded `FourAxisGain` values use the unscaled LQI gains.
Spinal decodes single-entry torque gains
and per-motor thrust gains as FP16 and rejects non-finite values before updating
any gain. Codec tests cover numerical round-trip error in both ROS-to-spinal
and spinal-to-ROS directions.

The message definitions and ROS MD5 are unchanged; no fields or constants are
added. Each motor entry remains seven `int16` fields (14 bytes). Rebuild all
users of `RollPitchYawTerm` and `RollPitchYawTerms`, and rebuild and flash spinal
before using the updated controllers. Old x1000 binaries have the same MD5 but
interpret the values differently, so all senders and receivers must be updated
together.

## Echoing FP16 topics

`rostopic echo` prints the signed integer containers, not the decoded values.
Use the auto-typed Python echo tool instead:

```bash
rosrun aerial_robot_msgs fp16_echo.py /robot/rpy/gain
rosrun aerial_robot_msgs fp16_echo.py -c /robot/rpy/gain
rosrun aerial_robot_msgs fp16_echo.py /robot/p_matrix_pseudo_inverse_inertia -n 1
```

Replace `/robot` with the actual namespace. The tool waits for the topic to be
advertised and loads its message class automatically. It recursively decodes
every `int16` field, including variable/fixed arrays and nested messages, and
prints YAML documents separated by `---`. Other field types are unchanged.
`-n N` exits after N messages; without it, echo continues until interrupted.
`-c` / `--clear` clears the terminal and moves the cursor to the top before
each message, like `rostopic echo -c`, so only the latest message remains visible.
Without `-c`, messages continue to be appended as before.
The original ROS message is not modified or republished.

Only use this tool on topics whose `int16` fields contain FP16 bits. Message
types cannot indicate whether an `int16` is an actual integer or encoded FP16,
so genuine integer `int16` fields would also be decoded. Values appear as
Python floats; every finite FP16 value is exactly representable in FP32.
