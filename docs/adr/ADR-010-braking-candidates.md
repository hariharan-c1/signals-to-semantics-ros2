# ADR-010: Retain duration-qualified braking candidates with velocity evidence

**Accepted for local M2.3B development.** The [approved task](../tasks/M2_STREAMING_VEHICLE_CORE.md#m23b-proposal-for-the-local-c-core)
implements [ADR-008](ADR-008-online-mvp.md) under the [online information boundary](ADR-004-online-vs-offline.md).

## Context

The [trigger experiment](../engineering-notes/M2_3A_TRIGGER_COMPARISON.md)
found that repeated jerk flags can sustain a run across a drive. Velocity EMA
with acceleration confirmation and a bounded jerk hint recovered earlier
onsets. The [drop comparison](../engineering-notes/M2_3A_VELOCITY_REDUCTION.md)
showed that using the two boundary velocities can underestimate short braking.
Even the best tested drop measurement excluded some genuine candidates.

## Decision

Compute a detector-local time-aware velocity EMA, backward acceleration and
jerk. Require sustained acceleration for entry. Allow jerk to advance the
recorded onset within a bounded interval. Retain every closed candidate that
passes duration. Attach the difference of pre/post raw velocity medians
(Method C) with explicit above-or-equal, below or unavailable status. Recover
strict selection by filtering on the first status. The C++ core consumes
source observations only and takes an explicit configuration. The numerical
probes in the [engineering note](../engineering-notes/M2_3B_BRAKING_CANDIDATES.md)
are development inputs. Existing ego estimation and ROS contracts still apply.

## Consequences

Later verification must handle weak and missing evidence and a larger review
load. Keep observed boundary values, conditioned signals, evidence and decision
time distinct. Evaluate timing corrections separately. Production calibration,
reverse driving and timing refinements require review.

## M2.3C approved ROS boundary

The product owner approved the [M2.3C contract](../engineering-notes/M2_3C_LESSON.md).
Publish every returned candidate as BrakeEvent v1 with observed boundaries,
source confirmation time, validity and Method C evidence. Use the approved
[interface](../ROS_INTERFACE_SPEC.md#brakeevent-v1-approved-contract) and
[QoS](../QOS.md#approved-m23c-braking-endpoints). Require the ten explicit,
read-only startup probes and preserve the core's sequential processing.

## M2.3E approved signed standstill input

The [approved amendment](../engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md)
extends forward-driving development to finite valid longitudinal readings
at or above `-standstill_tolerance_mps`. Require this eleventh finite,
nonnegative read-only double explicitly. Development uses 0.10 m/s.
Use signed measurements throughout conditioning, raw history and evidence.
Below-limit inputs affect rejection telemetry alone. Zero restores M2.3D
input behavior. A negative rest can permit candidate confirmation after
braking, while actual slow reversal within tolerance is indistinguishable
from sensor offset. Reverse maneuver detection requires separate review.
