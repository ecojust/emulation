import { serializeAbbPose } from '../robot/abb-rapid-values';
import type { GrindingDiagnosticCandidate, GrindingDiagnostics } from '../robot/grinding-types';
import type { Pose } from '../robot/types';
import { relativePose } from './frame-graph';

/** Diagnostic literal in the robot base frame, with the active tool's TCP.
 * It describes a candidate; it is not an independently validated program export. */
export function diagnosticRobtarget(candidate: GrindingDiagnosticCandidate, basePose: Pose): string {
  const pose = serializeAbbPose(relativePose(basePose, candidate.pose), 6).literal;
  return `${pose.slice(0, -1)},[${candidate.configuration.join(',')}],[9E9,9E9,9E9,9E9,9E9,9E9]]`;
}

/** Keep formatted literals alongside full-precision structured evidence in downloads. */
export function diagnosticsWithRobtargets(value: GrindingDiagnostics): GrindingDiagnostics {
  if (!value.basePose) return value;
  const base = value.basePose;
  return { ...value, events: value.events.map(event => ({ ...event,
    ...(event.fromCandidate ? { fromRobtarget: diagnosticRobtarget(event.fromCandidate, base) } : {}),
    ...(event.toCandidate ? { toRobtarget: diagnosticRobtarget(event.toCandidate, base) } : {}),
  })) };
}
