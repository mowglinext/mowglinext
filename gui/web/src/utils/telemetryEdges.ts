import type {Emergency, GnssStatus, Power, Status} from '../types/ros';
import {isJsonObject} from './json';

/**
 * Which telemetry changes the operator must see at once, and which are only
 * the next sample of a moving reading. Only the fields listed here may wait for
 * the shared display tick (hooks/useCoalescedState.ts). Everything else, known
 * or not, is an EDGE and is delivered immediately — so a new field is prompt by
 * default, and a flag must never be added to these lists.
 */
export const STATUS_MEASUREMENTS = [
    'stamp', 'blade_status_stamp', 'mower_esc_temperature', 'mower_esc_current',
    'mower_motor_temperature', 'mower_motor_rpm',
] as const satisfies readonly (keyof Status)[];
const POWER_MEASUREMENTS = ['stamp', 'v_charge', 'v_battery', 'charge_current'] as const satisfies readonly (keyof Power)[];
export const EMERGENCY_MEASUREMENTS = ['stamp', 'lift_duration_sec'] as const satisfies readonly (keyof Emergency)[];
const GNSS_MEASUREMENTS = [
    'header', 'position_observation_sequence', 'horizontal_accuracy_m', 'vertical_accuracy_m',
    'satellites_used', 'satellites_visible', 'satellites_tracked', 'mean_cn0_db_hz', 'max_cn0_db_hz',
    'baseline_azimuth_deg', 'baseline_pitch_deg', 'baseline_length_m',
    'msm_summary_message_type', 'msm_summary_constellations_seen', 'msm_summary_satellite_count',
    'msm_summary_signal_count', 'msm_summary_cell_count', 'msm_summary_age_s',
] as const satisfies readonly (keyof GnssStatus)[];

/** True when anything but the VALUE of a listed reading differs (a reading appearing or vanishing counts). */
export function differsBeyond(previous: unknown, next: unknown, measurements: readonly string[] = []): boolean {
    if (previous === next) return false;
    if (!isJsonObject(previous) || !isJsonObject(next)) return true;
    return [...new Set([...Object.keys(previous), ...Object.keys(next)])].some(key =>
        measurements.includes(key) ? (previous[key] === undefined) !== (next[key] === undefined)
            : !Object.is(previous[key], next[key]));
}

const spinning = (status: unknown): boolean => isJsonObject(status)
    && status.mower_motor_rpm !== undefined && status.mower_motor_rpm !== 0;

/** The blade motor starting or stopping is an edge, its exact speed is not. */
export const isStatusEdge = (previous: unknown, next: unknown): boolean =>
    differsBeyond(previous, next, STATUS_MEASUREMENTS) || spinning(previous) !== spinning(next);
export const isPowerEdge = (previous: unknown, next: unknown): boolean => differsBeyond(previous, next, POWER_MEASUREMENTS);
export const isEmergencyEdge = (previous: unknown, next: unknown): boolean => differsBeyond(previous, next, EMERGENCY_MEASUREMENTS);
export const isGnssEdge = (previous: unknown, next: unknown): boolean => differsBeyond(previous, next, GNSS_MEASUREMENTS);
