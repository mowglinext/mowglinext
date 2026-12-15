import type {Status} from '../types/ros';
import {useValidatedTelemetry} from './useValidatedTelemetry';
import {decodeStatus, retainStatusWarning} from '../utils/statusTelemetry';
import {isStatusEdge, STATUS_MEASUREMENTS} from '../utils/telemetryEdges';

/** The flags and states of /status. Blade readings move on every frame and have
 * their own hook (useBladeTelemetry), so they are not part of this type. */
export type StatusFlags = Omit<Status, typeof STATUS_MEASUREMENTS[number]>;

const delivery = {isEdge: isStatusEdge, otherwise: 'skip'} as const;

/** Renders only when a flag or state changes, then immediately. */
export const useStatus = (): StatusFlags =>
    useValidatedTelemetry<Status>('status', {}, decodeStatus, retainStatusWarning,
        undefined, undefined, undefined, delivery).telemetry.data;
