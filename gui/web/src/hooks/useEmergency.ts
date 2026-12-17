import type {Emergency} from '../types/ros';
import {useValidatedTelemetry, type TelemetryDelivery} from './useValidatedTelemetry';
import {decodeEmergency, retainEmergency, accumulateEmergencyAssertions, type EmergencyDisplay} from '../utils/statusTelemetry';
import {EMERGENCY_MEASUREMENTS, isEmergencyEdge} from '../utils/telemetryEdges';

// SAFETY: any change of an emergency bit, reason or assertion renders at once.
// Only frames that repeat the same emergency state are coalesced.
const withReceipts: TelemetryDelivery<Emergency> = {isEdge: isEmergencyEdge, otherwise: 'tick'};
const changesOnly: TelemetryDelivery<Emergency> = {isEdge: isEmergencyEdge, otherwise: 'skip'};

const useEmergencyTelemetry = (delivery: TelemetryDelivery<Emergency>) => {
    const {telemetry} = useValidatedTelemetry<Emergency>(
        'emergency', {}, decodeEmergency, retainEmergency, accumulateEmergencyAssertions,
        undefined, undefined, delivery,
    );
    const {data, assertions} = telemetry;
    const clearanceUnverified = (assertions.active_emergency === true && data.active_emergency !== true)
        || (assertions.latched_emergency === true && data.latched_emergency !== true);
    // Keep actual payload bits unchanged for existing command-authorization consumers.
    const emergency: EmergencyDisplay = {...data, clearanceUnverified};
    return {emergency, telemetry};
};

/** Emergency state with its receipt times, which advance on the display tick. */
export const useEmergencyState = () => useEmergencyTelemetry(withReceipts);

/** Emergency state alone: renders only when it changes, then immediately. */
export const useEmergency = (): Omit<EmergencyDisplay, typeof EMERGENCY_MEASUREMENTS[number]> =>
    useEmergencyTelemetry(changesOnly).emergency;
