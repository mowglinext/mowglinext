import type {Power} from '../types/ros';
import {useValidatedTelemetry} from './useValidatedTelemetry';
import {decodePower} from '../utils/physicalTelemetry';
import type {TelemetryDecode} from '../utils/statusTelemetry';
import {isPowerEdge} from '../utils/telemetryEdges';

const decode = (raw: unknown): TelemetryDecode<Power> => {
    const data = decodePower(raw);
    return data === undefined ? {kind: 'invalid'} : {kind: 'valid', data};
};
const replace = (_previous: Power, next: Power): Power => next;
const delivery = {isEdge: isPowerEdge, otherwise: 'tick'} as const;

export const usePowerState = () =>
    useValidatedTelemetry<Power>('power', {}, decode, replace, undefined, undefined, undefined, delivery);

export const usePower = (): Power => usePowerState().telemetry.data;
