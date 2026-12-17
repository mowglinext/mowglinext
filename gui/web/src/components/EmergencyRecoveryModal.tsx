import {useCallback, useEffect, useRef, useState} from "react";
import {Alert, Button, Checkbox, Modal, Space, Tag, Typography} from "antd";
import {AlertOutlined, ControlOutlined} from "@ant-design/icons";
import {Joystick} from "react-joystick-component";
import type {IJoystickUpdateEvent} from "react-joystick-component/build/lib/Joystick";
import {useTranslation} from "react-i18next";
import {useWS} from "../hooks/useWS.ts";
import {useThemeMode} from "../theme/ThemeContext.tsx";
import {limeAlpha} from "../theme/colors.ts";
import type {Emergency, TwistStamped} from "../types/ros.ts";

const RECOVERY_SEND_INTERVAL_MS = 100;
const RECOVERY_MAX_LINEAR_MPS = 0.15;
const RECOVERY_MAX_ANGULAR_RAD_S = 0.45;
const RECOVERY_WS_URI = "/api/mowglinext/publish/recovery_joy";

const neutralTwist = (): TwistStamped => ({
    header: {stamp: {sec: 0, nanosec: 0}, frame_id: ""},
    twist: {linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}},
});

interface EmergencyRecoveryModalProps {
    open: boolean;
    onClose: () => void;
    emergency: Emergency;
    onRearm: () => void;
}

export const EmergencyRecoveryModal = ({
    open,
    onClose,
    emergency,
    onRearm,
}: EmergencyRecoveryModalProps) => {
    const {t} = useTranslation();
    const {colors} = useThemeMode();
    const [areaConfirmed, setAreaConfirmed] = useState(false);
    const intervalRef = useRef<ReturnType<typeof setInterval> | undefined>(undefined);
    const lastTwistRef = useRef<TwistStamped | null>(null);
    const gestureActiveRef = useRef(false);

    const noop = useCallback(() => {}, []);
    const recoveryStream = useWS<unknown>(noop, noop, noop);
    const {start, stop, sendJsonMessage} = recoveryStream;

    const recoveryEligible = Boolean(emergency.recovery_eligible);
    const canDrive = open && areaConfirmed && recoveryEligible;
    const canDriveRef = useRef(canDrive);
    canDriveRef.current = canDrive;

    const sendStop = useCallback(() => {
        clearInterval(intervalRef.current);
        intervalRef.current = undefined;
        lastTwistRef.current = null;
        gestureActiveRef.current = false;
        try {
            sendJsonMessage(neutralTwist(), false);
        } catch {
            // Stream closed; firmware 250 ms dead-man stops the wheels.
        }
    }, [sendJsonMessage]);

    useEffect(() => {
        if (!open) {
            sendStop();
            stop();
            setAreaConfirmed(false);
            return;
        }
        start(RECOVERY_WS_URI);
        return () => {
            sendStop();
            stop();
        };
    }, [open, start, stop, sendStop]);

    useEffect(() => {
        if (!canDrive) {
            sendStop();
        }
    }, [canDrive, sendStop]);

    const handleJoyStart = useCallback(() => {
        sendStop();
        if (!canDriveRef.current) {
            return;
        }
        gestureActiveRef.current = true;
    }, [sendStop]);

    const handleJoyMove = useCallback((event: IJoystickUpdateEvent) => {
        if (!gestureActiveRef.current || !canDriveRef.current) {
            sendStop();
            return;
        }
        const msg: TwistStamped = {
            header: {stamp: {sec: 0, nanosec: 0}, frame_id: ""},
            twist: {
                linear: {x: (event.y ?? 0) * RECOVERY_MAX_LINEAR_MPS, y: 0, z: 0},
                angular: {x: 0, y: 0, z: (event.x ?? 0) * -RECOVERY_MAX_ANGULAR_RAD_S},
            },
        };
        lastTwistRef.current = msg;
        try {
            sendJsonMessage(msg, false);
        } catch {
            sendStop();
            return;
        }
        if (intervalRef.current === undefined) {
            intervalRef.current = setInterval(() => {
                if (!gestureActiveRef.current || !canDriveRef.current) {
                    sendStop();
                    return;
                }
                if (lastTwistRef.current) {
                    try {
                        sendJsonMessage(lastTwistRef.current, false);
                    } catch {
                        sendStop();
                    }
                }
            }, RECOVERY_SEND_INTERVAL_MS);
        }
    }, [sendJsonMessage, sendStop]);

    const handleJoyStop = useCallback(() => {
        sendStop();
    }, [sendStop]);

    const handleClose = useCallback(() => {
        sendStop();
        onClose();
    }, [sendStop, onClose]);

    const baseColor = `radial-gradient(circle at 50% 40%, ${limeAlpha(0.10)}, ${colors.bgBase} 70%)`;
    const stickColor = canDrive
        ? `radial-gradient(circle at 38% 32%, ${colors.warning}, ${colors.danger})`
        : colors.muted;

    return (
        <Modal
            open={open}
            onCancel={handleClose}
            title={
                <Space>
                    <ControlOutlined style={{color: colors.warning}}/>
                    <span>{t("emergencyRecovery.title")}</span>
                </Space>
            }
            footer={[
                <Button key="close" onClick={handleClose}>
                    {t("mowerStatus.cancel")}
                </Button>,
                <Button
                    key="rearm"
                    type="primary"
                    danger
                    icon={<AlertOutlined/>}
                    onClick={() => {
                        sendStop();
                        onRearm();
                    }}
                >
                    {t("mowerStatus.rearm")}
                </Button>,
            ]}
            destroyOnClose
        >
            <Space direction="vertical" size="middle" style={{width: "100%"}}>
                <Alert
                    type="warning"
                    showIcon
                    message={t("emergencyRecovery.safetyTitle")}
                    description={t("emergencyRecovery.safetyBody")}
                />

                <Space wrap>
                    <Tag color={recoveryEligible ? "orange" : "default"}>
                        {recoveryEligible
                            ? t("emergencyRecovery.statusEligible")
                            : t("emergencyRecovery.statusNotEligible")}
                    </Tag>
                    {emergency.reason && (
                        <Typography.Text type="secondary" style={{fontSize: 12}}>
                            {emergency.reason}
                        </Typography.Text>
                    )}
                </Space>

                {!recoveryEligible && (
                    <Alert
                        type="info"
                        showIcon
                        message={t("emergencyRecovery.notEligibleHint")}
                    />
                )}

                <Checkbox
                    checked={areaConfirmed}
                    disabled={!recoveryEligible}
                    onChange={(e) => setAreaConfirmed(e.target.checked)}
                >
                    {t("emergencyRecovery.confirmAreaClear")}
                </Checkbox>

                <div
                    style={{
                        display: "flex",
                        flexDirection: "column",
                        alignItems: "center",
                        gap: 8,
                        padding: "12px 0",
                        opacity: canDrive ? 1 : 0.4,
                        touchAction: "none",
                    }}
                >
                    <Joystick
                        size={140}
                        baseColor={baseColor}
                        stickColor={stickColor}
                        stickSize={58}
                        disabled={!canDrive}
                        start={handleJoyStart}
                        move={handleJoyMove}
                        stop={handleJoyStop}
                        throttle={50}
                    />
                    <Typography.Text type="secondary" style={{fontSize: 12, textAlign: "center"}}>
                        {t("emergencyRecovery.deadmanHint")}
                    </Typography.Text>
                </div>
            </Space>
        </Modal>
    );
};
