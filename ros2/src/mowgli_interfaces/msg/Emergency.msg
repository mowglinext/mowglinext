builtin_interfaces/Time stamp
bool active_emergency
bool latched_emergency
bool lift_warning           # lift detected, blade disabled, but not emergency
float32 lift_duration_sec   # seconds of continuous lift detection
string reason
bool tilt_active            # mechanical or accelerometer tilt active
bool both_wheels_lifted     # both wheel-lift sensors active simultaneously
bool sensor_fault           # onboard safety I2C sensor fault (0x40)
bool recovery_eligible      # firmware-authoritative: remote recovery crawl permitted
bool recovery_active        # firmware-authoritative: recovery crawl output active
