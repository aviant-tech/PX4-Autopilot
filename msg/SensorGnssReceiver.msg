# GNSS receiver health and diagnostics
#
# Decoded from u-blox UBX messages and published by the `gps` driver once per UBX-MON-SYS (every 5 s at the 5 Hz heading rate).
# time_since_reset holds the latest NAV-STATUS value. See the ZED-F9P Integration manual (UBX-18010802)
# for the messages, and the u-blox Interface Description for the field definitions.

uint64 timestamp # [us] Time since system start
uint32 device_id # Unique device ID for the sensor that does not change between power cycles

# UBX-MON-SYS
uint8 boot_type # [-] Reason for the receiver's last boot (u-blox bootType). A change, or run_time dropping, means the receiver itself rebooted (e.g. brownout)
uint32 run_time # [s] Time since the receiver booted
uint8 cpu_load # [%] Receiver CPU load
uint8 cpu_load_max # [%] Peak receiver CPU load since boot
uint8 mem_usage # [%] Receiver memory usage
uint8 mem_usage_max # [%] Peak receiver memory usage since boot
uint8 io_usage # [%] Receiver I/O system usage
uint8 io_usage_max # [%] Peak receiver I/O system usage since boot
uint16 notice_count # [-] Receiver notices since boot
uint16 warn_count # [-] Receiver warnings since boot
uint16 error_count # [-] Receiver errors since boot
int8 temperature # [degC] Receiver chip temperature

# UBX-NAV-STATUS
uint32 time_since_reset # [ms] Time since receiver startup/reset (u-blox msss)
