# fsai_vehicle_interface

Placeholder for the IMechE ADS-DV VCU / SocketCAN interface (based on the official `FS-AI_API`).

Responsibilities:
- 50 ms handshake loop with the ADS-DV VCU (separate high-priority process/node).
- Translate `/cmd` (`ackermann_msgs/AckermannDriveStamped`) into VCU CAN frames.
- Monitor mission state (`AS_OFF`, `AS_READY`, `AS_DRIVING`, `AS_FINISHED`, `AS_EMERGENCY`) and trigger emergency braking on faults.
