# Shared GPS message for the Dock and UAV.
# Published only when a valid 2D or 3D fix is available.
#
# altitude_amsl_m: altitude above mean sea level.
# vel_n/e/d_m_s: velocity in NED frame.
# climb_m_s: >0 means the vehicle is climbing.
#
# Dock source: gpsd
# UAV source: px4_vehicle_global_position + px4_vehicle_local_position

uint8 INTERFACE_VERSION=1

uint8 FIX_NONE=0
uint8 FIX_2D=2
uint8 FIX_3D=3

uint8 interface_version

string self_id
string frame_id
string source

builtin_interfaces/Time stamp
uint32 seq

bool gps_ok
uint8 fix_type

float64 latitude_deg
float64 longitude_deg
float64 altitude_amsl_m

bool velocity_valid
float32 vel_n_m_s
float32 vel_e_m_s
float32 vel_d_m_s
float32 climb_m_s

bool heading_valid
float32 heading_deg

float32 eph_m
float32 epv_m

string reason
