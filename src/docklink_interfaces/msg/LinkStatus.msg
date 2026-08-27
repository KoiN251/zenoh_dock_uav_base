# Shared status message for the Dock and UAV.
# Reserve/release is not used.
# Both sides publish continuously while the node is running.

uint8 INTERFACE_VERSION=1

uint8 ROLE_UNKNOWN=0
uint8 ROLE_DOCK=1
uint8 ROLE_UAV=2

uint8 STATUS_UNKNOWN=0

# Dock status
uint8 DOCK_NOT_READY=10
uint8 DOCK_READY=11
uint8 DOCK_CONTACTED=12

# UAV status
uint8 UAV_APPROACHING=20
uint8 UAV_DISARMED=21
uint8 UAV_WANNA_TAKEOFF=22

uint8 interface_version

string self_id
string peer_id

builtin_interfaces/Time stamp
uint32 seq

uint8 role
uint8 status

bool online
bool gps_ok
bool peer_seen
bool peer_gps_ok
bool peer_status_ok

string reason
