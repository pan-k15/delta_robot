# Why a pick, place or item was not completed. Codes are stable: they are written to the CSV logs.
uint8 NONE=0
uint8 OUT_OF_WORKSPACE=1        # target outside the work zone
uint8 JOINT_LIMIT=2             # upper-arm joint limit would be exceeded
uint8 BALL_JOINT_LIMIT=3        # forearm ball-joint angle limit would be exceeded
uint8 LEFT_ZONE=4               # item leaves the work zone before the earliest intercept
uint8 PAYLOAD_TOO_HIGH=5
uint8 VACUUM_NOT_HELD=6         # no "part held" signal at the pick
uint8 ITEM_DROPPED=7            # "part held" lost before the place
uint8 SAFETY_STOP=8             # door or e-stop
uint8 CANCELED=9
uint8 CONTROLLER_ERROR=10
uint8 NOT_DETECTED=11           # item passed the camera without a detection
uint8 NO_TARGET=12              # no bin mapped, or no tray slot free
uint8 ITEM_TOO_SMALL=13         # top face smaller than the vacuum cup, so it cannot seal
uint8 code
string message
