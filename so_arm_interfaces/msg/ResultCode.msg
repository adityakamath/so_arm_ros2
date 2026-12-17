# The `code` of every skill result. "Unreachable" and "collision" are normal outcomes, not errors.
uint8 OK = 0
uint8 UNREACHABLE = 1
uint8 PLANNING_FAILED = 2
uint8 COLLISION = 3
uint8 EXECUTION_FAILED = 4
uint8 GRASP_FAILED = 5
uint8 ESTOP = 6
uint8 CANCELED = 7
uint8 INVALID_REQUEST = 8
uint8 BUSY = 9
uint8 code
