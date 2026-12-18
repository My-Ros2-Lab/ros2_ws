# File: my_interfaces/msg/RobotStatus.msg 
# Each line = field_type  field_name 
  
# Standard header: timestamp + frame_id 
std_msgs/Header header 
  
# Robot identity 
string  robot_name 
int32   robot_id 
  
# Motion state 
float32 linear_velocity    # m/s 
float32 angular_velocity   # rad/s 
bool    is_moving 
  
# Power 
float32 battery_percentage # 0.0 to 100.0 
bool    is_charging 
  
# Status 
string  status_message 
uint8   error_code 
  
# Constants: UPPERCASE by convention 
uint8 STATUS_OK=0 
uint8 STATUS_WARN=1 
uint8 STATUS_ERROR=2