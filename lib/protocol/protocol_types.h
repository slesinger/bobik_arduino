#ifndef protocol_types
#define protocol_types

#define FLOAT_INT16_PRECISION 5000.0

#define TOPIC_CASTER_RAW "caster_raw"
#define TOPIC_CMD_VEL "cmd_vel"
#define TOPIC_LIDAR_RANGES "lidar_ranges"
#define TOPIC_LIDAR_INTENSITIES "lidar_intensities"
#define TOPIC_IMU9DOF "imu"
#define TOPIC_KINECT_DEPTH "kinect_depth"
#define TOPIC_KINECT_RGB "kinect_rgb"

#define LOOP_START 0xEA
#define LOOP_END 0xAE
#define MSG_START 0xEE

// Common data types
struct Header_t {
   int32_t sec;
   uint32_t nanosec;
};

struct LaserScan_t {
   Header_t header;
   uint32_t time_increment;
   uint16_t data[360];
};


//Message types Arduino -> Driver
#define LOG4 1
struct MsgLog4_t {
   uint8_t log1;
   uint8_t log2;
   uint8_t log3;
   uint8_t log4;
};

#define LOOP_END_MSG 0xFA
struct MsgCRC_t {
   uint8_t crc;
};

#define LOOP_TIMESTAMP 0xAA
struct MsgTimestamp_t {
   uint32_t timestamp;
};

#define CASTER_JOINT_STATES 2
struct MsgCasterJointStates_t {
   int16_t fl_caster_rotation_joint;
   int16_t fl_caster_drive_joint;
   int16_t fr_caster_rotation_joint;
   int16_t fr_caster_drive_joint;
   int16_t r_caster_rotation_joint;
   int16_t r_caster_drive_joint;
};

#define IMU_9DOF 4
struct MsgIMU9DOF_t {
   int16_t ax, ay, az;  // g * s^-1
   int16_t gx, gy, gz;  // deg * s^-1
   // int16_t mx, my, mz;  // deg * s^-1
   int16_t qw, qx, qy, qz;  // quaternion
};

#define ERROR_MSG 6   // fault report, sent in 3 consecutive frames with the same seq
struct MsgError_t {
   uint8_t code;      // ERROR_DRIVE_STALL
   uint8_t detail;    // wheel mask: bit 0 FL, 1 FR, 2 R
   uint8_t seq;       // new fault = new number
   uint8_t reserved;
};
#define ERROR_DRIVE_STALL 1

#define LOADCELL_UPPER_ARM_LIFT_JOINT 5
struct MsgLoadCell_t {
   int32_t value;
};



//Mesage types Driver -> Arduino
#define MSG_2BYTES 0xFA
#define MSG_6BYTES 0xFB
#define MSG_12BYTES 0xFC

#define MODE_CMD 0x02   // MSG_2BYTES: first data byte 0 = operations, 1 = development; stored in EEPROM
#define DRIVE_CMD 0x01
struct MsgCmdVel_t {
   int16_t linear_x;
   int16_t linear_y;
   int16_t rotation;
};

#endif