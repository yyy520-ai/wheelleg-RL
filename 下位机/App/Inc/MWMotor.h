#ifndef __ODRIVEMOTOR_H
#define __ODRIVEMOTOR_H



#ifdef __cplusplus
extern "C" {
#endif

	#include <stdint.h>
	#include <string.h>
	
#ifdef __cplusplus
}
#endif



#define MAX_BUS_NUM 8
#define MAX_MOTOR_NUM_PER_BUS 16

typedef enum {
    MW_ERROR_SUCCESS = 0,
    MW_ERROR_OUT_OF_RANGE = 1,
} MW_ERROR;

typedef enum {
    MW_ENDPOINT_DATA_TYPE_INT = 0,
    MW_ENDPOINT_DATA_TYPE_FLOAT = 1,
} MW_ENDPOINT_DATA_TYPE;

typedef struct {
    MW_ENDPOINT_DATA_TYPE type;
    union {
        int32_t intData;
        float floatData;
    } data;
} MW_ENDPOINT_DATA;

typedef enum {
    MW_ENDPOINT_OPCODE_READ = 0,
    MW_ENDPOINT_OPCODE_WRITE = 1,
} MW_ENDPOINT_OPCODE;

typedef struct {
    MW_ENDPOINT_OPCODE opcode;
    uint16_t id;
    MW_ENDPOINT_DATA data;
} MW_ENDPOINT;

/**
 */
typedef enum {
    MW_HEARTBEAT_CMD                  = 0x001,
    MW_ESTOP_CMD                      = 0x002,
    MW_GET_ERROR_CMD                  = 0x003,
    MW_RXSDO_CMD                      = 0x004,
    MW_TXSDO_CMD                      = 0x005,
    MW_SET_AXIS_NODE_ID_CMD           = 0x006,
    MW_SET_AXIS_STATE_CMD             = 0x007,
    MW_MIT_CONTROL_CMD                = 0x008,
    MW_GET_ENCODER_ESTIMATES_CMD      = 0x009,
    MW_GET_ENCODER_COUNT_CMD          = 0x00A,
    MW_SET_CONTROLLER_MODE_CMD        = 0x00B,
    MW_SET_INPUT_POS_CMD              = 0x00C,
    MW_SET_INPUT_VEL_CMD              = 0x00D,
    MW_SET_INPUT_TORQUE_CMD           = 0x00E,
    MW_SET_LIMITS_CMD                 = 0x00F,
    MW_START_ANTICOGGING_CMD          = 0x010,
    MW_SET_TRAJ_VEL_LIMIT_CMD         = 0x011,
    MW_SET_TRAJ_ACCEL_LIMIT_CMD       = 0x012,
    MW_SET_TRAJ_INERTIA_CMD           = 0x013,
    MW_GET_IQ_CMD                     = 0x014,
    MW_GET_SENSORLESS_ESTIMATES_CMD   = 0x015,
    MW_REBOOT_CMD                     = 0x016,
    MW_GET_BUS_VOLTAGE_CURRENT_CMD    = 0x017,
    MW_CLEAR_ERRORS_CMD               = 0x018,
    MW_SET_LINEAR_COUNT_CMD           = 0x019,
    MW_SET_POS_GAIN_CMD               = 0x01A,
    MW_SET_VEL_GAIN_CMD               = 0x01B,
    MW_GET_TORQUES_CMD                = 0x01C,
    MW_GET_POWERS_CMD                 = 0x01D,
    MW_DISABLE_CAN_CMD                = 0x01E,
    MW_SAVE_CONFIGURATION_CMD         = 0x01F
} MW_CMD_ID;

/**
 */
typedef enum { 
    MW_AXIS_STATE_UNDEFINED                            = 0x0,
    MW_AXIS_STATE_IDLE                                 = 0x1,
    MW_AXIS_STATE_STARTUP_SEQUENCE                     = 0x2,
    MW_AXIS_STATE_FULL_CALIBRATION_SEQUENCE            = 0x3,
    MW_AXIS_STATE_MOTOR_CALIBRATION                    = 0x4,
    MW_AXIS_STATE_ENCODER_INDEX_SEARCH                 = 0x6,
    MW_AXIS_STATE_ENCODER_OFFSET_CALIBRATION           = 0x7,
    MW_AXIS_STATE_CLOSED_LOOP_CONTROL                  = 0x8,
    MW_AXIS_STATE_LOCKIN_SPIN                          = 0x9,
    MW_AXIS_STATE_ENCODER_DIR_FIND                     = 0xA,
    MW_AXIS_STATE_HOMING                               = 0xB,
    MW_AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION    = 0xC,
    MW_AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION       = 0XD,
    MW_AXIS_STATE_ANTICOGGING_CALIBRATION              = 0XE
} MW_MOTER_STATE;

/**
 */
typedef enum { 
    MW_VOLTAGE_CONTROL          = 0,
    MW_TORQUE_CONTROL           = 1,
    MW_VELOCITY_CONTROL         = 2,
    MW_POSITION_CONTROL         = 3
} MW_CONTROL_MODE;

/**
 */
typedef enum { 
    MW_IDLE_INPUT               = 0,
    MW_DIRECT_CONTROL_INPUT     = 1,
    MW_RAMP_RATE_INPUT          = 2,
    MW_POSITION_FILTERING_INPUT = 3,
    MW_TRAPEZOIDAL_CURVE_INPUT  = 5,
    MW_TORQUE_RAMP_INPUT        = 6,
    MW_MIT_INPUT                = 9
} MW_INPUT_MODE;

/**
 */
typedef enum {
    MW_MOTOR_ERROR = 0,
    MW_ENCODER_ERROR = 1,
    MW_SENSORLESS_ERROR = 2,
    MW_CONTROLLER_ERROR = 3,
} MW_ERROR_TYPE;

/**
 */
typedef struct {
    double targetPos;
    double ffVel;
    double kp;
    double kd;
    double ffTorque;
} MW_MIT_CTRL_INPUT;

/**
 */
typedef struct {
    uint8_t busId;
    uint8_t nodeId;
    
    struct {                                  
        uint32_t axisError;
        uint8_t motorErrorFlag;
        uint8_t encoderErrorFlag;
        uint8_t controllerErrorFlag;
    } ErrorStatus;
    uint32_t error;
    uint8_t currentState;
                                           
    float encoderPosEstimate;
    float encoderVelEstimate;
    float sensorlessPosEstimate;
    float sensorlessVelEstimate;
    float torque;
    float torqueSetpoint;
    float torqueConstant;
    int32_t shadowCount;
    int32_t countInCPR;
    float iqSetpoint;
    float iqMeasured;
                                           
    float busVoltage;
    float busCurrent;
    float electricalPower;
    float mechanicalPower;
    float motorTemperature;
    float fetTemperature;
                                           
    MW_MIT_CTRL_INPUT motorMIT;
                                           
    uint8_t controlMode;
    uint8_t inputMode;
    float velGain;
    float velIntegratorGain;
    float posGain;
                                      
    MW_ENDPOINT EndpointData;
} MW_MOTOR_DATA;

typedef void (*MotorSender)(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize);
typedef void (*MotorNotifier)(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId);

typedef struct {
    uint8_t busId;
    uint8_t nodeId;
    MW_MOTOR_DATA *motorData;
    MotorSender    sender;
    MotorNotifier  notifier;
} MWMotorAccessInfo;


extern MWMotorAccessInfo motors[MAX_BUS_NUM][MAX_MOTOR_NUM_PER_BUS];


extern void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId);
extern void MotorSet(uint8_t busId, uint8_t can_id, uint8_t *data, uint8_t dataSize); 

/**
 * 
 * 
 */
extern uint8_t MWRegisterMotor(MWMotorAccessInfo motor);

/**
 * 
 * 
 */
extern void MWReceiver(uint8_t busId, uint32_t canId, uint8_t *data);

/**
 * 
 * @note cmd_id: 0x002
 */
extern void MWEstop(uint8_t busId, uint8_t nodeId);

/**
 * 
 * 
 * @note cmd_id: 0x003
 */
extern void MWGetMotorError(uint8_t busId, uint8_t nodeId, MW_ERROR_TYPE errorType);

/**
 * 
 * @note cmd_id: 0x004
 */
extern void MWRxSdo(uint8_t busId, uint8_t nodeId, MW_ENDPOINT endpointData);

/**
 * 
 * @note cmd_id: 0x006
 */
extern void MWSetAxisNodeID(uint8_t busId, uint8_t nodeId, uint8_t newNodeId, MWMotorAccessInfo *motorInfo);

/**
 * 
 * @note cmd_id: 0x007
 */
extern void MWSetAxisState(uint8_t busId, uint8_t nodeId, MW_MOTER_STATE state);

/**
 * 
 * @note cmd_id: 0x008
 */
extern void MWMitControl(uint8_t busId, uint8_t nodeId, MW_MIT_CTRL_INPUT *mit);

/**
 * 
 * @note cmd_id: 0x009
 */
extern void MWGetEncoderEstimates(uint8_t busId, uint8_t nodeId);

/**
 * 
 * @note cmd_id: 0x00B
 */
extern void MWSetControllerMode(uint8_t busId, uint8_t nodeId, MW_CONTROL_MODE ctrlMode, MW_INPUT_MODE inputMode);

/**
 * 
 * @note cmd_id: 0x00C
 */
extern void MWPosControl(uint8_t busId, uint8_t nodeId, float inputPos, int16_t velFF, int16_t torqueFF);

/**
 * 
 * @note cmd_id: 0x00D
 */
extern void MWVelControl(uint8_t busId, uint8_t nodeId, float inputVel, float torqueFF);

/**
 * 
 * @note cmd_id: 0x00E
 */
extern void MWTorqueControl(uint8_t busId, uint8_t nodeId, float inputTorque);

/**
 * 
 * 
 * @note cmd_id: 0x00F
 */
extern void MWSetLimits(uint8_t busId, uint8_t nodeId, float velLim, float currLim);

/**
 * 
 * @note cmd_id: 0x010
 */
extern void MWStartAnticogging(uint8_t busId, uint8_t nodeId);

/**
 * 
 * @note cmd_id: 0x011
 */
extern void MWSetTrajVelLimit(uint8_t busId, uint8_t nodeId, float velLim);

/**
 * 
 * @note cmd_id: 0x012
 */
extern void MWSetTrajAccelLimits(uint8_t busId, uint8_t nodeId, float accLim, float decLim);

/**
 * 
 * @note cmd_id: 0x013
 */
extern void MWSetTrajInertia(uint8_t busId, uint8_t nodeId, float inertia);

/**
 * 
 * @note cmd_id: 0x016
 */
extern void MWReboot(uint8_t busId, uint8_t nodeId);

/**
 * 
 * @note cmd_id: 0x018
 */
extern void MWClearErrors(uint8_t busId, uint8_t nodeId);

/**

 * @note cmd_id: 0x01A
 */
extern void MWSetPosGain(uint8_t busId, uint8_t nodeId, float posGain);

/**

 * @note cmd_id: 0x01B
 */
extern void MWSetVelGain(uint8_t busId, uint8_t nodeId, float velGain, float velIntGain);

/**
 * 
 * @note cmd_id: 0x01E
 */
extern void MWDisableCAN(uint8_t busId, uint8_t nodeId);

/**
 * 
 * @note cmd_id: 0x01F
 */
extern void MWSaveConfigeration(uint8_t busId, uint8_t nodeId);

#endif
