/*
 * @Description: 
 * @Author: Ali.
 * @Date: 2025-10-01 16:18:01
 * @LastEditTime: 2025-10-06 16:36:43
 * @LastEditors: Ali.
 */

#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H
#include "struct_typedef.h"
#include "dj_motor_ctrl.h"
#include "pid.h"
#include "remote_control.h"
#include "user_lib.h"
#include "INS_task.h"
#include "communicate_task.h"
#include "cmsis_os.h"
#include "chassis_behaviour.h"
#include "arm_math.h"
#include "key_task.h"
#include "dm_motor_ctrl.h"

//************************************************control or task definition**********************************************//
#define PID_STRUCT_NUM_DM  10
#define CHASSIS_CONTROL_FREQUENCE 500.0f
//*****************************************************transformation****************************************************************** */
//rc channel
#define CHASSIS_X_CHANNEL 1  //forward & backward
#define CHASSIS_Y_CHANNEL 0  //left & right
#define CHASSIS_WZ_CHANNEL 2 //rotate
#define CHASSIS_MODE_CHANNEL 0
#define CHASSIS_RC_DEADLINE 50//10  //limit

#define RC_POS_SET_4340 0.0000012
#define YAW_MAX_RAD 3.1415926
#define YAW_ANGLE_PID_KP                 100.0f//400.0f
#define YAW_ANGLE_PID_KI                 0.00f
#define YAW_ANGLE_PID_KD                 0.1f
#define YAW_PID_ANGLE_MAX_OUT            600.0f 
#define YAW_PID_ANGLE_MAX_IOUT           0.0f 

//speed ring PID
#define YAW_SPEED_PID_KP                 0.01f//0.250f
#define YAW_SPEED_PID_KI                 0.0f//0.001f
#define YAW_SPEED_PID_KD                 0.007f//0.0018f
#define YAW_PID_SPEED_MAX_OUT            25.0f 
#define YAW_PID_SPEED_MAX_IOUT           0.0f 

#define PITCH_ANGLE_PID_KP                 100.0f//400.0f
#define PITCH_ANGLE_PID_KI                 0.00f
#define PITCH_ANGLE_PID_KD                 0.1f
#define PITCH_PID_ANGLE_MAX_OUT            600.0f 
#define PITCH_PID_ANGLE_MAX_IOUT           0.0f 

//speed ring PID
#define PITCH_SPEED_PID_KP                 0.01f//0.250f
#define PITCH_SPEED_PID_KI                 0.0f//0.001f
#define PITCH_SPEED_PID_KD                 0.007f//0.0018f
#define PITCH_PID_SPEED_MAX_OUT            25.0f 
#define PITCH_PID_SPEED_MAX_IOUT           0.0f 
//motor to chassis transformanton coefficient
//电机转速→底盘线速度
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VX 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VY 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_WZ 0.25f




//motor to chassis transformanton coefficient
//电机转速→底盘线速度
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VX 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VY 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_WZ 0.25f


//***************************************************key control**************************************************************************************** */

#define SWING_KEY KEY_PRESSED_OFFSET_CTRL
#define CHASSIS_FRONT_KEY KEY_PRESSED_OFFSET_W
#define CHASSIS_BACK_KEY KEY_PRESSED_OFFSET_S
#define CHASSIS_LEFT_KEY KEY_PRESSED_OFFSET_A
#define CHASSIS_RIGHT_KEY KEY_PRESSED_OFFSET_D


//********************************************************actual value parametre************************************************************** */

#define MAX_MOTOR_CAN_CURRENT 16000.0f
#define MAX_WHEEL_SPEED 4.0f

//Hui
#define HALF_MAX_SPEED  1.80f
#define MAX_SPEED				3.50f

#define CHASSIS_WZ_SET_SCALE 0.1f
#define SWING_NO_MOVE_ANGLE 0.7f
#define SWING_MOVE_ANGLE 0.31415926535897932384626433832795f

// //chassis motor speed PID
// //底盘电机速度环PID
// #define M3505_MOTOR_SPEED_PID_KP 15000.0f
// #define M3505_MOTOR_SPEED_PID_KI 10.0f
// #define M3505_MOTOR_SPEED_PID_KD 0.0f
// #define M3505_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT
// #define M3505_MOTOR_SPEED_PID_MAX_IOUT 2000.0f

//chassis follow angle PID  (chassis yaw)   version1
#define CHASSIS_FOLLOW_GIMBAL_PID_KP 40.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI 0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KD 0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 6.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT 0.2f


//**************************************************engineer***************************************************************** */
//周长
#define PERIMETER 													152.55f
//chassis衰减比
#define CHASSIS_DECELE_RATIO 								19
//*********************************************************************************************************************************** */


/*---------------------------------------------else-------------------------------------------------------------------------*/
/*******************************一节低通滤波参数************************/
//采样时间，与任务控制时间一致1ms
#define CHASSIS_CONTROL_TIME 0.001f   
#define CHASSIS_CONTROL_TIME_W 0.001f  
// #define CHASSIS_CONTROL_TIME 0.002f

// FIR 滤波器系数——
// 一阶（长度=1）的“滑动平均”退化成指数移动平均（EMA）时的增益权重。

// 底盘上纵向（Y）通常加速度变化更剧烈（急加减速、撞击），
// 所以给它更大的 α（1/3），让滤波后滞后小一点，响应更快；
// 横向（X）变化相对缓和，用更小的 α（1/6） 把高频振动抹得更干净。
// #define CHASSIS_ACCEL_X_NUM 0.1666666667f
// #define CHASSIS_ACCEL_Y_NUM 0.3333333333f
//时间常数，与滤波器的截止频率相关，越大，滤波效果越好
#define CHASSIS_ACCEL_X_NUM 0.01666667//0.1666666667f
#define CHASSIS_ACCEL_Y_NUM 0.01666667//0.1666666667f
#define CHASSIS_ACCEL_W_NUM 0.01666667//0.1666666667f

/*******************************轮组数据*******************************/
#define R       MOTOR_DISTANCE_TO_CENTER


//电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191

//specificly
// 想拿“角速度”：rpm × 0.10472 → rad/s
// 想拿“线速度”：再 × 轮半径；如果电机带减速箱，还要 ÷ 减速比。
//3508rpm r/min -> rad/s
// #define M3508_MOTOR_RPM_TO_VECTOR 0.000415809748903494517209f
// #define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR
//1:14减速比
#define M3508_MOTOR_RPM_TO_VECTOR 	WHEEL_CIRCUMFERENCE/60.0f/14	
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR


//轮距300mm 0.3m
#define TRACK_WIDTH							0.257.5f
//轴距300mm 0.3m
#define WHEEL_BASE							0.257.5f



//小陀螺半径 m 车体是正方形则直接×1.414 对角线一半
// #define MOTOR_DISTANCE_TO_CENTER 0.2f   //轮距半径，用来把“轮速差”变成“底盘自转角速度

#define MOTOR_DISTANCE_TO_CENTER 	WHEEL_BASE/2.0f*1.414f

//小陀螺周长
#define SMALL_TOP_CIRCUMFERENCE	 	MOTOR_DISTANCE_TO_CENTER*2*3.1415926f			

//轮子半径  m 
#define WHEEL_HALF_SIZE 	0.06f

//轮子周长	m
#define WHEEL_CIRCUMFERENCE				WHEEL_HALF_SIZE*2*3.1415926f  	

//前进最大速度  3.597498/s   --8911
//									0						0
// #define NORMAL_MAX_CHASSIS_SPEED_X 2.0f
// #define NORMAL_MAX_CHASSIS_SPEED_Y 1.5f
#define NORMAL_MAX_CHASSIS_SPEED_X 3.597498f
#define NORMAL_MAX_CHASSIS_SPEED_Y 3.597498f
#define NORMAL_MAX_CHASSIS_SPEED_W 3.597498f


//transformation coeffcient
// #define CHASSIS_VX_RC_SEN 0.006f   //to cahssis speed(m/s)
// #define CHASSIS_VY_RC_SEN 0.005f   //to cahssis speed(m/s)
#define CHASSIS_ANGLE_Z_RC_SEN 0.000002f    //follow gimbal mode: rc  value transform to z angle
// #define CHASSIS_WZ_RC_SEN 0.01f   //no follow gimble mode: rc value transform to angular velocity

//减速比14，rpm: 圈/min
//遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例	
#define CHASSIS_VX_RC_SEN            0.0054507f

//遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define CHASSIS_VY_RC_SEN 					 0.00475999f

//不跟随云台的时候 遥控器的yaw遥杆（max 660）转化成车体旋转速度的比例
#define CHASSIS_WZ_RC_SEN 					 0.0054507f



// #define CHASSIS_TASK_INIT_TIME 357
// #define CHASSIS_CONTROL_TIME_MS 2
#define CHASSIS_TASK_INIT_TIME 2000
#define CHASSIS_CONTROL_TIME_MS 1000
// #define CHASSIS_X_CHANNEL	2
// #define CHASSIS_Y_CHANNEL 3
// #define CHASSIS_W_CHANNEL 0

//y轴
#define GIM_Y_ECD_1				8116.0f
#define GIM_Y_ECD_2				3213.0f
#define GIM_Y_ECD_3				7614.0f
#define GIM_Y_ECD_4				3843.0f


//电机编码值转化成角度值
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD 0.0439453125f //      2*  PI  /8192
#endif
//****************************************************************************************************************************** */
// 全局变量

// 1. 系统物理参数（与你的MATLAB代码一致）
#define MW          0.176f       // 1轮子质量(kg)
#define MS          10.58f     // 机体质量(kg) = 12.58 - 2*MW
#define JW          0.0015f    // 轮子总转动惯量(kg·m2) = 7.5*0.012*2
#define JS          0.4232f    // 机体转动惯量(kg·m2) = MS*0.22
#define l           0.1f       // 轮子轴心到机体重心距离(m)
#define rr           0.0675f    // 轮子半径(m)
#define g           9.8f       // 重力加速度(m/s2)

// 2. LQR增益矩阵（选择你MATLAB计算的其中一组，此处用第一组）
#define K1          -1.69031f  // 轮子角度w的反馈系数
#define K2          -1.31884  // 轮子角速度w1的反馈系数
#define K3          -67.552f  // 机体倾角s的反馈系数
#define K4          -7.6025f  // 机体倾角速度s1的反馈系数
typedef enum
{
	DM0_angle_pid,
	DM0_speed_pid,
	DM1_angle_pid,
	DM1_speed_pid,
	DM2_angle_pid,
	DM2_speed_pid,
	DM3_angle_pid,
	DM3_speed_pid
}DM_PID_NUM;
// 3. 状态量结构体（对应x = [w, w1, s, s1]）
typedef struct {
    float w[4];    // 轮子角度(rad)：来自3508编码器反馈
    float w1[4];   // 轮子角速度(rad/s)：3508转速转换（转速r/min → rad/s：w1 = 转速*2π/60）
    float s;    // 机体倾角(rad)：来自MPU6050（经互补滤波）
    float s1;   // 机体倾角速度(rad/s)：来自MPU6050陀螺仪
} LQR_StateTypeDef;

// 4. 控制量结构体
typedef struct {
    float u[4];    // LQR计算的控制量（理想扭矩相关）
    int32_t current[4]; // 转换为3508的电流指令（mA）
} LQR_ControlTypeDef;
typedef enum
{
CHASSIS_VECTOR_FOLLOW_CHASSIS_YAW,
	CHASSIS_VECTOR_ZERO_FORCE,
	CHASSIS_VECTOR_NO_FOLLOW_YAW
	
} chassis_mode_e;

typedef struct
{
  const motor_measure_t *chassis_motor_measure;
  fp32 accel;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
} chassis_motor_t;

typedef struct
{
  const Remote_Info_Typedef *chassis_RC;               //the point to remote control

  const bmi088_real_data_t *chassis_bmi088_data;    //获取陀螺仪解算出的欧拉角指针
// const fp32 *chassis_INS_angle;             //the point to the euler angle of gyro sensor.
  const gimbal_data_t *get_gimbal_data;								//底盘获得云台数据   //************temporary annotation*************** */

  chassis_mode_e chassis_mode;               //state machine. 
  chassis_mode_e last_chassis_mode;          //last state machine.
  chassis_motor_t motor_chassis[4]; //[4];          //chassis motor data.
	LQR_StateTypeDef *LQR_State;
	LQR_ControlTypeDef  *LQR_Control;
 // pid_type_def chassis_h[0];             //高度pid
	//pid_type_def pitch_pid;
	motor_t *motor_joint[5];	//DM电机参数	
	fp32 joint_angle_max[5];//角度限幅
	fp32 joint_angle_min[5];	
	pid_type_def joint_motor_pid[PID_STRUCT_NUM_DM];	//达妙关节电机	
  first_order_filter_type_t chassis_cmd_slow_set_vx;  //use first order filter to slow set-point.
  first_order_filter_type_t chassis_cmd_slow_set_vy;  //use first order filter to slow set-point.
  first_order_filter_type_t chassis_cmd_slow_set_wz;  //一阶低通滤波减缓设定值
 	fp32 joint_motor_speed_back[5];
	fp32 joint_motor_speed_set[5];
	fp32 joint_motor_angle_back[5];
	fp32 joint_motor_angle_set[5];
  fp32 vx;                          //chassis vertical speed, positive means forward,unit m/s. 
	fp32 vy;
  fp32 wz;                          //chassis rotation speed, positive means counterclockwise,unit rad/s.
  fp32 vx_set;	//chassis set vertical speed,positive means forward,unit m/s.
  fp32 wz_set;                      //chassis set rotation speed,positive means counterclockwise,unit rad/s.
	fp32 vy_set;
  
  fp32 wz_rad;																				// rad/s

  fp32 chassis_relative_angle;      //the relative angle between chassis and gimbal，单位 rad
  fp32 chassis_relative_angle_set;  //the set relative angle.
  fp32 chassis_pitch_set; 

fp32 chassis_yaw_set;

  fp32 vx_max_speed;  //max forward speed, unit m/s.
  fp32 vx_min_speed;  //max backward speed, unit m/s.
  fp32 wz_max_speed;  //左方向最大速度 单位m/s
  fp32 wz_min_speed;  //右方向最大速度 单位m/s

	//总姿态 = 底盘姿态（陀螺仪） + 云台相对底盘的角度（电机编码器）
  fp32 chassis_yaw;   //the yaw angle calculated by gyro sensor and gimbal motor
  fp32 chassis_pitch; //the pitch angle calculated by gyro sensor and gimbal motor.
  fp32 chassis_roll;  //the roll angle calculated by gyro sensor and gimbal motor.
	
//  DebugData chassis_debug_data;   //*********************************temporary annotation******************************************** */

} chassis_move_t;

extern chassis_move_t chassis_move;


extern void chassis_task(void const *pvParameters);

extern void chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set, chassis_move_t *chassis_move_rc_to_vector);

extern void chassis_rc_to_control_vector_plus(fp32 *vx_set, fp32 *vy_set, fp32 *wz_set, chassis_move_t *chassis_move_rc_to_vector);




typedef enum
{
  CHASSIS_ZERO_FORCE,                     //chassis no force
  CHASSIS_NO_MOVE,                        //jump
  CHASSIS_NO_FOLLOW_YAW,                  //no follow yaw ,angle open,but speed closed

} chassis_behaviour_e;

#define CHASSIS_OPEN_RC_SCALE 10

extern void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode);
extern void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set, chassis_move_t *chassis_move_rc_to_vector);
//static uint8_t chassis_motor_detect(void);
//const DebugData* get_chassis_Debug(void);   //********************temporary annotation************************************************ */

#endif
