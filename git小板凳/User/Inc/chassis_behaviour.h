/*
 * @Description: 
 * @Author: Ali.
 * @Date: 2025-10-01 16:16:17
 * @LastEditTime: 2025-10-01 16:18:58
 * @LastEditors: ZhangZhenhui.
 */
#ifndef CHASSIS_BEHAVIOUR_H
#define CHASSIS_BEHAVIOUR_H

/*#include "struct_typedef.h"
#include "chassis_task.h"

typedef enum
{
  CHASSIS_ZERO_FORCE,                     //chassis no force
  CHASSIS_NO_MOVE,                        //keep quiete
  CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW,     //normal infantry mode : chassis follows gimbal yaw
  CHASSIS_ENGINEER_FOLLOW_CHASSIS_YAW,    //special engineer mode :chassis follows chassis yaw
  CHASSIS_NO_FOLLOW_YAW,                  //no follow yaw ,angle open,but speed closed
  CHASSIS_OPEN,                           //directly send to can bus
  CHASSIS_FLY,														//飞坡
  CHASSIS_TOP_FOLLOW_GIMBAL_YAW
} chassis_behaviour_e;

#define CHASSIS_OPEN_RC_SCALE 10

extern void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode);
extern void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set, chassis_move_t *chassis_move_rc_to_vector);*/

#endif
