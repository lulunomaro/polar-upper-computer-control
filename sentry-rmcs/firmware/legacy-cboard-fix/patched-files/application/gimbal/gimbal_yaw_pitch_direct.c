/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       gimbal_yaw_pitch.c/h
  * @brief      yaw_pitch云台控制器。
  * @note       包括初始化，目标量更新、状态量更新、控制量计算与直接控制量的发送
  * @history
  *  Version    Date            Author          Modification
  *   V1.1.0    2024-11-3     Harry_Wong        1. 完成云台所有基本控制
  *   V1.1.1    2024-11-11    Harry_Wong        1.为云台随动添加了yaw轴偏转角度的API
  *   V1.1.2    2024-11-25    Harry_Wong        1.云台模式设置逻辑重构，准备函数给底盘表明是否处于初始化模式
  *   V1.1.3    2024-12-16    Harry_Wong        1.云台的imu获取方式被更改为函数传递，防止Subcribe（）函数停用造成影响 
                                                2.云台在遥控器断联情况下直接发送0电流，防止赛场上出现意外情况影响稳定性
  *   V1.2.0    2025-2-25     Harry_Wong        1.向上位机发送数据进行了优化，采用了电机角度差值控制：（电机实际角度 - 电机中值角度）* 电机旋转方向 （距离中间的偏移角度）
                                                2.添加了Gimbal_direct_ecd_to_imu（）函数 接受上位机返回的目标角度，并且跟发送角度做差得到角度期望偏移值并映射成为云台imu的期望角度值
                                                3. Reference（） AUTO_AIM 模式下的reference计算方法进行了更改：将返回值进行Gimbal_direct_ecd_to_imu（）运算得到结果作为云台的目标角度
                                                4. 删除了 imu_base 变量 ，现在云台已经不需要在第一次校准的时候记录imu初始值了
                                                5.Console() INIT 模式下的PID计算优化：所有云台的旋转计算参考值已经更改为imu相关数据，尽可能的减轻调教负担
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
**/

#include "gimbal_yaw_pitch_direct.h"
#if (GIMBAL_TYPE == GIMBAL_YAW_PITCH_DIRECT)
Gimbal_s gimbal_direct;
PID_t gimbal_direct_pid;

/*---------------------- 自瞄安全参数 ----------------------*/
//云台任务周期：gimbal_task.c 里 #define GIMBAL_CONTROL_TIME 1 => 1 ms / 1 kHz
#define GIMBAL_TASK_PERIOD_MS   (1.0f)

//TRACKING 下参考 yaw 的最大变化率 (rad/s)。
//  * 必须 > 底盘小陀螺角速度，否则转起来自瞄跟不上；
//  * 也不要超过云台真正能稳定输出的角速度，否则等于没限速。
#define GIMBAL_REF_SLEW_RATE    (10.0f)

//换算成"每周期最大步进" (rad)
#define GIMBAL_REF_SLEW_STEP    (GIMBAL_REF_SLEW_RATE * GIMBAL_TASK_PERIOD_MS / 1000.0f)


/*--------------------------------Internal functions---------------------------------------*/
/**以下函数均不会被外部调用，请注意！**/

/*----------------angle_solution--------------------*/

/**
 * @brief          解算imu和电机角度的差值（用于更新云台的限位范围）,确认新的电机中值对应的imu值
 * @param[in]      none
 * @retval         none
 */

void Angle_solution(void)
{
  float motor_feedback=gimbal_direct.pitch.fdb.pos,imu_feedback=gimbal_direct.feedback_pos.pitch,motor_mid=GIMBAL_DIRECT_PITCH_MID,imu_mid=0.0;
  float motor_delta=gimbal_direct.pitch.direction*(motor_feedback-motor_mid),imu_delta=imu_feedback-imu_mid;
  gimbal_direct.angle_zero_for_imu=imu_delta-motor_delta;
}

/*----------------Gimbal_direct_init_judge--------------------*/
/**
 * @brief          判断是否需要继续初始化云台校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */

bool Gimbal_direct_init_judge (void)
{
  if ( ((gimbal_direct.reference.yaw-gimbal_direct.yaw.fdb.pos<0.003f && (-0.003f)<gimbal_direct.reference.yaw-gimbal_direct.yaw.fdb.pos) && (gimbal_direct.reference.pitch-gimbal_direct.pitch.fdb.pos<0.003f && (-0.003f)<gimbal_direct.reference.pitch-gimbal_direct.pitch.fdb.pos) ) || gimbal_direct.init_timer>=GIMBAL_INIT_TIME )
  {
    return true;
  }
  else
  {
    return false;
  }
}
/*----------------pitch_init_judge--------------------*/
/**
 * @brief          判断是否需要继续初始化云台校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */

bool pitch_init_judge (void)
{
  if (  (gimbal_direct.reference.pitch-gimbal_direct.feedback_pos.pitch<0.01f && (-0.01f)<gimbal_direct.reference.pitch-gimbal_direct.feedback_pos.pitch) )  
  {
    return true;
  }
  else
  {
    return false;
  }
}

/*-------------------------The end of internal functions--------------------------------------*/

/* ---------------- GetGimbalDeltaYawMid -------------------- */

/**
 * @brief          (rad) 获取yaw轴和中值的差值
 * @param[in]      none
 * @retval         float
 */
inline float GetGimbalDeltaYawMid(void)
{
  return loop_fp32_constrain(gimbal_direct.yaw.fdb.pos-GIMBAL_DIRECT_YAW_MID,-M_PI,M_PI);
}

/* ---------------- GetGimbalInitJudgeReturn -------------------- */

/**
 * @brief          对外宣称自己是否继续校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */
inline bool GetGimbalInitJudgeReturn(void)
{
  return gimbal_direct.init_continue;
}

/* --------------------- CmdGimbalJointState ------------------- */

/**
 * @brief          返回云台的imu基准值
 * @param[in]      uint8_t 轴id
 * @retval         云台的基准值返回 （float)
 */
inline float CmdGimbalJointState(uint8_t axis)
{
  if ( axis == AX_PITCH )
  {
    return loop_fp32_constrain( -(gimbal_direct.feedback_pos.pitch - gimbal_direct.init_base.pitch) + gimbal_direct.pitch.direction * (gimbal_direct.pitch.fdb.pos - GIMBAL_DIRECT_PITCH_MID), -M_PI , M_PI);
  }
  else if ( axis == AX_YAW )
  {
    return loop_fp32_constrain( -(gimbal_direct.feedback_pos.yaw - gimbal_direct.init_base.yaw) + gimbal_direct.yaw.direction * (gimbal_direct.yaw.fdb.pos - GIMBAL_DIRECT_YAW_MID) ,-M_PI , M_PI); 
  }
  else 
  {
    return 0.0;
  }
}


/*-------------------- Init --------------------*/

/**
 * @brief          初始化
 * @param[in]      none
 * @retval         none
 */
void GimbalInit(void) 
{
  //step1 获取所有所需变量指针
   gimbal_direct.rc = get_remote_control_point(); 
   //step2 置零所有值
   gimbal_direct.reference.pitch=0;
   gimbal_direct.reference.yaw=0;

   gimbal_direct.feedback_pos.pitch=0;
   gimbal_direct.feedback_pos.yaw=0;

   gimbal_direct.feedback_vel.pitch=0;
   gimbal_direct.feedback_vel.yaw=0;

   gimbal_direct.upper_limit.pitch=GIMBAL_UPPER_LIMIT_PITCH;

   gimbal_direct.lower_limit.pitch=GIMBAL_LOWER_LIMIT_PITCH;
   //step3 PID数据清零，设置PID参数
   const static fp32 gimbal_yaw_angle[3]={KP_GIMBAL_YAW_ANGLE,KI_GIMBAL_YAW_ANGLE,KD_GIMBAL_YAW_ANGLE};
   const static fp32 gimbal_yaw_velocity[3]={KP_GIMBAL_YAW_VELOCITY,KI_GIMBAL_YAW_VELOCITY,KD_GIMBAL_YAW_VELOCITY};
   
	 const static fp32 gimbal_pitch_angle[3]={KP_GIMBAL_PITCH_ANGLE,KI_GIMBAL_PITCH_ANGLE,KD_GIMBAL_PITCH_ANGLE};
   const static fp32 gimbal_pitch_velocity[3]={KP_GIMBAL_PITCH_VELOCITY,KI_GIMBAL_PITCH_VELOCITY,KD_GIMBAL_PITCH_VELOCITY};

   PID_init(&gimbal_direct_pid.yaw_angle,PID_POSITION,gimbal_yaw_angle,MAX_OUT_GIMBAL_YAW_ANGLE,MAX_IOUT_GIMBAL_YAW_ANGLE);
   PID_init(&gimbal_direct_pid.yaw_velocity,PID_POSITION,gimbal_yaw_velocity,MAX_OUT_GIMBAL_YAW_VELOCITY,MAX_IOUT_GIMBAL_YAW_VELOCITY);

   PID_init(&gimbal_direct_pid.pitch_angle,PID_POSITION,gimbal_pitch_angle,MAX_OUT_GIMBAL_PITCH_ANGLE,MAX_IOUT_GIMBAL_PITCH_ANGLE);
   PID_init(&gimbal_direct_pid.pitch_velocity,PID_POSITION,gimbal_pitch_velocity,MAX_OUT_GIMBAL_PITCH_VELOCITY,MAX_IOUT_GIMBAL_PITCH_VELOCITY);

   //step4 初始化电机
   MotorInit(&gimbal_direct.yaw,GIMBAL_DIRECT_YAW_ID,GIMBAL_DIRECT_YAW_CAN,GIMBAL_DIRECT_YAW_MOTOR_TYPE,GIMBAL_DIRECT_YAW_DIRECTION,GIMBAL_DIRECT_YAW_REDUCTION_RATIO,GIMBAL_DIRECT_YAW_MODE);
   MotorInit(&gimbal_direct.pitch,GIMBAL_DIRECT_PITCH_ID,GIMBAL_DIRECT_PITCH_CAN,GIMBAL_DIRECT_PITCH_MOTOR_TYPE,GIMBAL_DIRECT_PITCH_DIRECTION,GIMBAL_DIRECT_PITCH_REDUCTION_RATIO,GIMBAL_DIRECT_PITCH_MODE);

   //step5 初始化云台初始化校准相关变量
   gimbal_direct.init_start_time=0;
   gimbal_direct.init_timer=0;
   gimbal_direct.init_continue=false;

   //step6 模式设置初始化
   gimbal_direct.mode=GIMBAL_ZERO_FORCE;
   gimbal_direct.last_mode = GIMBAL_ZERO_FORCE;
   gimbal_direct.mode_before_rc_err = GIMBAL_ZERO_FORCE;

   //step7 云台初始上电位置校准初始化
   gimbal_direct.init_base.pitch = 0.0f;
   gimbal_direct.init_base.yaw   = 0.0f;
   gimbal_direct.init_base_record = false;

   //step8 自瞄行为状态记录初始化
   //上电先当作"没锁定"，等上位机真的发 tracking=1 才进 TRACKING。
   gimbal_direct.aim_mode      = SEARCHING;
   gimbal_direct.last_aim_mode = TRACKING;

   gimbal_direct.search_base_time = 0;
   gimbal_direct.search_time      = 0.0f;

   gimbal_direct.ref_yaw_limited = 0.0f;
   gimbal_direct.ref_yaw_init    = 0;

   gimbal_direct.is_dead      = false;
   gimbal_direct.last_is_dead = false;
   gimbal_direct.trans        = false;
}
/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @param[in]      none
 * @retval         none
 */
void GimbalSetMode(void)
{
  if ( GetRcOffline() )
  {
    gimbal_direct.mode=GIMBAL_DBUS_ERR;
  }

  else if (gimbal_direct.last_mode == GIMBAL_DBUS_ERR)
  {
    gimbal_direct.mode = gimbal_direct.mode_before_rc_err;
  }

  //下档无力
  else if ((switch_is_down(gimbal_direct.rc->rc.s[0]))) //安全档优先级最高
  {
    gimbal_direct.mode=GIMBAL_ZERO_FORCE;
    gimbal_direct.init_continue=false;
  }
  //初始校准模式
  else if (gimbal_direct.mode==GIMBAL_ZERO_FORCE || gimbal_direct.mode==GIMBAL_INIT)  
  {

    gimbal_direct.mode=GIMBAL_INIT;
 
    gimbal_direct.init_continue=Gimbal_direct_init_judge();
    if (gimbal_direct.init_continue==true)//判断是否需要跳出循环
    {
      gimbal_direct.mode=GIMBAL_GAP;
    }
  }
  //上，中档陀螺仪控制
  else if (switch_is_mid(gimbal_direct.rc->rc.s[0]))
  {
    gimbal_direct.mode=GIMBAL_IMU;
  }

  else if (switch_is_up(gimbal_direct.rc->rc.s[0]))
  {
    gimbal_direct.mode= GIMBAL_AUTO_AIM;
  }
}
/*-------------------- Observe --------------------*/
 
/**
 * @brief          更新状态量
 * @param[in]      none
 * @retval         none
 */
void GimbalObserver(void) 
{
  //电机相关数据更新
  GetMotorMeasure(&gimbal_direct.yaw);
  GetMotorMeasure(&gimbal_direct.pitch);

  //IMU相关数据更新
  gimbal_direct.feedback_pos.pitch=GetImuAngle(AX_PITCH);
  gimbal_direct.feedback_pos.yaw=GetImuAngle(AX_YAW);

  gimbal_direct.feedback_vel.pitch=GetImuVelocity(AX_PITCH);
  gimbal_direct.feedback_vel.yaw=GetImuVelocity(AX_YAW);

  Angle_solution();

  gimbal_direct.last_is_dead = gimbal_direct.is_dead;
  get_hp(&gimbal_direct.hp);
  if (gimbal_direct.hp <= 0)
  {
    gimbal_direct.is_dead = true;
  }
  else                                                           
  {
    gimbal_direct.is_dead = false;
  }

  if (gimbal_direct.mode == GIMBAL_INIT) //初始化校准模式时钟更新
  {
    if (gimbal_direct.last_mode != GIMBAL_INIT)
    {
      gimbal_direct.init_start_time=xTaskGetTickCount();
    }

    gimbal_direct.init_timer=xTaskGetTickCount()-gimbal_direct.init_start_time;
  }
  else
  {
      gimbal_direct.init_timer=0;
  }

  if (gimbal_direct.mode == GIMBAL_DBUS_ERR && gimbal_direct.last_mode != GIMBAL_DBUS_ERR )
  {
    gimbal_direct.mode_before_rc_err=gimbal_direct.last_mode;
  }

  gimbal_direct.last_mode=gimbal_direct.mode; //上一运行模式更新

  if ( gimbal_direct.mode == GIMBAL_GAP )
  {
    if (gimbal_direct.init_base_record == false)
    {
      gimbal_direct.init_base.pitch = gimbal_direct.feedback_pos.pitch;
      gimbal_direct.init_base.yaw   = gimbal_direct.feedback_pos.yaw  ;
      gimbal_direct.init_base_record= true ;
    }
  }

  if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
    if (gimbal_direct.last_mode != GIMBAL_AUTO_AIM)
    {
      //刚进自瞄：先当作没锁定，等下一周期看上位机的 tracking
      gimbal_direct.aim_mode      = SEARCHING;
      gimbal_direct.last_aim_mode = TRACKING;
    }
    else
    {
      gimbal_direct.last_aim_mode = gimbal_direct.aim_mode;

      //★ 关键修复：消费上位机的 tracking 标志位。
      //  锁定了才 TRACKING；没锁定 / USB 掉线 / 角度脏 -> SEARCHING。
      //  原来这两个信号都没人读，云台无条件跟随上位机角度，
      //  丢目标时就会大幅度甩出去。
      if (GetSCcmdtracking() == true && GetScCmdGimbalValid() == true)
      {
        gimbal_direct.aim_mode = TRACKING;
      }
      else
      {
        gimbal_direct.aim_mode = SEARCHING;
      }
    }
  }
}

/*-------------------- Reference --------------------*/

/**
 * @brief          更新目标量
 * @param[in]      none
 * @retval         none
 */
void GimbalReference(void) 
{
  if (gimbal_direct.mode == GIMBAL_INIT)
  {
    gimbal_direct.reference.pitch=  loop_fp32_constrain(gimbal_direct.pitch.direction * (GIMBAL_DIRECT_PITCH_MID - gimbal_direct.pitch.fdb.pos) + gimbal_direct.feedback_pos.pitch , -M_PI , M_PI);
    gimbal_direct.reference.yaw=    loop_fp32_constrain(gimbal_direct.yaw.direction   * (GIMBAL_DIRECT_YAW_MID   - gimbal_direct.yaw.fdb.pos  ) + gimbal_direct.feedback_pos.yaw   , -M_PI , M_PI); 
  }

  else if (gimbal_direct.mode == GIMBAL_GAP)
  {
    gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
    gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;
  }

  else if (gimbal_direct.mode==GIMBAL_IMU)
  {
    if (gimbal_direct.last_mode != GIMBAL_IMU)
    {
      gimbal_direct.reference.pitch=gimbal_direct.feedback_pos.pitch;
      gimbal_direct.reference.yaw=gimbal_direct.feedback_pos.yaw;
    }

    else 
    {
      // warning :不建议键鼠跟遥控器同时使用！
      //读取鼠标的移动（还未测试过鼠标）
      //暂时先屏蔽一下鼠标功能
      // gimbal_direct.reference.pitch=fp32_constrain( gimbal_direct.reference.pitch - gimbal_direct.rc->mouse.y/MOUSE_SENSITIVITY , GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu,GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu);      //GetDt7MouseSpeed(AX_YAW)
      // gimbal_direct.reference.yaw  =loop_fp32_constrain( gimbal_direct.reference.yaw - gimbal_direct.rc->mouse.x/MOUSE_SENSITIVITY,-M_PI,M_PI);//GetDt7MouseSpeed(AX_PITCH)
      //读取摇杆的数据
      gimbal_direct.reference.pitch= fp32_constrain(gimbal_direct.reference.pitch-fp32_deadline(gimbal_direct.rc->rc.ch[1], REMOTE_CONTROLLER_MIN_DEADLINE,REMOTE_CONTROLLER_MAX_DEADLINE)/REMOTE_CONTROLLER_SENSITIVITY,GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu,GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu);
      gimbal_direct.reference.yaw = loop_fp32_constrain(gimbal_direct.reference.yaw-fp32_deadline(gimbal_direct.rc->rc.ch[0], REMOTE_CONTROLLER_MIN_DEADLINE,REMOTE_CONTROLLER_MAX_DEADLINE)/REMOTE_CONTROLLER_SENSITIVITY,-M_PI,M_PI);
    }
  }

  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      if (gimbal_direct.aim_mode == SEARCHING)
      {
        //注意：SEARCHING 下 reference.yaw 是"目标角速度"，不是角度！
        //  它直接进 yaw 速度环（见 GimbalConsole 的 SEARCHING 分支），
        //  所以这里不要再对它做角度限幅 / 环绕。
        if (gimbal_direct.last_aim_mode != SEARCHING)
        {
          //刚丢目标：原地停住（yaw 目标角速度 = 0），先给自瞄一次重捕获机会
          gimbal_direct.reference.pitch  = gimbal_direct.feedback_pos.pitch;
          gimbal_direct.reference.yaw    = 0.0f;
          gimbal_direct.search_base_time = xTaskGetTickCount();
        }
        else if ((xTaskGetTickCount() - gimbal_direct.search_base_time) <=
                 SEARCHING_HOLD_TIME)
        {
          //保持时间内继续原地停
          gimbal_direct.reference.pitch = gimbal_direct.feedback_pos.pitch;
          gimbal_direct.reference.yaw   = 0.0f;
        }
        else
        {
          //保持时间结束：开始扫掠
          //俯仰在 0.10~0.20 rad 之间轻轻上下找
          gimbal_direct.reference.pitch = GenerateSinWave(0.05f, 0, 5) + 0.15f;
          //yaw 以 SEARCHING_RATE 的角速度扫
          gimbal_direct.reference.yaw   = SEARCHING_RATE;
        }
      }
      else if (gimbal_direct.aim_mode == TRACKING)
      {
        gimbal_direct.reference.pitch = fp32_constrain(GetScCmdGimbalAngle(AX_PITCH), GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu  , GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu );
        gimbal_direct.reference.yaw   = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -M_PI , M_PI );
      }
  }

  else if (gimbal_direct.mode == GIMBAL_TEST)
  {
    gimbal_direct.reference.pitch = 0.0f;
    gimbal_direct.reference.yaw   = gimbal_direct.init_base.yaw;
  }
}

/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalConsole(void) 
{
  if (gimbal_direct.mode == GIMBAL_ZERO_FORCE || gimbal_direct.mode == GIMBAL_DBUS_ERR)
  {
    gimbal_direct.pitch.set.curr=0;
    gimbal_direct.yaw.set.curr=0;
  }
  else if (gimbal_direct.mode == GIMBAL_IMU || gimbal_direct.mode== GIMBAL_GAP || gimbal_direct.mode == GIMBAL_INIT)
  {
    gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct_pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
    gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct_pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

    fp32 delta_yaw=loop_fp32_constrain(gimbal_direct.reference.yaw-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
    gimbal_direct.yaw.set.vel=PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw);
    gimbal_direct.yaw.set.curr=gimbal_direct.yaw.direction * PID_calc(&gimbal_direct_pid.yaw_velocity,gimbal_direct.feedback_vel.yaw,gimbal_direct.yaw.set.vel);
  }

  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      //pitch 两个子模式都是角度控制
      gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct_pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
      gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct_pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

      if (gimbal_direct.aim_mode == SEARCHING)
      {
        //SEARCHING：reference.yaw 是"目标角速度"，直接进速度环
        gimbal_direct.yaw.set.curr = gimbal_direct.yaw.direction *
            PID_calc(&gimbal_direct_pid.yaw_velocity, gimbal_direct.feedback_vel.yaw,
                     gimbal_direct.reference.yaw);
        //搜索时清掉角度环积分，免得重捕获瞬间被旧积分推一下
        PID_clear(&gimbal_direct_pid.yaw_angle);
        gimbal_direct.ref_yaw_init = 0;   //下次进 TRACKING 重新对齐限速基准
      }
      else
      {
        //★ 关键修复：参考角速率限制。
        //  原来直接把上位机角度当 setpoint，丢目标时那一帧的阶跃会让角度环输出
        //  瞬间顶到 MAX_OUT(13 rad/s)，角速度环随即满电流 30000 —— 这就是
        //  "大幅度甩云台"的根因。这里把参考角的每周期最大变化限制在
        //  GIMBAL_REF_SLEW_STEP（1ms 周期 * 10 rad/s = 0.010 rad），
        //  角度环误差恒小，云台最多按这个速率转过去。
        fp32 d;
        fp32 delta_yaw;

        if (gimbal_direct.ref_yaw_init == 0)
        {
          gimbal_direct.ref_yaw_limited = gimbal_direct.feedback_pos.yaw;
          gimbal_direct.ref_yaw_init    = 1;
        }

        d = loop_fp32_constrain(
            gimbal_direct.reference.yaw - gimbal_direct.ref_yaw_limited, -M_PI, M_PI);
        if (d >  GIMBAL_REF_SLEW_STEP) d =  GIMBAL_REF_SLEW_STEP;
        if (d < -GIMBAL_REF_SLEW_STEP) d = -GIMBAL_REF_SLEW_STEP;
        gimbal_direct.ref_yaw_limited =
            loop_fp32_constrain(gimbal_direct.ref_yaw_limited + d, -M_PI, M_PI);

        delta_yaw=loop_fp32_constrain(gimbal_direct.ref_yaw_limited-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
        gimbal_direct.yaw.set.vel=PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw);
        gimbal_direct.yaw.set.curr=gimbal_direct.yaw.direction * PID_calc(&gimbal_direct_pid.yaw_velocity,gimbal_direct.feedback_vel.yaw,gimbal_direct.yaw.set.vel);
      }
  }

  else if (gimbal_direct.mode == GIMBAL_TEST)
  {
    gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct_pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
    gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct_pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

    fp32 delta_yaw=loop_fp32_constrain(gimbal_direct.reference.yaw-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
    gimbal_direct.yaw.set.vel=PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw);
    gimbal_direct.yaw.set.curr=gimbal_direct.yaw.direction * PID_calc(&gimbal_direct_pid.yaw_velocity,gimbal_direct.feedback_vel.yaw,gimbal_direct.yaw.set.vel);
  }
}
  

/*-------------------- Cmd --------------------*/

/**
 * @brief          发送控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalSendCmd(void) 
{
    CanCmdDjiMotor(GIMBAL_CAN,GIMBAL_STDID,gimbal_direct.yaw.set.curr,gimbal_direct.pitch.set.curr,0,0);
    ModifyDebugDataPackage(3, gimbal_direct.yaw.set.curr,"Gimbal Yaw Cmd");
    
}



#endif  // GIMBAL_YAW_PITCH
