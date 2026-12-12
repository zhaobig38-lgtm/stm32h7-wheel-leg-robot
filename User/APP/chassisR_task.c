/**
  *********************************************************************
  * @file      chassisR_task.c/h
  * @brief     轮腿机器人底盘控制任务, 包含腿长控制、横滚补偿和轮端 LQR 控制。
  * @note      左关节电机 ID 为 0x03, 右关节电机 ID 为 0x01。
  *********************************************************************
  */
	
#include "chassisR_task.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include <math.h>
#include "bsp_usart10.h"

extern INS_t INS;
																
chassis_t chassis_move;
vmc_leg_t vmc;


uint32_t CHASSR_TIME=1;	

float Turn_Kp=1.0f;//0.3f;
float Turn_Kd=-0.05f;//0.04f;
// 偏航转向控制。
float Turn(float Angle,float Gyro)
{  
	 float tor3;

	 if(chassis_move.turn_flag==1)
	 {
		 tor3=(chassis_move.turn_set-Gyro)*Turn_Kd;
	 }
	 else if(chassis_move.turn_flag==0)
	 {
	   tor3=Turn_Kp*(chassis_move.turn_set-Angle)-Gyro*Turn_Kd; 
	 } 
	 return tor3;
}

float turn_T=0.0f;

float leg_kp= 3000.0f;
float leg_kd=	 -40.0f;	 

float mg=3.0f;


//float roll_kp=-100.0f;
//float roll_kd=0.1f;

float roll_kp=0.0f;
float roll_kd=0.0f;


int jump_time;
int finish_time;
float Poly_Coefficient[8][4]={{3.515e-12, -7.2537e-13, 4.388e-14, -0.010351},
{26.7451, -7.9462, 0.83722, -0.087871},
{-65.1454, 23.0838, -3.4635, -0.6282},
{4.0412, -1.3881, 0.028802, -0.06891},
{3.4115e-12, -7.2121e-13, 4.481e-14, -0.010351},
{26.7451, -7.9462, 0.83722, -0.087871},
{-65.1454, 23.0838, -3.4635, -0.6282},
{4.0412, -1.3881, 0.028802, -0.06891}
};

float LQR_K_calc(float *coe,float len)
{ 
  return coe[0]*len*len*len+coe[1]*len*len+coe[2]*len+coe[3];
}

//float lqr_k[8]={ 
//        -0.037f ,  -0.0155f  , -0.8882f,   -0.0815f,
//        -0.037f ,  -0.0155f  , -0.8882f,   -0.0815f
//};


float lqr_k[8]={ 
   -0.18,   -0.01,   -1.5 ,  -0.1151,
   -0.18,   -0.01,   -1.5 ,  -0.1151

};


//float lqr_k[8]={ 
//     -0.037f ,   -0.0155f  , -0.8882f,   -0.0815f,
//     -0.037f ,   -0.0155f  , -0.8882f,   -0.0815f
//};

//float lqr_k[8]={ 
//        -0.008f ,  -0.035f  , -0.7520f,   -0.0704f,
//   -0.008f,   -0.035f,   -0.7520f,   -0.0704f
//};

//float lqr_k[8]={ 
//        -0.0104f ,  -0.0624f  , -0.7520f,   -0.0704f,
//   -0.0104f,   -0.0624f,   -0.7520f,   -0.0704f
//};


float who_work[4]={0,0,0,0};

float pitch_default=0.555f; //平衡点
float v_add=0;
void ChassisR_task(void)
{
	while(INS.ins_flag==0)
	{
	  osDelay(1);	
	}

  ChassisR_init(&chassis_move);

	while(1)
	{	
		chassisR_feedback_update(&chassis_move,&INS,&vmc);// 更新传感器和电机反馈
		
		connect_usart10_process();  //遥控器数据处理
		
		/*轮部处理*/		
//		for(int i=0;i<4;i++)
//		{
//			lqr_k[i]=LQR_K_calc(&Poly_Coefficient[i][0],vmc.left_len);	
//		}
//		for(int j=4;j<8;j++)
//		{
//			lqr_k[j]=LQR_K_calc(&Poly_Coefficient[j][0],vmc.right_len);	
//		}
		
		chassis_move.phi_set=0.25f*((vmc.left_len+vmc.right_len)/2.0f)/0.0455f-pitch_default;// 腿长变化会改变机械平衡点。
		
		
		
																			 
	
		chassis_move.wheel_motor[0].wheel_T=lqr_k[0]*(chassis_move.x_set-chassis_move.x)
													+lqr_k[1]*(chassis_move.v_set-chassis_move.v)
													+lqr_k[2]*(chassis_move.phi_set-chassis_move.myPithR)
													+lqr_k[3]*(chassis_move.d_phi_set-chassis_move.myPithGyroR);
//													+0.9f

		who_work[0]=lqr_k[0]*(chassis_move.x_set-chassis_move.x)*1000.0f;
		who_work[1]=lqr_k[1]*(0.7f*chassis_move.v_set-chassis_move.v)*1000.0f;
		who_work[2]=lqr_k[2]*(chassis_move.phi_set-chassis_move.myPithR)*1000.0f;
		who_work[3]=lqr_k[3]*(chassis_move.d_phi_set-chassis_move.myPithGyroR)*1000.0f;
		
		chassis_move.wheel_motor[1].wheel_T=lqr_k[4]*(chassis_move.x_set-chassis_move.x)
													+lqr_k[5]*(chassis_move.v_set-chassis_move.v)                  //+v_add)
													+lqr_k[6]*(chassis_move.phi_set-chassis_move.myPithR)
													+lqr_k[7]*(chassis_move.d_phi_set-chassis_move.myPithGyroR);



		chassis_move.wheel_motor[0].wheel_T=0.0f-chassis_move.wheel_motor[0].wheel_T;
		
		turn_T= Turn(chassis_move.total_yaw,INS.Gyro[2]);
		
		chassis_move.wheel_motor[0].wheel_T=chassis_move.wheel_motor[0].wheel_T-turn_T;
		chassis_move.wheel_motor[1].wheel_T=chassis_move.wheel_motor[1].wheel_T-turn_T;
																																														 																																											 
		mySaturate(&chassis_move.wheel_motor[0].wheel_T,-0.18f,0.18f);
		mySaturate(&chassis_move.wheel_motor[1].wheel_T,-0.18f,0.18f);


		vmc.roll_F0=roll_kp*(chassis_move.roll_set-chassis_move.myRoll)+roll_kd*INS.Gyro[0];
//		vmc.roll_F0 = 0.0f;
		/*轮部处理*/		


	/*腿部处理*/
	
	/*跳跃处理*/
	if(chassis_move.jump_flag==1||chassis_move.jump_flag==2||chassis_move.jump_flag==3)
	{
    switch(chassis_move.jump_flag)
		{
			case 1:
				
			// 压缩阶段
			vmc.left_F0=mg+leg_kp*(CHASSIS_LEG_LEN_MIN_SAFE-vmc.left_len) + leg_kd*vmc.left_len_dot;			
		  vmc.right_F0=mg+leg_kp*(CHASSIS_LEG_LEN_MIN_SAFE-vmc.right_len) + leg_kd*vmc.right_len_dot;
			
			 if(vmc.left_len<CHASSIS_LEG_LEN_MIN_SAFE&&vmc.right_len<CHASSIS_LEG_LEN_MIN_SAFE)
			 {
				jump_time++;
			 }
			 if(jump_time>=4)
			 {  
				 jump_time=0;
				 chassis_move.jump_flag=2;// 压缩完成, 进入上升加速阶段。
				}
			 break;
		
			case 2:
		
			// 上升加速阶段
			 vmc.left_F0=mg+leg_kp*(CHASSIS_LEG_LEN_MAX_SAFE-vmc.left_len) + leg_kd*vmc.left_len_dot;			
		   vmc.right_F0=mg+leg_kp*(CHASSIS_LEG_LEN_MAX_SAFE-vmc.right_len) + leg_kd*vmc.right_len_dot;
			
			 if(vmc.left_len>CHASSIS_LEG_LEN_MAX_SAFE&&vmc.right_len>CHASSIS_LEG_LEN_MAX_SAFE)
			 {
				jump_time++;
			 }
			 if(jump_time>=2)
			 {  
				 jump_time=0;
				 chassis_move.jump_flag=3;// 上升完成, 进入收腿阶段。
			 }	 
			 break;
			 
			case 3:
			 
			// 收腿阶段
			vmc.left_F0=leg_kp*(CHASSIS_LEG_LEN_MIN_SAFE-vmc.left_len) + leg_kd*vmc.left_len_dot;			
		  vmc.right_F0=leg_kp*(CHASSIS_LEG_LEN_MIN_SAFE-vmc.right_len) + leg_kd*vmc.right_len_dot;
			chassis_move.x_set=chassis_move.x;
		  if(vmc.left_len<CHASSIS_LEG_LEN_MIN_SAFE&&vmc.right_len<CHASSIS_LEG_LEN_MIN_SAFE)
		  {
			 jump_time++;
		  }
		  if(jump_time>=2)
		  { 
			 jump_time=0;
			 chassis_move.leg_set=CHASSIS_LEG_LEN_DEFAULT;
			 chassis_move.last_leg_set=CHASSIS_LEG_LEN_DEFAULT;
			 chassis_move.jump_flag=4;// 收腿完成。
		  }	 
			break;
			
		}
		
	}	
	/*跳跃处理*/

	/*腿部pid数据处理*/
	else
	{
		vmc.left_F0=mg+leg_kp*(chassis_move.leg_set-vmc.left_len) + leg_kd*vmc.left_len_dot;			
		vmc.right_F0=mg+leg_kp*(chassis_move.leg_set-vmc.right_len) + leg_kd*vmc.right_len_dot;
	}
	/*腿部pid数据处理*/

	
	if(vmc.left_len>CHASSIS_LEG_LEN_MIN_SAFE&&vmc.right_len>CHASSIS_LEG_LEN_MIN_SAFE&&chassis_move.jump_flag==4)
	{
	  chassis_move.jump_flag=0;
	}
	
	
	/*离地处理*/
	 if(chassis_move.recover_flag==0)		
	 {//倒地自起不需要检测是否离地	
		 //离地检测	
			if(((vmc.left_F0<0.1f||vmc.right_F0<0.1f)&&chassis_move.leg_flag==0&&chassis_move.jump_flag!=1&&chassis_move.jump_flag!=2)
					||chassis_move.jump_flag==3||chassis_move.jump_flag==4)
			{//离地了
				chassis_move.wheel_motor[0].wheel_T=0.0f;
				chassis_move.wheel_motor[1].wheel_T=0.0f;
				chassis_move.x=0.0f;
				chassis_move.x_set=chassis_move.x;
				chassis_move.turn_set=chassis_move.total_yaw;
			}
			else
			{		
				vmc.left_F0=vmc.left_F0+vmc.roll_F0;
				vmc.right_F0=vmc.right_F0-vmc.roll_F0;
			}
	 }
	 else if(chassis_move.recover_flag==1)
	 {		 
		  vmc.left_F0=0.0f;			
		  vmc.right_F0=0.0f;
	 }
	 
	/*离地处理*/

	 
	  		
	 // 关节电机力矩
		vmc.left_T1=-2.0f*vmc.left_l1*arm_sin_f32(LEFT_LEG_ANGLE(chassis_move.joint_motor[0].para.pos))*vmc.left_F0;
		vmc.right_T1=-2.0f*vmc.right_l1*arm_sin_f32(RIGHT_LEG_ANGLE(chassis_move.joint_motor[1].para.pos))*vmc.right_F0;
			
		if(chassis_move.jump_flag==1||chassis_move.jump_flag==2||chassis_move.jump_flag==3)
		{
			mySaturate(&vmc.left_T1,-3.0f,3.0f);
			mySaturate(&vmc.right_T1,-3.0f,3.0f);
		}	
		else
		{
			mySaturate(&vmc.left_T1,-1.2f,1.2f);
			mySaturate(&vmc.right_T1,-1.2f,1.2f);
		}	
	/*腿部处理*/

		
		if(chassis_move.start_flag==1)	
		{
			mit_ctrl3(&hfdcan1,0x03,  0.0f, 0.0f, 0.0f,  0.0f,vmc.left_T1);// 左关节电机。
			mit_ctrl3(&hfdcan2,0x01,  0.0f, 0.0f, 0.0f,  0.0f,vmc.right_T1);// 右关节电机。
			
//			mit_ctrl2(&hfdcan1, 0x04, 0, 0, 0, 0, 0.0f);
//			mit_ctrl2(&hfdcan2, 0x02, 0, 0, 0, 0, 0.0f);			
			mit_ctrl2(&hfdcan1,0x04, 0.0f, 0.0f,0.0f, 0.0f,chassis_move.wheel_motor[0].wheel_T);// 左轮电机。
			mit_ctrl2(&hfdcan2,0x02, 0.0f, 0.0f,0.0f, 0.0f,chassis_move.wheel_motor[1].wheel_T);// 右轮电机。
			
			osDelay(CHASSR_TIME);
		}
		else if(chassis_move.start_flag==0)	
		{
			chassis_move.turn_set=chassis_move.total_yaw;
			chassis_move.roll_set=0.0f;
			chassis_move.leg_set=CHASSIS_LEG_LEN_DEFAULT;// 默认腿长。
			chassis_move.last_leg_set=CHASSIS_LEG_LEN_DEFAULT;
			chassis_move.leg_flag=0;
			chassis_move.x=0.0f;
			chassis_move.x_set=chassis_move.x;
			
			mit_ctrl3(&hfdcan1,0x03, 0.0f, 0.0f,0.0f, 0.0f,0.0f);// 左关节电机停止。
			mit_ctrl3(&hfdcan2,0x01, 0.0f, 0.0f,0.0f, 0.0f,0.0f);// 右关节电机停止。
					
			mit_ctrl2(&hfdcan1,0x04, 0.0f, 0.0f,0.0f, 0.0f, 0.0f);// 左轮电机停止。
			mit_ctrl2(&hfdcan2,0x02, 0.0f, 0.0f,0.0f, 0.0f, 0.0f);// 右轮电机停止。
			osDelay(CHASSR_TIME);
		}
	}
}


void ChassisR_init(chassis_t *chassis)
{
	// 左侧电机。
	joint_motor_init(&chassis->joint_motor[0],0x03,MIT_MODE);// 左关节电机。
	wheel_motor_init(&chassis->wheel_motor[0],0x04,MIT_MODE);// 左轮电机。
	// 右侧电机。
	joint_motor_init(&chassis->joint_motor[1],0x01,MIT_MODE);// 右关节电机。
	wheel_motor_init(&chassis->wheel_motor[1],0x02,MIT_MODE);// 右轮电机。
	
	vmc.right_l1=LEG_LEN_FROM;// 右腿单根连杆长度, 单位 m。
	vmc.left_l1=LEG_LEN_FROM;// 左腿单根连杆长度, 单位 m。
	
	chassis_move.phi_set=-0.4f;
	chassis->leg_set=CHASSIS_LEG_LEN_DEFAULT;
	chassis->last_leg_set=CHASSIS_LEG_LEN_DEFAULT;

//	save_motor_zero(&hfdcan1,chassis->joint_motor[0].para.id,chassis->joint_motor[0].mode);
	    
//	save_motor_zero(&hfdcan2,chassis->joint_motor[1].para.id,chassis->joint_motor[1].mode);

	
	for(int j=0;j<10;j++)
	{// 左关节电机使能。
    enable_motor_mode(&hfdcan1,chassis->joint_motor[0].para.id,chassis->joint_motor[0].mode);// 左关节电机。
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{// 左轮电机使能。
    enable_motor_mode(&hfdcan1,chassis->wheel_motor[0].para.id,chassis->wheel_motor[0].mode);// 左轮电机。
	  osDelay(1);
	}

	for(int j=0;j<10;j++)
	{// 右关节电机使能。
    enable_motor_mode(&hfdcan2,chassis->joint_motor[1].para.id,chassis->joint_motor[1].mode);// 右关节电机。
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{// 右轮电机使能。
    enable_motor_mode(&hfdcan2,chassis->wheel_motor[1].para.id,chassis->wheel_motor[1].mode);// 右轮电机。
	  osDelay(1);
	}
}

int64_t time=0;
float averr[10]={0.0f};
void chassisR_feedback_update(chassis_t *chassis,INS_t *ins,vmc_leg_t *vmc_leg)
{
	chassis->myPithR=ins->Pitch;
	chassis->myPithGyroR=0.0f-ins->Gyro[1];
	
	chassis->total_yaw=ins->YawTotalAngle;
	chassis->v_act=((chassis->wheel_motor[1].para.vel-chassis->wheel_motor[0].para.vel)/2.0f)*0.03375f;// 轮半径为0.03375m, 由左右轮速计算车体速度。
	averr[0]=averr[1];
	averr[1]=averr[2];
	averr[2]=averr[3];
	averr[3]=averr[4];
	averr[4]=averr[5];
	averr[5]=averr[6];
	averr[6]=averr[7];
	averr[7]=averr[8];
	averr[8]=averr[9];
	averr[9]=chassis->v_act;
	
	chassis->v=0.1f*averr[0]+0.1f*averr[1]+0.1f*averr[2]+0.1f*averr[3]
						+0.1f*averr[4]+0.1f*averr[5]+0.1f*averr[6]+0.1f*averr[7]
						+0.1f*averr[8]+0.1f*averr[9];// 轮速均值滤波。
	chassis->x=chassis->x+chassis->v*0.001f;// 控制周期为1ms。
	


	vmc_leg->left_len =2.0f*vmc_leg->left_l1
											*arm_cos_f32(LEFT_LEG_ANGLE(chassis->joint_motor[0].para.pos));
	
	vmc_leg->left_len_dot =-2.0f*vmc_leg->left_l1*arm_sin_f32(LEFT_LEG_ANGLE(chassis->joint_motor[0].para.pos))
													*chassis->joint_motor[0].para.vel;
	
	
	vmc_leg->right_len =2.0f*vmc_leg->right_l1
											*arm_cos_f32(RIGHT_LEG_ANGLE(chassis->joint_motor[1].para.pos));
	
	vmc_leg->right_len_dot =-2.0f*vmc_leg->right_l1*arm_sin_f32(RIGHT_LEG_ANGLE(chassis->joint_motor[1].para.pos))
													*chassis->joint_motor[1].para.vel;
													
	if(INS.Roll>0)
	{
		chassis->myRoll=INS.Roll-3.1415926f;
	}
	else if(INS.Roll<=0)
	{
	  chassis->myRoll=INS.Roll+3.1415926f;
	}
	
	if(ins->Pitch<(3.1415926f/4.0f)&&ins->Pitch>(-3.1415926f/4.0f))
	{// pitch 回到正常范围, 退出倒地自起状态。
		chassis->recover_flag=0;
	}

}


void mySaturate(float *in,float min,float max)
{
  if(*in < min)
  {
    *in = min;
  }
  else if(*in > max)
  {
    *in = max;
  }
}





		
