/**
  ***************************************************************************************
  * @file    buffer.cpp
  * @author  lijihu
  * @version V2.0.10
  * @date    2025/05/10
  * @brief   实现缓冲器功能
			  *缓冲器说明
				光感：遮挡1，不遮挡0；
				耗材开关：有耗材0，无耗材1；
				按键：按下0，松开1；

				引脚：
				HALL1 --> PB2 (光感3)
				HALL2 --> PB3 (光感2)
				HALL3 --> PB4 (光感1)
				ENDSTOP_3 --> PB7(耗材开关)
				KEY1 --> PB13(后退)	
				KEY2 --> PB12(前进)
  *
  * @note    
  ***************************************************************************************
  * 版权声明 COPYRIGHT 2025 xxx@126.com
  ***************************************************************************************
**/


#include "buffer.h"
#define VERSION "2.0.10"

//GPIO输入
#define SIGNAL_COUNT_READ_DIR_IO()	(SIGNAL_COUNT_DIR_GPIO_Port -> IDR & SIGNAL_COUNT_DIR_Pin)
//TIM输入
#define SIGNAL_COUNT_READ_COUNT()		(SIGNAL_COUNT_Get_TIM -> CNT)
//TIM输出
#define SIGNAL_COUNT_UP()						(SIGNAL_COUNT_Get_TIM -> CR1 &= ~(TIM_CR1_DIR))
#define SIGNAL_COUNT_DOWN()					(SIGNAL_COUNT_Get_TIM -> CR1 |=  (TIM_CR1_DIR))




TMC2208Stepper driver(UART, UART, R_SENSE);
Buffer buffer={0};//存储个传感器状态
Motor_State motor_state=Stop;
static Motor_State last_motor_state=Stop;

bool is_front=false;//前进标志位
uint32_t front_time=0;//前进时间
const uint32_t DEFAULT_TIMEOUT = 60000;
uint32_t timeout=60000;//超时时间，单位：ms;
static const uint32_t FILAMENT_RUNOUT_DELAY_MS = 10000;
static const float DEFAULT_SPEED_MM_S = 30.0f;
static const float DEFAULT_ACCELERATION_MM_S2 = 250.0f;
static const float TPU_SPEED_SCALE = 0.5f;
static const uint16_t BUFFER_MAGIC_NUMBER = 0x55AD;
static const uint16_t BUFFER_LEGACY_ACCEL_MAGIC_NUMBER = 0x55AC;
static const uint16_t BUFFER_LEGACY_RPM_MAGIC_NUMBER = 0x55AA;
static const uint16_t BUFFER_LEGACY_MM_S_MAGIC_NUMBER = 0x55AB;
static const uint8_t MATERIAL_MODE_NON_TPU = 0;
static const uint8_t MATERIAL_MODE_TPU1 = 1;
static const uint8_t MATERIAL_MODE_TPU2 = 2;
static const uint8_t MATERIAL_MODE_COUNT = 3;
static const uint8_t DEFAULT_MATERIAL_MODE = MATERIAL_MODE_NON_TPU;
static const bool DEFAULT_FAST_MODE_ENABLED = false;
static const uint32_t DUAL_KEY_FAST_MODE_HOLD_MS = 2000;
static const uint8_t FAST_MODE_NOTICE_NONE = 0;
static const uint8_t FAST_MODE_NOTICE_ENABLED = 1;
static const uint8_t FAST_MODE_NOTICE_DISABLED = 2;
static const uint32_t FAST_MODE_NOTICE_ENABLED_MS = 2000;
static const uint32_t FAST_MODE_NOTICE_DISABLED_MS = 2500;
static const uint8_t FAST_MODE_STORE_MAGIC = 0xA5;
static const int EEPROM_ADDR_FAST_MODE = 64;
struct FastModeStore{
	uint8_t magic;
	uint8_t enabled;
};
static const uint32_t TPU1_FRONT_LOST_STOP_MS = 250;
static const uint32_t TPU2_FRONT_LOST_STOP_MS = 10;
static const uint32_t TPU2_FILAMENT_BLINK_MS = 60;
static const uint8_t TPU2_FILAMENT_FLASH_PAIRS = 2;
static const uint8_t TPU2_FILAMENT_FLASH_TOGGLES = TPU2_FILAMENT_FLASH_PAIRS*2U - 1;
static const float BMG_GEAR_RATIO = 3.0f;
static const float BMG_DRIVE_CIRCUMFERENCE_MM = 22.93f;
static const float BMG_MOTOR_STEPS_PER_MM = 200.0f*Move_Divide_NUM*BMG_GEAR_RATIO/BMG_DRIVE_CIRCUMFERENCE_MM;
static const uint16_t MOVE_RUN_MICROSTEPS = Move_Divide_NUM;
static const uint16_t MOVE_BOOST_MICROSTEPS = MOVE_RUN_MICROSTEPS;
static const float MOVE_BOOST_DISTANCE_MM = 100.0f;
static const float MOVE_BOOST_SPEED_MM_S = 100.0f;
static const float BOOST_CURRENT_SCALE = 1.2f;
static const uint16_t DEFAULT_NON_TPU_RUN_CURRENT_MA = 500;
static const uint16_t TPU_RUN_CURRENT_MA = 400;
// IHOLD=0对应1/32满量程；配合PWMCONF.freewheel=0时仍为正常保持电流。
static const uint8_t MIN_HOLD_CURRENT_SCALE = 0;
static const uint8_t TMC_FREEWHEEL_NORMAL = 0;
static const uint8_t TMC_POWERDOWN_DELAY = 20;
static const uint8_t TMC_HOLD_DELAY = 1;
static const uint32_t MOTOR_IDLE_DISABLE_MS = 30000;
static const uint32_t MAX_DRIVER_CURRENT_MA = 3000;
static const uint32_t TMC_STATUS_INTERVAL_MS = 1000;
static const uint8_t TMC_MAX_BAD_STATUS_COUNT = 3;
static const bool TMC2225_GCONF_SPREADCYCLE_INVERT_WRITE = true;
static const uint8_t HALL_EVENT_QUEUE_SIZE = 16;
bool is_error=false;//错误标志位，如果连续60s推送耗材没停过，则认为错误
static volatile bool timeout_error=false;
static bool pause_mode_active=false;
static uint32_t tpu_front_lost_time_ms=0;
String serial_buf;

static HardwareTimer timer(TIM6);//超时出错
static HardwareTimer step_timer(TIM3);//STEP pulse output
static volatile uint32_t step_pulse_count=0;
static bool step_boost_active=false;
static bool step_boost_decelerating=false;
static bool step_high_speed_mode=false;
static bool step_boost_current_active=false;
static bool step_driver_enabled=false;
static bool step_idle_timer_active=false;
static uint32_t step_idle_start_ms=0;
static Motor_State step_running_state=Stop;
static float step_current_speed_mm_s=0.0f;
static float step_target_speed_mm_s=0.0f;
static uint32_t step_last_update_ms=0;
static uint32_t step_last_pulse_hz=0;
static uint16_t step_active_microsteps=MOVE_RUN_MICROSTEPS;
static bool tmc_status_error=false;
static uint8_t tmc_bad_status_count=0;
static uint32_t tmc_last_status_check_ms=0;
static volatile uint8_t hall_event_queue[HALL_EVENT_QUEUE_SIZE]={0};
static volatile uint8_t hall_event_head=0;
static volatile uint8_t hall_event_tail=0;
static volatile bool hall_stop_immediate_pending=false;
static volatile uint8_t hall_immediate_position=0;
TIM_HandleTypeDef htim2;//硬件定时器接收脉冲

volatile bool key1_press_flag=false;
volatile bool key2_press_flag=false;
volatile bool key1_release_flag=false;
volatile bool key2_release_flag=false;
volatile uint32_t key1_press_times=0;
volatile uint32_t key2_press_times=0;
volatile uint32_t key1_release_times=0;
volatile uint32_t key2_release_times=0;
volatile uint8_t key1_press_cnt=0;
volatile uint8_t key2_press_cnt=0;
static volatile bool sensor_override_active=false;
static bool fast_mode_enabled=DEFAULT_FAST_MODE_ENABLED;
static uint8_t material_mode=DEFAULT_MATERIAL_MODE;
static bool dual_key_chord_active=false;
static bool dual_key_chord_triggered=false;
static uint32_t dual_key_chord_start_ms=0;
static uint8_t fast_mode_notice=FAST_MODE_NOTICE_NONE;
static uint32_t fast_mode_notice_start_ms=0;
static bool filament_led_active=false;

uint32_t inform_flag=false;
uint32_t inform_times=0;

const uint32_t DEFAULT_STEPS = 916;
uint32_t steps=916;//每毫米脉冲数;
BlockageDetect blockage_detect={0};//堵料检测结构体
bool connet_mdm_flag=false;
uint32_t blockage_inform_times=0;


const float DEFAULT_ENCODER_LENGTH = 1.73;
float encoder_length=1.73;//MDM段堵料模块每脉冲对应的线材移动量（mm/pulse）


const float DEFAULT_ALLOW_ERROR_SCALE = 2;
float allow_error_scale=2;//允许误差比例

uint32_t I_CURRENT = DEFAULT_NON_TPU_RUN_CURRENT_MA;	//非TPU模式运行电流
float acceleration=DEFAULT_ACCELERATION_MM_S2;//加速度(mm/s^2)

const int EEPROM_ADDR_TIMEOUT = 0;
const int EEPROM_ADDR_STEPS = 4;
const int EEPROM_ADDR_ENCODER_LENGTH = 8;
const int EEPROM_ADDR_ERROR_SCALE = 12;
const int EEPROM_ADDR_SPEED = 16;
const int EEPROM_ADDR_I_CURRENT = 20;
const int EEPROM_ADDR_ENDSTOP_OUT = 24;



//独立看门狗
#include "stm32f0xx_hal_iwdg.h"

IWDG_HandleTypeDef hiwdg;
static volatile uint32_t g_run_cnt=0;
bool DUANLIAO_OUT_STATE = 0; //断料输出状 0
Buffer_Parameter buffer_para;

void iwdg_init(void)
{
	// 1. 使能写访问
	IWDG->KR = 0x5555;     

	// 2. 设置分频
	IWDG->PR = IWDG_PRESCALER_256;  

	// 3. 设置重载值，约4s超时(LSI约32kHz, 256分频后约125Hz)
	IWDG->RLR = 125*4-1;

	// 4. 启动 IWDG
	IWDG->KR = 0xCCCC;     	
}



//函数声明
void key1_it_callback(void);
void key2_it_callback(void);
void Buffer_S1_IT_Callback(void);
void Buffer_S2_IT_Callback(void);
void Buffer_S3_IT_Callback(void);

void USB_Serial_Analys(void);
bool Check_Connet_MDM(void);
void REIN_TIM_SIGNAL_COUNT_Init(void);
void REIN_TIM_SIGNAL_COUNT_DeInit(void);
void Pulse_Receive_Init(void);
void Blockage_Detect(void);
void Main_Logic(void);
void Status_LED_Update(uint32_t nowTime);
void Filament_LED_Update(void);
float fastAtof(const char *s);
void Signal_Dir_Init(void);
bool IsNoMaterial(void);
bool IsTPUMode(void);
bool IsTPU1Mode(void);
bool IsTPU2Mode(void);
const char* MaterialModeName(void);
float BmgRpmToMmS(int32_t rpm);
float StepperMotorStepsPerMm(void);
uint16_t StepperExpectedMicrosteps(void);
void Stepper_SetMicrosteps(uint16_t microsteps,bool force=false);
float StepperModeSpeedMmS(void);
float StepperEffectiveSpeedMmS(void);
uint32_t StepperBoostPulseThreshold(void);
uint32_t StepperRunCurrentMa(void);
uint32_t StepperBoostCurrentMa(void);
uint32_t StepperPulseHz(void);
void Step_Timer_Callback(void);
void Stepper_ResetMoveTracking(void);
void Stepper_UpdateSpeed(Motor_State state);
void Stepper_ApplyAcceleration(void);
void Stepper_CheckBoost(Motor_State state,bool boost_allowed);
void Stepper_DisableBoost(Motor_State state);
bool TMC_SpreadCycleWriteValue(bool enable);
void TMC_WriteSpreadCycle(bool enable);
void Stepper_SetHighSpeedMode(void);
void Stepper_SetSilentMode(void);
void Stepper_SetBoostCurrent(void);
void Stepper_RestoreRunCurrent(void);
void Stepper_FinishBoostDeceleration(void);
void TMC_SetRunAndHoldCurrent(uint16_t run_current_ma);
void Stepper_EnableDriver(void);
void Stepper_IdleDisableTask(uint32_t nowTime);
void ApplyMaterialMode(uint32_t nowTime);
void Stepper_Run(Motor_State state);
void Stepper_Stop(void);
bool TMC_CrcOk(void);
uint16_t TMC_ExpectedCurrentMa(void);
void TMC_ApplyExpectedConfig(void);
bool TMC_CheckAndRepair(void);
void TMC_Monitor_Task(void);
void Hall_Sensor_Latch(uint8_t position);
uint8_t Hall_Sensor_Pop(void);
void Hall_Sensor_ClearQueue(void);
uint8_t Hall_Sensor_ConsumeImmediate(void);
bool Hall_Sensor_ImmediatePending(void);
bool Dual_Key_Update(uint32_t nowTime);
void ClearTimeoutAndPause(void);
bool FastMode_SaveSetting(bool enabled);
bool FastMode_LoadSetting(void);
// void Buffer_S3_IT_Callback(void);
// void Buffer_S2_IT_Callback(void);
// void Buffer_S1_IT_Callback(void);

float BmgRpmToMmS(int32_t rpm){
	return rpm*BMG_DRIVE_CIRCUMFERENCE_MM/BMG_GEAR_RATIO/60.0f;
}

float StepperMotorStepsPerMm(void){
	return 200.0f*step_active_microsteps*BMG_GEAR_RATIO/BMG_DRIVE_CIRCUMFERENCE_MM;
}

uint16_t StepperExpectedMicrosteps(void){
	return (step_boost_active||step_boost_decelerating)?MOVE_BOOST_MICROSTEPS:MOVE_RUN_MICROSTEPS;
}

void Stepper_SetMicrosteps(uint16_t microsteps,bool force){
	if(microsteps==0){
		return;
	}
	if(!force&&step_active_microsteps==microsteps){
		return;
	}
	driver.microsteps(microsteps);
	step_active_microsteps=microsteps;
}

bool IsNoMaterial(void){
	bool no_material=digitalRead(ENDSTOP_3);
	if(connet_mdm_flag){
		no_material = no_material && !digitalRead(MDM_DPIN);
	}
	return no_material;
}

bool ExternalSignalControlActive(void){
	return digitalRead(FRONT_SIGNAL_PIN)==LOW||digitalRead(BACK_SIGNAL_PIN)==LOW;
}

bool IsTPUMode(void){
	return material_mode != MATERIAL_MODE_NON_TPU;
}

bool IsTPU1Mode(void){
	return material_mode == MATERIAL_MODE_TPU1;
}

bool IsTPU2Mode(void){
	return material_mode == MATERIAL_MODE_TPU2;
}

const char* MaterialModeName(void){
	switch(material_mode){
		case MATERIAL_MODE_TPU1:
			return "TPU1";
		case MATERIAL_MODE_TPU2:
			return "TPU2";
		default:
			return "non-TPU";
	}
}

bool FastMode_SaveSetting(bool enabled){
	FastModeStore store={FAST_MODE_STORE_MAGIC,(uint8_t)(enabled?1:0)};
	EEPROM.put(EEPROM_ADDR_FAST_MODE,store);
	FastModeStore verify={0,0};
	EEPROM.get(EEPROM_ADDR_FAST_MODE,verify);
	return verify.magic==store.magic&&verify.enabled==store.enabled;
}

bool FastMode_LoadSetting(void){
	FastModeStore store={0,0};
	EEPROM.get(EEPROM_ADDR_FAST_MODE,store);
	if(store.magic!=FAST_MODE_STORE_MAGIC||store.enabled>1){
		store.magic=FAST_MODE_STORE_MAGIC;
		store.enabled=DEFAULT_FAST_MODE_ENABLED?1:0;
		EEPROM.put(EEPROM_ADDR_FAST_MODE,store);
	}
	return store.enabled!=0;
}

void buffer_parameter_init(Buffer_Parameter &buffer_para){
	EEPROM.get(0, buffer_para);
	if(buffer_para.magic_number==BUFFER_LEGACY_RPM_MAGIC_NUMBER){
		int32_t legacy_speed_rpm=260;
		EEPROM.get(EEPROM_ADDR_SPEED, legacy_speed_rpm);
		if(legacy_speed_rpm<=0){
			buffer_para.SPEED=DEFAULT_SPEED_MM_S;
		}
		else{
			buffer_para.SPEED=BmgRpmToMmS(legacy_speed_rpm);
		}
		buffer_para.acceleration=DEFAULT_ACCELERATION_MM_S2;
		buffer_para.magic_number=BUFFER_MAGIC_NUMBER;
		buffer_para.tpu_mode=DEFAULT_MATERIAL_MODE;
		EEPROM.put(0, buffer_para);
	}
	else if(buffer_para.magic_number==BUFFER_LEGACY_MM_S_MAGIC_NUMBER){
		buffer_para.acceleration=DEFAULT_ACCELERATION_MM_S2;
		buffer_para.magic_number=BUFFER_MAGIC_NUMBER;
		buffer_para.tpu_mode=DEFAULT_MATERIAL_MODE;
		EEPROM.put(0, buffer_para);
	}
	else if(buffer_para.magic_number==BUFFER_LEGACY_ACCEL_MAGIC_NUMBER){
		// 2.0.2及以前没有耗材模式字段，升级后默认使用非TPU模式。
		buffer_para.magic_number=BUFFER_MAGIC_NUMBER;
		buffer_para.tpu_mode=DEFAULT_MATERIAL_MODE;
		EEPROM.put(0, buffer_para);
	}
	else if(buffer_para.magic_number!=BUFFER_MAGIC_NUMBER){
		buffer_para=Buffer_Parameter{DEFAULT_TIMEOUT,DEFAULT_STEPS,DEFAULT_ENCODER_LENGTH,DEFAULT_ALLOW_ERROR_SCALE,DEFAULT_SPEED_MM_S,I_CURRENT,DUANLIAO_OUT_STATE,BUFFER_MAGIC_NUMBER,DEFAULT_ACCELERATION_MM_S2,DEFAULT_MATERIAL_MODE};
		EEPROM.put(0, buffer_para);
	}
	timeout=buffer_para.timeout;
	steps=buffer_para.steps;
	if(steps==0||steps>51200){
		steps=DEFAULT_STEPS;
		buffer_para.steps=steps;
		EEPROM.put(0, buffer_para);
	}
	encoder_length=buffer_para.encoder_length;
	allow_error_scale=buffer_para.allow_error_scale;
	SPEED=buffer_para.SPEED;
	if(SPEED<0){
		SPEED=DEFAULT_SPEED_MM_S;
		buffer_para.SPEED=SPEED;
		EEPROM.put(0, buffer_para);
	}
	I_CURRENT=buffer_para.I_CURRENT;
	if(I_CURRENT<100||I_CURRENT>MAX_DRIVER_CURRENT_MA){
		I_CURRENT=DEFAULT_NON_TPU_RUN_CURRENT_MA;
		buffer_para.I_CURRENT=I_CURRENT;
		EEPROM.put(0, buffer_para);
	}
	DUANLIAO_OUT_STATE=buffer_para.DUANLIAO_OUT_STATE;
	acceleration=buffer_para.acceleration;
	if(acceleration<=0){
		acceleration=DEFAULT_ACCELERATION_MM_S2;
		buffer_para.acceleration=acceleration;
		EEPROM.put(0, buffer_para);
	}
	if(buffer_para.tpu_mode >= MATERIAL_MODE_COUNT){
		buffer_para.tpu_mode = DEFAULT_MATERIAL_MODE;
	}
	material_mode=buffer_para.tpu_mode;
	fast_mode_enabled=FastMode_LoadSetting();
}

void buffer_init(){

	NVIC_SetPriority(TIM6_DAC_IRQn,0);//超时出错，独立看门狗
	// NVIC_SetPriority(TIM2_IRQn,1);//接收高频脉冲
	NVIC_SetPriority(EXTI4_15_IRQn,1);//按键1 按键2 dir 断堵料脉冲

	if(Check_Connet_MDM()){
		connet_mdm_flag=true;
		Serial.println("有连接");
	}
	else{
		connet_mdm_flag=false;
		Serial.println("无连接");
		
	}

  buffer_parameter_init(buffer_para);
  Pulse_Receive_Init();
  buffer_sensor_init();
  filament_led_active=!IsNoMaterial();
  buffer_motor_init();
  Signal_Dir_Init();
	Serial.print("material mode: ");
	Serial.println(MaterialModeName());
	Serial.println(fast_mode_enabled?"fast mode: enabled":"fast mode: disabled");
//   delay(1000);

  timer.pause();
  timer.setPrescaleFactor(4800);//4800分频  48000000/4800=10000
  timer.setOverflow(1000);//100ms
  timer.attachInterrupt(&timer_it_callback);
  timer.resume();

  iwdg_init();
}

void buffer_loop()
{
	while (1)
	{
		uint32_t nowTime=millis();
		Status_LED_Update(nowTime);
		// 1、读取各传感器的值
		read_sensor_state();
		if(connet_mdm_flag) Blockage_Detect();
		motor_control();
		Filament_LED_Update();
		Stepper_IdleDisableTask(millis());
		TMC_Monitor_Task();
		USB_Serial_Analys();

		// 堵料输出3s后关断
		if (blockage_detect.blockage_flag)
		{
			if (millis() - blockage_inform_times > 3000)
			{
				digitalWrite(DULIAO, HIGH);
				blockage_detect.blockage_flag = false;
			}
		}

		// PB14 汇总故障输出：超时、TMC 异常和堵料时输出低电平。
		// 手动暂停和断料不合并到该引脚，断料继续由 PB15 输出。
		bool fault_active=(is_error&&!pause_mode_active)||tmc_status_error||blockage_detect.blockage_flag;
		digitalWrite(FAULT_PIN,fault_active?LOW:HIGH);

		g_run_cnt++;
	}
}

void Status_LED_Update(uint32_t nowTime){
	static uint32_t lastToggleTime=0;
	static uint8_t led_state=0;
	static uint8_t last_mode=0xff;

	if(fast_mode_notice!=FAST_MODE_NOTICE_NONE){
		uint32_t elapsed=nowTime-fast_mode_notice_start_ms;
		uint32_t duration=fast_mode_notice==FAST_MODE_NOTICE_ENABLED?
			FAST_MODE_NOTICE_ENABLED_MS:FAST_MODE_NOTICE_DISABLED_MS;
		if(elapsed<duration){
			if(fast_mode_notice==FAST_MODE_NOTICE_ENABLED){
				// 开启快速模式：五次明显闪烁（200ms亮，200ms灭）。
				digitalWrite(ERR_LED,((elapsed/200)%2)==0?HIGH:LOW);
			}
			else{
				// 关闭快速模式：长亮2s，再熄灭500ms。
				digitalWrite(ERR_LED,elapsed<2000?HIGH:LOW);
			}
			return;
		}
		fast_mode_notice=FAST_MODE_NOTICE_NONE;
		last_mode=0xff;
		led_state=0;
		lastToggleTime=nowTime;
		digitalWrite(ERR_LED,LOW);
	}

	uint8_t mode=3;
	if(tmc_status_error) mode=0;
	else if(blockage_detect.blockage_flag) mode=1;
	else if(timeout_error) mode=5;
	else if(pause_mode_active) mode=4;
	else if(connet_mdm_flag) mode=2;

	if(mode!=last_mode){
		last_mode=mode;
		led_state=0;
		lastToggleTime=0;
		digitalWrite(ERR_LED,LOW);
	}

	if(mode==0){
		// TMC异常：三连快闪后停顿
		if(led_state==0){
			digitalWrite(ERR_LED,HIGH);
			lastToggleTime=nowTime;
			led_state=1;
		}
		else if(led_state==1&&nowTime-lastToggleTime>=80){
			digitalWrite(ERR_LED,LOW);
			lastToggleTime=nowTime;
			led_state=2;
		}
		else if(led_state==2&&nowTime-lastToggleTime>=80){
			digitalWrite(ERR_LED,HIGH);
			lastToggleTime=nowTime;
			led_state=3;
		}
		else if(led_state==3&&nowTime-lastToggleTime>=80){
			digitalWrite(ERR_LED,LOW);
			lastToggleTime=nowTime;
			led_state=4;
		}
		else if(led_state==4&&nowTime-lastToggleTime>=80){
			digitalWrite(ERR_LED,HIGH);
			lastToggleTime=nowTime;
			led_state=5;
		}
		else if(led_state==5&&nowTime-lastToggleTime>=80){
			digitalWrite(ERR_LED,LOW);
			lastToggleTime=nowTime;
			led_state=6;
		}
		else if(led_state==6&&nowTime-lastToggleTime>=700){
			led_state=0;
		}
	}
	else if(mode==1){
		if(nowTime-lastToggleTime>=50){
			lastToggleTime=nowTime;
			digitalToggle(ERR_LED);
		}
	}
	else if(mode==2){
		if(led_state==0){
			digitalWrite(ERR_LED,HIGH);
			led_state=1;
			lastToggleTime=nowTime;
		}
		else if(led_state==1&&nowTime-lastToggleTime>=100){
			digitalWrite(ERR_LED,LOW);
			led_state=2;
			lastToggleTime=nowTime;
		}
		else if(led_state==2&&nowTime-lastToggleTime>=100){
			digitalWrite(ERR_LED,HIGH);
			led_state=3;
			lastToggleTime=nowTime;
		}
		else if(led_state==3&&nowTime-lastToggleTime>=100){
			digitalWrite(ERR_LED,LOW);
			led_state=4;
			lastToggleTime=nowTime;
		}
		else if(led_state==4&&nowTime-lastToggleTime>=600){
			led_state=0;
		}
	}
	else if(mode==4){
		// 手动暂停：状态灯常亮。
		digitalWrite(ERR_LED,HIGH);
	}
	else if(mode==5){
		// 前进超时：每25ms翻转一次，超快闪烁。
		if(nowTime-lastToggleTime>=25){
			lastToggleTime=nowTime;
			digitalToggle(ERR_LED);
		}
	}
	else if(nowTime-lastToggleTime>=500){
		lastToggleTime=nowTime;
		digitalToggle(ERR_LED);
	}
}

void Filament_LED_Update(void){
	if(!IsTPUMode()){
		digitalWrite(START_LED,filament_led_active?HIGH:LOW);
		return;
	}

	bool err_high=digitalRead(ERR_LED)==HIGH;
	if(IsTPU1Mode()){
		// TPU1闪一次：有料时与状态灯错峰，无料时与状态灯同时亮起。
		bool start_led_high=filament_led_active?!err_high:err_high;
		digitalWrite(START_LED,start_led_high?HIGH:LOW);
		return;
	}

	static uint32_t tpu2_blink_start_ms=0;
	static uint8_t tpu2_blink_toggle_count=0;
	static bool tpu2_prev_active_phase_high=true;
	static uint8_t last_led_mode=0xff;
	if(last_led_mode!=material_mode){
		last_led_mode=material_mode;
		tpu2_blink_start_ms=millis();
		tpu2_blink_toggle_count=0;
		tpu2_prev_active_phase_high=true;
	}

	// TPU2每个周期闪两次：有料时在状态灯熄灭阶段，无料时在状态灯点亮阶段。
	bool active_phase_high=filament_led_active?!err_high:err_high;
	if(!active_phase_high){
		digitalWrite(START_LED,LOW);
		tpu2_prev_active_phase_high=true;
		tpu2_blink_toggle_count=0;
	}
	else{
		if(tpu2_prev_active_phase_high){
			tpu2_prev_active_phase_high=false;
			digitalWrite(START_LED,HIGH);
			tpu2_blink_start_ms=millis();
			tpu2_blink_toggle_count=0;
			return;
		}
		if(tpu2_blink_toggle_count<TPU2_FILAMENT_FLASH_TOGGLES){
			if(millis()-tpu2_blink_start_ms>=TPU2_FILAMENT_BLINK_MS){
				tpu2_blink_start_ms=millis();
				digitalToggle(START_LED);
				tpu2_blink_toggle_count++;
			}
		}
		else{
			digitalWrite(START_LED,LOW);
		}
	}
}

void buffer_sensor_init(){
  //传感器初始化
  pinMode(HALL1,INPUT);
  pinMode(HALL2,INPUT);
  pinMode(HALL3,INPUT);
  pinMode(ENDSTOP_3,INPUT);

  attachInterrupt(HALL1,&Buffer_S3_IT_Callback,CHANGE);
  attachInterrupt(HALL2,&Buffer_S2_IT_Callback,CHANGE);
  attachInterrupt(HALL3,&Buffer_S1_IT_Callback,CHANGE);

  pinMode(KEY1,INPUT);
  pinMode(KEY2,INPUT);

  attachInterrupt(KEY1,&key1_it_callback,CHANGE);
  attachInterrupt(KEY2,&key2_it_callback,CHANGE);

  //耗材指示灯初始化
  pinMode(DUANLIAO,OUTPUT);
  pinMode(ERR_LED,OUTPUT);
  pinMode(START_LED,OUTPUT);
  pinMode(DULIAO,OUTPUT);
  digitalWrite(FAULT_PIN,HIGH);
  pinMode(FAULT_PIN,OUTPUT);

  //扩展引脚初始化
  pinMode(EXTENSION_PIN1,OUTPUT);
  pinMode(EXTENSION_PIN2,OUTPUT);

  digitalWrite(EXTENSION_PIN1,LOW);
  digitalWrite(EXTENSION_PIN2,HIGH);
  digitalWrite(DULIAO,HIGH);
  digitalWrite(DUANLIAO,HIGH);

  //配置为上拉输入，信号控制缓冲器，检测到对应引脚低电平，执行进料或退料动作
  pinMode(FRONT_SIGNAL_PIN,INPUT_PULLUP);
  pinMode(BACK_SIGNAL_PIN,INPUT_PULLUP);

}

float StepperModeSpeedMmS(void){
	if(SPEED<=0){
		return 0.0f;
	}
	return IsTPUMode()?SPEED*TPU_SPEED_SCALE:SPEED;
}

float StepperEffectiveSpeedMmS(void){
	float mode_speed=StepperModeSpeedMmS();
	if(mode_speed<=0){
		return 0.0f;
	}
	if(!IsTPUMode()&&step_boost_active&&mode_speed<MOVE_BOOST_SPEED_MM_S){
		return MOVE_BOOST_SPEED_MM_S;
	}
	return mode_speed;
}

uint32_t StepperBoostPulseThreshold(void){
	return (uint32_t)(MOVE_BOOST_DISTANCE_MM*BMG_MOTOR_STEPS_PER_MM+0.5f);
}

uint32_t StepperRunCurrentMa(void){
	return IsTPUMode()?TPU_RUN_CURRENT_MA:I_CURRENT;
}

uint32_t StepperBoostCurrentMa(void){
	// 快速补偿仅属于非TPU模式，因此始终以非TPU运行电流为基准。
	uint32_t boost_current=(uint32_t)(I_CURRENT*BOOST_CURRENT_SCALE+0.5f);
	if(boost_current<I_CURRENT){
		boost_current=I_CURRENT;
	}
	if(boost_current>MAX_DRIVER_CURRENT_MA){
		boost_current=MAX_DRIVER_CURRENT_MA;
	}
	return boost_current;
}

uint32_t StepperPulseHz(void){
	if(step_current_speed_mm_s<=0){
		return 0;
	}
	return (uint32_t)(step_current_speed_mm_s*StepperMotorStepsPerMm()+0.5f);
}

void Step_Timer_Callback(void){
	GPIOC->BSRR = GPIO_PIN_13;
	__NOP(); __NOP(); __NOP(); __NOP();
	__NOP(); __NOP(); __NOP(); __NOP();
	GPIOC->BSRR = (uint32_t)GPIO_PIN_13 << 16U;
	step_pulse_count++;
}

bool TMC_SpreadCycleWriteValue(bool enable){
	return TMC2225_GCONF_SPREADCYCLE_INVERT_WRITE?!enable:enable;
}

void TMC_WriteSpreadCycle(bool enable){
	bool write_value=TMC_SpreadCycleWriteValue(enable);
	driver.en_spreadCycle(write_value);
}

void Stepper_SetHighSpeedMode(void){
	if(!step_high_speed_mode){
		TMC_WriteSpreadCycle(true);
		step_high_speed_mode=true;
	}
}

void Stepper_SetSilentMode(void){
	if(step_high_speed_mode){
		TMC_WriteSpreadCycle(false);
		step_high_speed_mode=false;
	}
}

void Stepper_SetBoostCurrent(void){
	if(!step_boost_current_active){
		TMC_SetRunAndHoldCurrent(StepperBoostCurrentMa());
		step_boost_current_active=true;
	}
}

void TMC_SetRunAndHoldCurrent(uint16_t run_current_ma){
	// rms_current负责设置IRUN并选择vsense；IHOLD=0对应1/32满量程，
	// 在freewheel=0时是最小的非零保持电流。
	driver.rms_current(run_current_ma,1.0f);
	driver.ihold(MIN_HOLD_CURRENT_SCALE);
}

void Stepper_EnableDriver(void){
	if(!step_driver_enabled){
		WRITE_EN_PIN(0);
		step_driver_enabled=true;
	}
	step_idle_timer_active=false;
}

void Stepper_IdleDisableTask(uint32_t nowTime){
	if(!IsTPUMode()||step_running_state!=Stop||!step_driver_enabled||!step_idle_timer_active){
		return;
	}
	if(nowTime-step_idle_start_ms>=MOTOR_IDLE_DISABLE_MS){
		WRITE_EN_PIN(1);
		step_driver_enabled=false;
		step_idle_timer_active=false;
	}
}

void Stepper_RestoreRunCurrent(void){
	if(step_boost_current_active){
		TMC_SetRunAndHoldCurrent(StepperRunCurrentMa());
		step_boost_current_active=false;
	}
}

void Stepper_FinishBoostDeceleration(void){
	if(!step_boost_decelerating){
		return;
	}
	step_boost_decelerating=false;
	Stepper_SetMicrosteps(MOVE_RUN_MICROSTEPS);
	Stepper_RestoreRunCurrent();
	Stepper_SetSilentMode();
}

void Stepper_Stop(void){
	bool was_running=step_running_state!=Stop;
	step_timer.pause();
	digitalWrite(STEP_PIN,LOW);
	step_running_state=Stop;
	step_current_speed_mm_s=0.0f;
	step_target_speed_mm_s=0.0f;
	step_last_update_ms=0;
	step_last_pulse_hz=0;
	Stepper_ResetMoveTracking();
	Stepper_SetMicrosteps(MOVE_RUN_MICROSTEPS);
	Stepper_RestoreRunCurrent();
	Stepper_SetSilentMode();
	if(!IsTPUMode()){
		// 非TPU模式不需要静止保持力，停止后立即失能。
		WRITE_EN_PIN(1);
		step_driver_enabled=false;
		step_idle_timer_active=false;
		return;
	}
	if(was_running||(step_driver_enabled&&!step_idle_timer_active)){
		step_idle_start_ms=millis();
		step_idle_timer_active=true;
	}
}

void ApplyMaterialMode(uint32_t nowTime){
	bool was_running=step_running_state!=Stop;
	if(IsTPUMode()){
		// TPU模式禁止高速补偿；若已在高速，按加速度平滑退出。
		Stepper_DisableBoost(step_running_state);
		if(step_running_state==Stop){
			Stepper_EnableDriver();
			step_idle_start_ms=nowTime;
			step_idle_timer_active=true;
		}
	}
	else{
		// 非TPU模式停止时不保留线圈电流。
		if(step_running_state==Stop){
			WRITE_EN_PIN(1);
			step_driver_enabled=false;
			step_idle_timer_active=false;
		}
	}
	if(!step_boost_decelerating){
		// 立即应用新模式的运行电流；高速减速期间则在减速完成后恢复。
		TMC_SetRunAndHoldCurrent(StepperRunCurrentMa());
	}
	if(was_running){
		// 模式决定实际速度，切换期间按acceleration平滑过渡。
		Stepper_UpdateSpeed(step_running_state);
	}
}

void Stepper_ResetMoveTracking(void){
	step_pulse_count=0;
	step_boost_active=false;
	step_boost_decelerating=false;
}

void Stepper_SetTimerFrequency(void){
	uint32_t pulse_hz=StepperPulseHz();
	if(pulse_hz==0){
		step_timer.pause();
		step_last_pulse_hz=0;
		digitalWrite(STEP_PIN,LOW);
		return;
	}
	if(pulse_hz!=step_last_pulse_hz){
		step_timer.setOverflow(pulse_hz,HERTZ_FORMAT);
		step_last_pulse_hz=pulse_hz;
	}
}

void Stepper_UpdateSpeed(Motor_State state){
	step_target_speed_mm_s=StepperEffectiveSpeedMmS();
	if(state==Stop||step_target_speed_mm_s<=0){
		Stepper_Stop();
		return;
	}

	step_timer.pause();
	digitalWrite(STEP_PIN,LOW);
	digitalWrite(DIR_PIN,state==Forward?FORWARD:BACK);
	step_running_state=state;
	if(step_current_speed_mm_s<=0){
		step_current_speed_mm_s=step_target_speed_mm_s<1.0f?step_target_speed_mm_s:1.0f;
	}
	step_last_update_ms=millis();
	Stepper_SetTimerFrequency();
	Stepper_EnableDriver();
	step_timer.resume();
}

void Stepper_ApplyAcceleration(void){
	if(step_running_state==Stop||step_target_speed_mm_s<=0){
		return;
	}
	uint32_t now=millis();
	if(step_last_update_ms==0){
		step_last_update_ms=now;
		return;
	}
	uint32_t elapsed=now-step_last_update_ms;
	if(elapsed==0){
		return;
	}

	step_last_update_ms=now;
	float delta=acceleration*elapsed/1000.0f;
	if(delta<=0){
		return;
	}

	if(step_current_speed_mm_s<step_target_speed_mm_s){
		step_current_speed_mm_s+=delta;
		if(step_current_speed_mm_s>step_target_speed_mm_s){
			step_current_speed_mm_s=step_target_speed_mm_s;
		}
	}
	else if(step_current_speed_mm_s>step_target_speed_mm_s){
		step_current_speed_mm_s-=delta;
		if(step_current_speed_mm_s<step_target_speed_mm_s){
			step_current_speed_mm_s=step_target_speed_mm_s;
		}
	}

	Stepper_SetTimerFrequency();
	if(step_boost_decelerating&&step_current_speed_mm_s<=step_target_speed_mm_s){
		// 速度已经回到普通速度后，再恢复普通电流和静音斩波模式，
		// 避免高速减速过程中切换驱动模式产生明显噪声。
		Stepper_FinishBoostDeceleration();
	}
}

void Stepper_DisableBoost(Motor_State state){
	if(!step_boost_active){
		return;
	}
	step_boost_active=false;
	if(state!=Stop&&step_running_state!=Stop){
		// 保留高速电流和斩波模式，只把目标恢复为普通速度；后续由
		// Stepper_ApplyAcceleration() 按 acceleration 平滑减速，并在
		// 降到普通速度后再恢复普通电流和静音模式。
		step_boost_decelerating=true;
		step_target_speed_mm_s=StepperEffectiveSpeedMmS();
		step_last_update_ms=millis();
		return;
	}
	step_boost_decelerating=false;
	Stepper_SetMicrosteps(MOVE_RUN_MICROSTEPS);
	Stepper_RestoreRunCurrent();
	Stepper_SetSilentMode();
}

void Stepper_CheckBoost(Motor_State state,bool boost_allowed){
	if(state==Stop){
		return;
	}
	if(!fast_mode_enabled||IsTPUMode()){
		boost_allowed=false;
	}
	if(!boost_allowed){
		Stepper_DisableBoost(state);
		return;
	}
	if(step_boost_active){
		return;
	}
	if(step_pulse_count>=StepperBoostPulseThreshold()){
		step_timer.pause();
		step_boost_decelerating=false;
		Stepper_SetBoostCurrent();
		Stepper_SetHighSpeedMode();
		step_boost_active=true;
		Stepper_SetMicrosteps(MOVE_BOOST_MICROSTEPS);
		Stepper_UpdateSpeed(state);
	}
}

bool Dual_Key_Update(uint32_t nowTime){
	bool key1_down=key1_press_flag||digitalRead(KEY1)==LOW;
	bool key2_down=key2_press_flag||digitalRead(KEY2)==LOW;
	bool both_down=key1_down&&key2_down;

	if(!dual_key_chord_active){
		if(!both_down){
			return false;
		}
		dual_key_chord_active=true;
		dual_key_chord_triggered=false;
		dual_key_chord_start_ms=nowTime;
	}

	if(both_down&&!dual_key_chord_triggered&&nowTime-dual_key_chord_start_ms>=DUAL_KEY_FAST_MODE_HOLD_MS){
		ClearTimeoutAndPause();
		dual_key_chord_triggered=true;
		bool new_fast_mode=!fast_mode_enabled;
		if(FastMode_SaveSetting(new_fast_mode)){
			fast_mode_enabled=new_fast_mode;
			fast_mode_notice=fast_mode_enabled?FAST_MODE_NOTICE_ENABLED:FAST_MODE_NOTICE_DISABLED;
			fast_mode_notice_start_ms=nowTime;
			Serial.println(fast_mode_enabled?"fast mode: enabled":"fast mode: disabled");
			if(!fast_mode_enabled){
				Stepper_DisableBoost(step_running_state);
			}
		}
		else{
			Serial.println("fast mode: save failed");
		}

		// 双键动作不能继续参与单击、双击或单键长按判定。
		noInterrupts();
		key1_release_flag=false;
		key2_release_flag=false;
		key1_press_cnt=0;
		key2_press_cnt=0;
		interrupts();
	}

	// 双键动作开始后，必须全部松开才能重新接受其它按键动作。
	if(!key1_down&&!key2_down){
		if(!dual_key_chord_triggered){
			// 双键短按仍用于切换耗材模式；切换延迟到全部松开，
			// 这样可以和双键长按快速模式切换区分开。
			ClearTimeoutAndPause();
			material_mode=(material_mode+1)%MATERIAL_MODE_COUNT;
			buffer_para.tpu_mode=material_mode;
			EEPROM.put(0,buffer_para);
			ApplyMaterialMode(nowTime);
			Filament_LED_Update();
			Serial.print("material mode: ");
			Serial.println(MaterialModeName());
			Serial.println(fast_mode_enabled?"fast mode: enabled":"fast mode: disabled");
		}
		dual_key_chord_active=false;
		dual_key_chord_triggered=false;
		noInterrupts();
		key1_release_flag=false;
		key2_release_flag=false;
		key1_press_cnt=0;
		key2_press_cnt=0;
		interrupts();
		return false;
	}

	return true;
}

void ClearTimeoutAndPause(void){
	noInterrupts();
	timeout_error=false;
	is_error=false;
	is_front=false;
	front_time=0;
	interrupts();
	pause_mode_active=false;
}

void Stepper_Run(Motor_State state){
	Stepper_RestoreRunCurrent();
	TMC_SetRunAndHoldCurrent(StepperRunCurrentMa());
	Stepper_SetSilentMode();
	Stepper_ResetMoveTracking();
	Stepper_SetMicrosteps(MOVE_RUN_MICROSTEPS);
	step_current_speed_mm_s=0.0f;
	step_target_speed_mm_s=0.0f;
	step_last_update_ms=0;
	step_last_pulse_hz=0;
	Stepper_UpdateSpeed(state);
}

bool TMC_CrcOk(void){
	if(driver.CRCerror){
		driver.CRCerror=false;
		return false;
	}
	return true;
}

uint16_t TMC_ExpectedCurrentMa(void){
	return step_boost_current_active?StepperBoostCurrentMa():StepperRunCurrentMa();
}

void TMC_ApplyExpectedConfig(void){
	driver.I_scale_analog(false);
	driver.pdn_disable(true);
	driver.mstep_reg_select(true);
	driver.toff(5);
	driver.intpol(true);
	TMC_SetRunAndHoldCurrent(TMC_ExpectedCurrentMa());
	driver.TPOWERDOWN(TMC_POWERDOWN_DELAY);
	driver.iholddelay(TMC_HOLD_DELAY);
	Stepper_SetMicrosteps(StepperExpectedMicrosteps(),true);
	TMC_WriteSpreadCycle(step_high_speed_mode);
	driver.freewheel(TMC_FREEWHEEL_NORMAL);
	driver.pwm_autoscale(true);
}

bool TMC_CheckAndRepair(void){
	bool comm_ok=true;
	bool config_ok=true;
	bool fault_ok=true;
	bool i_scale_analog=false;
	bool pdn_disable=false;
	bool mstep_reg_select=false;
	bool spread_cycle=false;
	uint8_t toff=0;
	bool intpol=false;
	bool pwm_autoscale=false;
	uint8_t freewheel=0;
	uint16_t microsteps=0;
	uint16_t rms_current=0;
	uint8_t version=0;
	uint8_t gstat=0;
	uint32_t drv_status=0;

	driver.CRCerror=false;

	// 通信失败时立即停止本轮读取，避免连续重试多个寄存器阻塞状态灯时序。
	i_scale_analog=driver.I_scale_analog();
	comm_ok &= TMC_CrcOk();
	if(comm_ok){ pdn_disable=driver.pdn_disable(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ mstep_reg_select=driver.mstep_reg_select(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ spread_cycle=driver.en_spreadCycle(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ toff=driver.toff(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ intpol=driver.intpol(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ pwm_autoscale=driver.pwm_autoscale(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ freewheel=driver.freewheel(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ microsteps=driver.microsteps(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ rms_current=driver.rms_current(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ version=driver.version(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ gstat=driver.GSTAT(); comm_ok &= TMC_CrcOk(); }
	if(comm_ok){ drv_status=driver.DRV_STATUS(); comm_ok &= TMC_CrcOk(); }

	if(comm_ok){
		config_ok &= !i_scale_analog;
		config_ok &= pdn_disable;
		config_ok &= mstep_reg_select;
		config_ok &= (spread_cycle==step_high_speed_mode);
		config_ok &= (toff==5);
		config_ok &= intpol;
		config_ok &= pwm_autoscale;
		config_ok &= (freewheel==TMC_FREEWHEEL_NORMAL);
		config_ok &= (microsteps==StepperExpectedMicrosteps());
		config_ok &= (version!=0&&version!=0xff);
		config_ok &= (abs((int32_t)rms_current-(int32_t)TMC_ExpectedCurrentMa())<=120);

		if(gstat&0x07){
			driver.GSTAT(0x07);
			if(gstat&0x06){
				fault_ok=false;
			}
			if(gstat&0x01){
				config_ok=false;
			}
		}

		if(drv_status&0x3f){
			fault_ok=false;
		}
	}

	if(comm_ok&&!config_ok){
		TMC_ApplyExpectedConfig();
	}

	bool ok=comm_ok&&config_ok&&fault_ok;
	if(ok){
		tmc_bad_status_count=0;
		tmc_status_error=false;
	}
	else{
		if(tmc_bad_status_count<255){
			tmc_bad_status_count++;
		}
		if(tmc_bad_status_count>=TMC_MAX_BAD_STATUS_COUNT){
			tmc_status_error=true;
		}
	}
	return ok;
}

void TMC_Monitor_Task(void){
	uint32_t now=millis();
	if(step_running_state!=Stop){
		return;
	}
	if(now-tmc_last_status_check_ms<TMC_STATUS_INTERVAL_MS){
		return;
	}
	tmc_last_status_check_ms=now;
	TMC_CheckAndRepair();
}

void buffer_motor_init(){

  //电机驱动引脚初始化
  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);      // Enable driver in hardware
  step_driver_enabled=true;
  step_idle_timer_active=false;
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, FORWARD);

  step_timer.pause();
  step_timer.setOverflow(1000,HERTZ_FORMAT);
  step_timer.attachInterrupt(&Step_Timer_Callback);

  //电机驱动初始化
  driver.beginSerial(9600);
  driver.begin();                  // Init TMC2225/TMC2208 UART registers
  driver.I_scale_analog(false);
  driver.pdn_disable(true);        // Use UART instead of PDN
  driver.mstep_reg_select(true);   // Use UART microstep setting
  driver.toff(5);                  // Enables driver in software
  driver.intpol(true);
  TMC_SetRunAndHoldCurrent(StepperRunCurrentMa());
  driver.TPOWERDOWN(TMC_POWERDOWN_DELAY);
  driver.iholddelay(TMC_HOLD_DELAY);
  Stepper_SetMicrosteps(MOVE_RUN_MICROSTEPS,true);
  TMC_WriteSpreadCycle(false);
  driver.freewheel(TMC_FREEWHEEL_NORMAL);
  step_high_speed_mode=false;
  step_boost_current_active=false;
  driver.pwm_autoscale(true);
  Stepper_Stop();
 
}

/**
  * @brief  读取各传感器状态
  * @param  NULL
  * @retval NULL
**/
void read_sensor_state(void)
{
	bool pos1=false;
	bool pos2=false;
	bool pos3=false;
	bool raw_pos1=digitalRead(HALL3);
	bool raw_pos2=digitalRead(HALL2);
	bool raw_pos3=digitalRead(HALL1);

	if(raw_pos2){
		Hall_Sensor_ClearQueue();
		pos2=true;
	}
	else{
		uint8_t hall_event=Hall_Sensor_Pop();
		if(hall_event==2) pos2=true;
		else if(hall_event==1) pos1=true;
		else if(hall_event==3) pos3=true;
		else{
			pos1=raw_pos1;
			pos2=raw_pos2;
			pos3=raw_pos3;
		}
	}

	buffer.buffer1_pos1_sensor_state=pos1;
	buffer.buffer1_pos2_sensor_state=pos2;	
	buffer.buffer1_pos3_sensor_state=pos3;		
	buffer.buffer1_material_swtich_state=digitalRead(ENDSTOP_3);	
	buffer.key1=digitalRead(KEY1);
	buffer.key2=digitalRead(KEY2);
}

/**
  * @brief  电机控制
  * @param  NULL
  * @retval NULL
**/
void motor_control(void)
{
	static uint32_t cur_times=0;
	static bool filament_has_been_present=false;
	static bool filament_runout_delay_flag=false;
	static uint32_t filament_runout_delay_times=0;
	static bool last_no_material=true;
	cur_times=millis();
	bool dual_key_gesture_active=Dual_Key_Update(cur_times);

	uint8_t immediate_position=Hall_Sensor_ConsumeImmediate();
	bool stop_position_pending=immediate_position==2||buffer.buffer1_pos2_sensor_state;
	if(!stop_position_pending){
		Stepper_ApplyAcceleration();
	}

	//通知信号关闭
	if(inform_flag&&cur_times-inform_times>=3000){
		inform_flag=false;
		digitalWrite(EXTENSION_PIN2,HIGH);
		digitalWrite(EXTENSION_PIN1,LOW);
	}
	
	//按键控制电机
	//按键1短按后松开
	if(!dual_key_gesture_active&&key1_release_flag&&millis()-key1_release_times>500){

		key1_release_flag=false;
		//短按1次后松开
		if(key1_press_cnt==1){
			digitalWrite(EXTENSION_PIN2,LOW);
			inform_times=millis();
			inform_flag=true;
			ClearTimeoutAndPause();
		}
		else if(key1_press_cnt>=2){//短按2次或两次以上后松开
			ClearTimeoutAndPause();
			pause_mode_active=true;
			is_error=true;
		}

		key1_press_cnt=0;
	}

 	//按键2短按后松开
	if(!dual_key_gesture_active&&key2_release_flag&&cur_times-key2_release_times>500){

		key2_release_flag=false;
		//短按1次后松开
		if(key2_press_cnt==1){
			digitalWrite(EXTENSION_PIN1,HIGH);
			inform_times=millis();
			inform_flag=true;
			ClearTimeoutAndPause();
		}
		else if(key2_press_cnt>=2){//短按2次或两次以上后松开
			ClearTimeoutAndPause();
			pause_mode_active=true;
			is_error=true;
		}
		
		key2_press_cnt=0;

	}	

	// 单键长按和外部信号控制期间优先于光感。
	// External forward/back signals use the same sensor override while asserted.
	bool key1_long_request=!dual_key_gesture_active&&key1_press_flag&&!key2_press_flag&&cur_times-key1_press_times>=500;
	bool key2_long_request=!dual_key_gesture_active&&key2_press_flag&&!key1_press_flag&&cur_times-key2_press_times>=500;
	bool back_signal_active=digitalRead(BACK_SIGNAL_PIN)==LOW;
	bool front_signal_active=digitalRead(FRONT_SIGNAL_PIN)==LOW;
	// External signal control must bypass the HALL2 stop while the signal is asserted.
	if(key1_long_request||back_signal_active)
	{
		ClearTimeoutAndPause();
		sensor_override_active=true;
		Stepper_Stop();
		Stepper_Run(Back);
		while((key1_press_flag&&!key2_press_flag)||digitalRead(BACK_SIGNAL_PIN)==LOW){
			bool key_held=key1_press_flag&&!key2_press_flag;
			bool signal_held=digitalRead(BACK_SIGNAL_PIN)==LOW;
			sensor_override_active=key_held||signal_held;
			read_sensor_state();
			if(!key_held&&!signal_held&&(buffer.buffer1_pos2_sensor_state||Hall_Sensor_ImmediatePending())){
				break;
			}
			Stepper_CheckBoost(Back,!IsNoMaterial());
			Stepper_ApplyAcceleration();
			TMC_Monitor_Task();
			delay(1);
			g_run_cnt++;
			// Serial.println("key1_press_flag is true ");
		}//等待松手
					

		sensor_override_active=false;
		Stepper_Stop();
		motor_state=Stop;

		is_front=false;
		front_time=0;
		if(key1_press_flag&&key2_press_flag){
			return;
		}
		ClearTimeoutAndPause();

	}
	else if(key2_long_request||front_signal_active)
	{
		ClearTimeoutAndPause();
		sensor_override_active=true;
		Stepper_Stop();
		Stepper_Run(Forward);
		while((key2_press_flag&&!key1_press_flag)||digitalRead(FRONT_SIGNAL_PIN)==LOW){
			bool key_held=key2_press_flag&&!key1_press_flag;
			bool signal_held=digitalRead(FRONT_SIGNAL_PIN)==LOW;
			sensor_override_active=key_held||signal_held;
			read_sensor_state();
			if(!key_held&&!signal_held&&(buffer.buffer1_pos2_sensor_state||Hall_Sensor_ImmediatePending())){
				break;
			}
			Stepper_CheckBoost(Forward,!IsNoMaterial());
			Stepper_ApplyAcceleration();
			TMC_Monitor_Task();
			delay(1);
			g_run_cnt++;
		};//等待松手
					

		sensor_override_active=false;
		Stepper_Stop();
		motor_state=Stop;

		is_front=false;
		front_time=0;
		if(key1_press_flag&&key2_press_flag){
			return;
		}
		ClearTimeoutAndPause();
	}

	// 没有单键长按控制时，停止位仍保持最高的自动控制优先级。
	if(stop_position_pending){
		Stepper_Stop();
		motor_state=Stop;
		last_motor_state=Stop;
		is_front=false;
		front_time=0;
		return;
	}

	if(immediate_position==0){
		immediate_position=Hall_Sensor_ConsumeImmediate();
		if(immediate_position==2||buffer.buffer1_pos2_sensor_state){
			Stepper_Stop();
			motor_state=Stop;
			last_motor_state=Stop;
			is_front=false;
			front_time=0;
			return;
		}
	}
	
	bool no_material = IsNoMaterial();
	bool material_state_changed=last_no_material!=no_material;
	bool runout_confirmed=false;
	last_no_material=no_material;

	if(material_state_changed&&(timeout_error||pause_mode_active)){
		ClearTimeoutAndPause();
	}

	if(no_material){
		if(!filament_runout_delay_flag){
			filament_runout_delay_flag=true;
			filament_runout_delay_times=cur_times;
		}

		if(!filament_has_been_present||cur_times-filament_runout_delay_times>=FILAMENT_RUNOUT_DELAY_MS)
		{
			runout_confirmed=true;

			//断料引脚输出断料状态
			digitalWrite(DUANLIAO,DUANLIAO_OUT_STATE);
			
			//确认断料后关闭耗材灯。
			filament_led_active=false;

			//TPU模式即使无耗材也继续按缓冲位置传感器工作；非TPU模式保持断料停机。
			if(!IsTPUMode()){
				Stepper_Stop();
				motor_state=Stop;
				is_front=false;
				front_time=0;
				if(!timeout_error){
					pause_mode_active=false;
					is_error=false;
				}

				return;//非TPU模式无耗材，结束
			}
		}
	}
	else{
		filament_has_been_present=true;
		filament_runout_delay_flag=false;
	}

	// 断料延时期间仍按有料显示；TPU模式确认断料后继续保留断料指示。
	if(!runout_confirmed){
		filament_led_active=true;
		if(!blockage_detect.blockage_flag){
			//有耗材或断料延时未超时，断料引脚输出非断料状态
			digitalWrite(DUANLIAO,!DUANLIAO_OUT_STATE);
		}
	}

		


	//判断是否有错误
	if(is_error){
		//停止电机
		Stepper_Stop();
		motor_state=Stop;
		return ;
	}

	// TPU 模式下，前进位失去触发后不再等待停止位，先退出前进。
	if(IsTPUMode() && motor_state==Forward && !buffer.buffer1_pos1_sensor_state){
		uint32_t front_lost_stop_ms=IsTPU1Mode()?TPU1_FRONT_LOST_STOP_MS:TPU2_FRONT_LOST_STOP_MS;
		if(tpu_front_lost_time_ms==0){
			tpu_front_lost_time_ms=cur_times;
		}else if(cur_times - tpu_front_lost_time_ms >= front_lost_stop_ms){
			last_motor_state=motor_state;
			motor_state=Stop;
			is_front=false;
			front_time=0;
			tpu_front_lost_time_ms=0;
		}
	}else{
		tpu_front_lost_time_ms=0;
	}

	//缓冲器位置记录
	bool immediate_position_used=false;
	if(immediate_position==1)
	{
		last_motor_state=motor_state;
		motor_state=Forward;
		is_front=true;
		immediate_position_used=true;
	}
	else if(immediate_position==3)
	{
		last_motor_state=motor_state;
		motor_state=Back;
		is_front=false;
		front_time=0;
		immediate_position_used=true;
	}

	if(!immediate_position_used&&buffer.buffer1_pos2_sensor_state)	//缓冲器位置为2,电机停止转动
	{
		last_motor_state=motor_state;		//记录上一次状态
		motor_state=Stop;
		is_front=false;
		front_time=0;
	}
	else if(!immediate_position_used&&buffer.buffer1_pos1_sensor_state)	//缓冲器位置为1，耗材往前推
	{
		last_motor_state=motor_state;		//记录上一次状态
		motor_state=Forward;
		is_front=true;

	}
	else if(!immediate_position_used&&buffer.buffer1_pos3_sensor_state)	//缓冲器位置为3，回退耗材
	{
		last_motor_state=motor_state;		//记录上一次状态
		motor_state=Back;
		is_front=false;
		front_time=0;
	}
			
	if(motor_state==last_motor_state){//如果上次状态跟这次状态一致，则不需要再次发送控制命令,结束此次函数
		Stepper_CheckBoost(motor_state,!no_material);
		return;
	}
	
	//电机控制
	switch(motor_state)
	{
		case Forward://向前
		{
			Stepper_Run(Forward);

		}break;
		case Stop://停止
		{
			Stepper_Stop();

		}break;
		case Back://向后
		{
			Stepper_Run(Back);
		}break;
		
	}
	last_motor_state=motor_state;		//记录上一次状态
	
}

void timer_it_callback(){

	//每100ms进一次中断，每1s确认主循环心跳后再喂狗
	static uint32_t i=0;
	i++;
	if(i>=10)
	{
		if(g_run_cnt == 0)
		{
			return;
		}
		
		g_run_cnt=0;
		
		i=0;
	}
	IWDG->KR = 0xAAAA;   // 相当于 HAL_IWDG_Refresh(&hiwdg);





	//长时间进料出错
	if (is_front)
	{ // 如果往前推
		front_time+=100;
		if (front_time > timeout)
		{ // 如果超时
			timeout_error = true;
			pause_mode_active=false;
			is_error = true;
		}
	}
}

void key1_it_callback(void){
	if(!digitalRead(KEY1)){//下降沿
		key1_press_times=millis();
		key1_press_cnt++;
		key1_press_flag=true;
	}
	else{//上升沿
		if(millis()-key1_press_times<=500){
			key1_release_flag=true;
			key1_release_times=millis();
		}
		else{
			key1_release_flag=false;
			key1_press_cnt=0;

		}
		key1_press_flag=false;
	}
}


void key2_it_callback(void){
	if(!digitalRead(KEY2)){//下降沿
		key2_press_times=millis();
		key2_press_cnt++;
		key2_press_flag=true;
	}
	else{//上升沿
		if(millis()-key2_press_times<=500){
			key2_release_flag=true;
			key2_release_times=millis();

		}
		else{
			key2_release_flag=false;
			key2_press_cnt=0;
		}
		key2_press_flag=false;
	}	
}

void Hall_Sensor_Latch(uint8_t position){
	if(sensor_override_active||ExternalSignalControlActive()){
		// 手动或外部信号运行期间忽略全部缓冲光感，包括停止位的立即停脉冲。
		// The override also covers an asserted external IO signal.
		return;
	}
	if(position==2){
		TIM3->CR1 &= ~TIM_CR1_CEN;
		digitalWrite(STEP_PIN,LOW);
		hall_stop_immediate_pending=true;
		hall_event_head=0;
		hall_event_tail=0;
		hall_immediate_position=2;
	}
	else{
		if(hall_immediate_position!=2){
			hall_immediate_position=position;
		}
		if((position==1&&motor_state!=Forward)||(position==3&&motor_state!=Back)){
			TIM3->CR1 &= ~TIM_CR1_CEN;
			digitalWrite(STEP_PIN,LOW);
		}
	}
	uint8_t next_head=(hall_event_head+1)%HALL_EVENT_QUEUE_SIZE;
	if(next_head==hall_event_tail){
		hall_event_tail=(hall_event_tail+1)%HALL_EVENT_QUEUE_SIZE;
	}
	hall_event_queue[hall_event_head]=position;
	hall_event_head=next_head;
}

uint8_t Hall_Sensor_Pop(void){
	noInterrupts();
	if(hall_event_tail==hall_event_head){
		interrupts();
		return 0;
	}
	uint8_t position=hall_event_queue[hall_event_tail];
	hall_event_tail=(hall_event_tail+1)%HALL_EVENT_QUEUE_SIZE;
	interrupts();
	return position;
}

uint8_t Hall_Sensor_ConsumeImmediate(void){
	noInterrupts();
	uint8_t position=hall_immediate_position;
	if(position==0&&hall_stop_immediate_pending){
		position=2;
	}
	hall_immediate_position=0;
	if(position==2){
		hall_stop_immediate_pending=false;
	}
	interrupts();
	return position;
}

bool Hall_Sensor_ImmediatePending(void){
	noInterrupts();
	bool pending=(hall_immediate_position!=0)||hall_stop_immediate_pending;
	interrupts();
	return pending;
}

void Hall_Sensor_ClearQueue(void){
	noInterrupts();
	hall_event_head=0;
	hall_event_tail=0;
	interrupts();
}

void Buffer_S1_IT_Callback(void){
	if(digitalRead(HALL3)){
		Hall_Sensor_Latch(1);
	}
}

void Buffer_S2_IT_Callback(void){
	if(digitalRead(HALL2)){
		Hall_Sensor_Latch(2);
	}
}

void Buffer_S3_IT_Callback(void){
	if(digitalRead(HALL1)){
		Hall_Sensor_Latch(3);
	}
}

void Recv_MDM_Pulse_IT_Callback(void){
	blockage_detect.mdm_pulse_cnt++;
	// Serial.println("mdm_pulse_cnt:"+String(blockage_detect.mdm_pulse_cnt));
}

void Dir_IT_Callback(void){
	//修改定时器计数方向
	if(SIGNAL_COUNT_READ_DIR_IO())	SIGNAL_COUNT_UP();		//DIR高电平-配置为向上计数
	else 	SIGNAL_COUNT_DOWN();	//DIR低电平-配置为向下计数
}

// void Buffer_S3_IT_Callback(void){
// 	last_motor_state=motor_state;		//记录上一次状态
// 	motor_state=Back;
// 	is_front=false;
// 	front_time=0;
// }

// void Buffer_S2_IT_Callback(void){
// 	last_motor_state=motor_state;		//记录上一次状态
// 	motor_state=Stop;
// 	is_front=false;
// 	front_time=0;
// }

// void Buffer_S1_IT_Callback(void){
// 	last_motor_state=motor_state;		//记录上一次状态
// 	motor_state=Forward;
// 	is_front=true;	

// }



void buffer_debug(void){
	// Serial.print("buffer1_pos1_sensor_state:");Serial.println(buffer.buffer1_pos1_sensor_state);
	// Serial.print("buffer1_pos2_sensor_state:");Serial.println(buffer.buffer1_pos2_sensor_state);
	// Serial.print("buffer1_pos3_sensor_state:");Serial.println(buffer.buffer1_pos3_sensor_state);
	// Serial.print("buffer1_material_swtich_state:");Serial.println(buffer.buffer1_material_swtich_state);
	// Serial.print("key1:");Serial.println(buffer.key1);
	// Serial.print("key2:");Serial.println(buffer.key2);
	static int i=0;
	if(i<0x1ff){
		Serial.print("i:");
		Serial.println(i);
		driver.GCONF(i);
		driver.PWMCONF(i);
		i++;
	}
	uint32_t gconf = driver.GCONF();
	uint32_t chopconf=driver.CHOPCONF();
	uint32_t pwmconf = driver.PWMCONF();
	if(driver.CRCerror){
		Serial.println("CRCerror");
	}
	else{
		Serial.print("GCONF():0x");
		Serial.println(gconf,HEX);
		Serial.print("CHOPCONF():0x");
		char buf[11];  // "0x" + 8 digits + null terminator
		sprintf(buf, "%08lX", chopconf);  // %08lX -> 8位大写十六进制（long unsigned）
		Serial.println(buf);
		Serial.print("PWMCONF():0x");
		sprintf(buf, "%08lX", pwmconf);  // %08lX -> 8位大写十六进制（long unsigned）
		Serial.println(buf);
		Serial.println("");
	}
  	// delay(1000);
}

  #define ALIGN(x,a)      (((x) + ((typeof(x))(a) - 1)) & ~((typeof(x))(a) - 1))
  #define ALIGN_DOWN(x,a) ((x) & ~((typeof(x))(a) - 1))

#define FLYBOOT_SIGNATURE 0x21746F6F42796C46
#define FLYBOOT_REQUEST   0x5984E3FA6CA1589B

static void flyboot_reset()
{
    uint32_t *bl_vectors = (uint32_t *)0x8000000;
    uint64_t *boot_sig = (uint64_t *)(bl_vectors[1] - 9);
    uint64_t *req_sig = (uint64_t *)bl_vectors[0];
    if (boot_sig != (void*)ALIGN((size_t)boot_sig, 8)
        || *boot_sig != FLYBOOT_SIGNATURE
        || req_sig != (void*)ALIGN((size_t)req_sig, 8))
        return;
    asm volatile("cpsid i" ::: "memory"); // Disable interrupts (Cortex-M specific)
    *req_sig = FLYBOOT_REQUEST;

    NVIC_SystemReset();
}


/**
  * @brief  usb串口接收解析
  * @param  null
  * @retval null
**/
void USB_Serial_Analys(void){

	static String serial_buf;
	if(Serial.available()){
		char c=Serial.read();
		if(c=='\n'){
			if(strstr(serial_buf.c_str(),"rt")){
				Serial.print("read timeout=");
				Serial.println(timeout);				
			}
			else if(strstr(serial_buf.c_str(),"timeout")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("Error: Invalid timeout value.");
				}
				serial_buf=serial_buf.substring(index+1);
				int64_t num=serial_buf.toInt();
				if(num<0||num>0xffffffff){
					serial_buf="";
					Serial.println("Error: Invalid timeout value.");
				}
				buffer_para.timeout=num;
				timeout=num;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set timeout succeed! timeout=");
				Serial.println(timeout);

			}
			else if(strstr(serial_buf.c_str(),"steps")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("Error: Invalid steps value.");
				}
				serial_buf=serial_buf.substring(index+1);
				int64_t num=serial_buf.toInt();
				if(num<=0||num>51200){
					serial_buf="";
					Serial.println("Error: Invalid steps value.");
					return ;
				}
				buffer_para.steps=num;
				steps=num;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set steps succeed! steps=");
				Serial.println(steps);
				if(connet_mdm_flag){
					REIN_TIM_SIGNAL_COUNT_DeInit();
					REIN_TIM_SIGNAL_COUNT_Init();
				}

			}		
			else if(strstr(serial_buf.c_str(),"clear")){
				//重新计数
				blockage_detect.actual_distance=0;
				blockage_detect.target_distance=0;
				blockage_detect.mdm_pulse_cnt=0;
				blockage_detect.pulse_cnt=0;				
			}
			else if(strstr(serial_buf.c_str(),"encoder")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("Error: Invalid encoder value.");
				}
				serial_buf=serial_buf.substring(index+1);
				// float num = serial_buf.toFloat();
				float num = fastAtof(serial_buf.c_str());
				if(num<0){
					serial_buf="";
					Serial.println("Error: Invalid encoder length value.");
				}
				buffer_para.encoder_length=num;
				encoder_length=num;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				blockage_detect.allow_error = encoder_length*allow_error_scale;
				Serial.print("set encoder length succeed! encoder_length=");
				Serial.println(encoder_length);
			}
			else if(strstr(serial_buf.c_str(),"info")){
				Serial.println("encoder_length="+String(encoder_length));
				Serial.println("timeout="+String(timeout));
				Serial.println("signal_steps="+String(steps));
				Serial.println("speed(mm/s)="+String(SPEED));
				Serial.println("effective_speed(mm/s)="+String(StepperEffectiveSpeedMmS()));
				Serial.println("acceleration(mm/s^2)="+String(acceleration));
				Serial.println("bmg_motor_steps_per_mm="+String(BMG_MOTOR_STEPS_PER_MM));
				Serial.println("allow_error_scale="+String(allow_error_scale));
				Serial.println("allow_error="+String(blockage_detect.allow_error));
				Serial.println("non_tpu_run_current(mA)="+String(I_CURRENT));
				Serial.println("tpu_run_current(mA)="+String(TPU_RUN_CURRENT_MA));
				Serial.println("active_run_current(mA)="+String(StepperRunCurrentMa()));
				Serial.println("boost_current="+String(StepperBoostCurrentMa()));
				Serial.println("hold_current_scale="+String(MIN_HOLD_CURRENT_SCALE)+" (1/32 full scale)");
				Serial.print("material_mode=");
				Serial.println(MaterialModeName());
				Serial.println("idle_disable(ms)="+String(IsTPUMode()?MOTOR_IDLE_DISABLE_MS:0));
				Serial.println(String("fast_mode=")+(fast_mode_enabled?"enabled":"disabled"));
				Serial.println("pause_mode="+String(pause_mode_active));
				Serial.println("timeout_error="+String(timeout_error));
				Serial.println("tmc_status_error="+String(tmc_status_error));
				Serial.println("blockage="+String(blockage_detect.blockage_flag));
				Serial.println("fault_output_active_low="+String(digitalRead(FAULT_PIN)==LOW));
				Serial.println("DUANLIAO_OUT_STATE="+String(buffer_para.DUANLIAO_OUT_STATE));
			}			
			else if(strstr(serial_buf.c_str(),"scale")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("Error: Invalid scale value.");
				}
				serial_buf=serial_buf.substring(index+1);
				// float num = serial_buf.toFloat();
				float num = fastAtof(serial_buf.c_str());
				if(num<0){
					serial_buf="";
					Serial.println("Error: Invalid scale length value.");
				}
				buffer_para.allow_error_scale=num;
				allow_error_scale=num;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				blockage_detect.allow_error = encoder_length*allow_error_scale;
				Serial.print("set scale length succeed! allow_error_scale=");
				Serial.println(allow_error_scale);

			}
			else if(strstr(serial_buf.c_str(),"speed")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("speed(mm/s): "+String(SPEED));
					Serial.println("effective_speed(mm/s): "+String(StepperEffectiveSpeedMmS()));
					return ;
				}
				serial_buf=serial_buf.substring(index+1);
				// float num = serial_buf.toFloat();
				float num = fastAtof(serial_buf.c_str());
				if(num<0){
					serial_buf="";
					Serial.println("Error: Invalid speed  value.");
				}
				buffer_para.SPEED=num;
				SPEED=num;
				if(motor_state!=Stop){
					Stepper_UpdateSpeed(motor_state);
				}
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set speed succeed! speed(mm/s)=");
				Serial.println(SPEED);
				Serial.print("effective_speed(mm/s)=");
				Serial.println(StepperEffectiveSpeedMmS());
			}
			else if(strstr(serial_buf.c_str(),"accel")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("acceleration(mm/s^2): "+String(acceleration));
					return ;
				}
				serial_buf=serial_buf.substring(index+1);
				float num = fastAtof(serial_buf.c_str());
				if(num<=0){
					serial_buf="";
					Serial.println("Error: Invalid acceleration value.");
					return ;
				}
				buffer_para.acceleration=num;
				acceleration=num;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set acceleration succeed! acceleration(mm/s^2)=");
				Serial.println(acceleration);
			}			
			else if(strstr(serial_buf.c_str(),"I")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("non_tpu_run_current(mA)="+String(I_CURRENT));
					Serial.println("tpu_run_current(mA)="+String(TPU_RUN_CURRENT_MA));
					return ;
				}
				serial_buf=serial_buf.substring(index+1);
				// float num = serial_buf.toFloat();
				int32_t num = atoi(serial_buf.c_str());
				if(num<100||num>3000){
					serial_buf="";
					Serial.println("Error: Invalid I_CURRENT  value,range:100-3000mA");
					return ;
				}
				buffer_para.I_CURRENT=num;
				I_CURRENT=num;
				if(step_boost_current_active){
					TMC_SetRunAndHoldCurrent(StepperBoostCurrentMa());
				}
				else{
					TMC_SetRunAndHoldCurrent(StepperRunCurrentMa());
				}
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set I_CURRENT  succeed! I_CURRENT=");
				Serial.println(I_CURRENT);
			}

			else if(strstr(serial_buf.c_str(),"out")){
				int index=serial_buf.indexOf(" ");
				if(index==-1){
					serial_buf="";
					Serial.println("DUANLIAO_OUT_STATE="+String(buffer_para.DUANLIAO_OUT_STATE));
					return ;
				}
				serial_buf=serial_buf.substring(index+1);
				bool state = atoi(serial_buf.c_str());
				buffer_para.DUANLIAO_OUT_STATE=state;
				DUANLIAO_OUT_STATE=state;
				EEPROM.put(0, buffer_para);
				serial_buf="";
				Serial.print("set DUANLIAO_OUT_STATE  succeed! DUANLIAO_OUT_STATE=");
				Serial.println(DUANLIAO_OUT_STATE);
			}
			else if(strstr(serial_buf.c_str(),"flyboot")){
				flyboot_reset();
			}
			else if(strstr(serial_buf.c_str(),"version")){
				Serial.println("version: "+String(VERSION));
			}



			else{
				Serial.println(serial_buf.c_str());
				Serial.println("command error!");
				Serial.print("\n+---------------------------------------------+\n");
				Serial.print("|         Fly Buffer Command Set              |\n");
				Serial.print("|     set signal steps/mm: <steps nnn CRLF>   |\n");
				Serial.print("|     set encoder length: <encoder nnn CRLF>  |\n");
				Serial.print("|     set timeout : <timeout nnn CRLF>        |\n");
				Serial.print("|     read timeout: <rt CRLF>                 |\n");
				Serial.print("|     show all info : <info CRLF>             |\n");
				Serial.print("|     set scale: <scale nnn CRLF>             |\n");
				Serial.print("|     set speed(mm/s): <speed nnn CRLF>       |\n");
				Serial.print("|     set accel(mm/s^2): <accel nnn CRLF>     |\n");
				Serial.print("|     set I_CURRENT(mA): <I nnn CRLF>         |\n");
				Serial.print("|     endstop out: <out n>                    |\n");
				Serial.print("|     jump to bootloader: <flyboot CRLF>      |\n");
				Serial.print("|     View version information: <version CRLF>|\n");
				Serial.print("+-----------------------------------------------+\n\n");
			}
			serial_buf="";

		}
		else  serial_buf+=c;
	}
}



/**
  * @brief  检测是否有连接MDM断堵料模块
  * @param  null
  * @retval true:有连接 false:无连接
**/
bool Check_Connet_MDM(void){

	//等待上电稳定
	delay(200);

	//读取MDM断料引脚状态
	pinMode(MDM_DPIN,INPUT);
	bool mdm_state=digitalRead(MDM_DPIN);
	// Serial.print("mdm_state:");
	// Serial.println(mdm_state);

	//配置为相反的电平拉取方向，再次读取电平，如果电平状态不变，则说明有连接，否则说明无连接
	if(mdm_state){//高电平,配置为下拉
		pinMode(MDM_DPIN,INPUT_PULLDOWN);
		Serial.println(digitalRead(MDM_DPIN));
		if(digitalRead(MDM_DPIN))	return true;//电平不变,说明有连接
		else 						return false;
	}
	else{
		pinMode(MDM_DPIN,INPUT_PULLUP);
		Serial.println(digitalRead(MDM_DPIN));
		if(digitalRead(MDM_DPIN))	return false;
		else 						return true;//电平不变,说明有连接
	}
}

/**
 * @brief  TIM_SIGNAL_PUL初始化
 * @param  NULL
 * @retval NULL
 **/
void REIN_TIM_SIGNAL_COUNT_Init(void)
{
	/* GPIO初始化 */
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	/* GPIO Ports Clock Enable*/
	SIGNAL_COUNT_PUL_CLK_ENABLE(); // 启用SIGNAL_COUNT_PUL端口时钟
	/*Configure GPIO pin*/
	GPIO_InitStruct.Pin = SIGNAL_COUNT_PUL_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP; // 输入模式
	GPIO_InitStruct.Pull = GPIO_NOPULL;		// 禁用上下拉
	GPIO_InitStruct.Alternate = GPIO_AF2_TIM2;
	HAL_GPIO_Init(SIGNAL_COUNT_PUL_GPIO_Port, &GPIO_InitStruct);

	/* TIM初始化 */
	TIM_SlaveConfigTypeDef sSlaveConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};
	SIGNAL_COUNT_TIM_CLK_ENABLE(); // 启用TIM时钟
	SIGNAL_COUNT_Get_HTIM.Instance = SIGNAL_COUNT_Get_TIM;
	SIGNAL_COUNT_Get_HTIM.Init.Prescaler = 0;									   // 预分频:0
	SIGNAL_COUNT_Get_HTIM.Init.CounterMode = TIM_COUNTERMODE_UP;				   // 向上计数
	SIGNAL_COUNT_Get_HTIM.Init.Period = 65536-1;									   // 计数周期
	SIGNAL_COUNT_Get_HTIM.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;			   // 不分频
	SIGNAL_COUNT_Get_HTIM.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; // 禁用自动重新加载
	if (HAL_TIM_Base_Init(&SIGNAL_COUNT_Get_HTIM) != HAL_OK)
	{
		Error_Handler();
	}
	sSlaveConfig.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;		   // 外部时钟模式
	sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;				   // TI1FP1
	sSlaveConfig.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING; // 上升沿触发
	sSlaveConfig.TriggerFilter = 4;							   // 滤波参数(FDIV2_N6)
	if (HAL_TIM_SlaveConfigSynchro(&SIGNAL_COUNT_Get_HTIM, &sSlaveConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;			 // 主机模式触发复位
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE; // 禁用主机模式
	if (HAL_TIMEx_MasterConfigSynchronization(&SIGNAL_COUNT_Get_HTIM, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/*begin work*/
	// HAL_TIM_Base_Start_IT(&SIGNAL_COUNT_Get_HTIM);
	HAL_TIM_Base_Start(&SIGNAL_COUNT_Get_HTIM);

}

/**
  * @brief  TIM_SIGNAL_COUNT清理
  * @param  NULL
  * @retval NULL
**/
void REIN_TIM_SIGNAL_COUNT_DeInit(void)
{
	// HAL_TIM_Base_Stop_IT(&SIGNAL_COUNT_Get_HTIM);										//停止TIM
	HAL_TIM_Base_Stop(&SIGNAL_COUNT_Get_HTIM);										//停止TIM
	HAL_GPIO_DeInit(SIGNAL_COUNT_PUL_GPIO_Port, SIGNAL_COUNT_PUL_Pin);	//重置GPIO
}

/**
  * @brief  GPIO初始化(SIGNAL_COUNT)
  * @param  NULL
  * @retval NULL
*/
void Signal_Dir_Init(void)
{
	pinMode(SIG_DIR_PIN,INPUT);
	attachInterrupt(SIG_DIR_PIN,&Dir_IT_Callback,CHANGE);
}


/**
  * @brief  脉冲接收初始化
  * @param  null
  * @retval null
**/
void Pulse_Receive_Init(void){

	// PULSE2_PIN初始化
	if(connet_mdm_flag){
		pinMode(PULSE2_PIN,INPUT);
		attachInterrupt(PULSE2_PIN,&Recv_MDM_Pulse_IT_Callback,RISING);
		REIN_TIM_SIGNAL_COUNT_Init();
	}

	blockage_detect.allow_error = encoder_length*allow_error_scale;
}


void Blockage_Detect(void){

	static uint32_t last_target_distance=blockage_detect.target_distance;
	static uint32_t last_timer_cnt=TIM2->CNT;
	static uint32_t last_time=0;

	//500ms内每没接收到脉冲，重新计数
	if(last_timer_cnt==TIM2->CNT){//CNT计数没变化，没有脉冲
		if(millis()-last_time>=500){
			blockage_detect.actual_distance=0;
			blockage_detect.target_distance=0;
			blockage_detect.mdm_pulse_cnt=0;
			blockage_detect.extrusion_pulse_cnt=0;
		}
	}
	else{//CNT计数有变化，有脉冲，记录时间戳
		last_timer_cnt=TIM2->CNT;
		last_time=millis();

		//计算挤出脉冲数
		blockage_detect.last_pulse_cnt=blockage_detect.pulse_cnt;
		blockage_detect.pulse_cnt=TIM2->CNT;
		blockage_detect.pulse_cnt_sub=blockage_detect.pulse_cnt-blockage_detect.last_pulse_cnt;
		blockage_detect.extrusion_pulse_cnt+=blockage_detect.pulse_cnt_sub;
		

		//只计算挤出的距离，若 extrusion_pulse_cnt 为负，则认为是回退，不计算
		if(blockage_detect.extrusion_pulse_cnt<0) blockage_detect.target_distance=0;
		else blockage_detect.target_distance=(blockage_detect.extrusion_pulse_cnt)/steps;

		// Serial.println("extrusion_pulse_cnt:"+String(blockage_detect.extrusion_pulse_cnt));
	}

	blockage_detect.actual_distance=blockage_detect.mdm_pulse_cnt*encoder_length;//实际距离
	blockage_detect.distance_error=blockage_detect.actual_distance-blockage_detect.target_distance;//距离差值




	static bool detect_blockage=false;
	static uint32_t detect_blockage_time=0;
	
	
	//连续检测到两次堵料，则认为是堵料，否则判断为误触
	if(!detect_blockage){//尚未检测到堵料
		if(blockage_detect.target_distance!=last_target_distance){
			// Serial.println("dir:"+String((bool)SIGNAL_COUNT_READ_DIR_IO()));

			// Serial.print("target_distance:"+String(blockage_detect.target_distance));
			// Serial.println("	actual_distance:"+String(blockage_detect.actual_distance));

			//堵料判断
			if(abs(blockage_detect.distance_error)>blockage_detect.allow_error&&blockage_detect.target_distance>=blockage_detect.allow_error){//检测得到堵料
	
				detect_blockage=true;
				detect_blockage_time=millis();

				// Serial.print("target_distance:"+String(blockage_detect.target_distance));
				// Serial.println("	actual_distance:"+String(blockage_detect.actual_distance));
				// Serial.println("detect over error:"+String(blockage_detect.distance_error));

				//重新计数
				blockage_detect.actual_distance=0;
				blockage_detect.target_distance=0;
				blockage_detect.mdm_pulse_cnt=0;
				blockage_detect.extrusion_pulse_cnt=0;
			}

			last_target_distance=blockage_detect.target_distance;
		}

	}
	else if(blockage_detect.target_distance>blockage_detect.allow_error){//已经检测到堵料，1s后再次检测，如果还是检测到堵料，堵料触发，否则认为是误触，清空检测标志位
		if(millis()-detect_blockage_time>=100){
			if(abs(blockage_detect.distance_error)>blockage_detect.allow_error){//检测得到堵料
				//堵料触发
				// Serial.println("blockage trigger");
				blockage_detect.blockage_flag=true;
				blockage_inform_times=millis();
				digitalWrite(DULIAO,LOW);			
				detect_blockage=false;
				detect_blockage_time=0;	

				//重新计数
				blockage_detect.actual_distance=0;
				blockage_detect.target_distance=0;
				blockage_detect.mdm_pulse_cnt=0;
				blockage_detect.extrusion_pulse_cnt=0;				
			}
			else{//没有检测到堵料，认为是误触
				//清空检测标志位
				detect_blockage=false;
				detect_blockage_time=0;
			}
		}

	}

}


float fastAtof(const char *s) {
    float val = 0.0f;
    int sign = 1;

    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }

    // 整数部分
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (*s - '0');
        s++;
    }

    // 小数部分
    if (*s == '.') {
        s++;
        float frac = 1.0f;
        while (*s >= '0' && *s <= '9') {
            frac *= 0.1f;
            val += (*s - '0') * frac;
            s++;
        }
    }

    return sign * val;
}
