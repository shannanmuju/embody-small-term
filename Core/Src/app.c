#include "app.h"
#include "app_day4.h"
#include "app_config.h"
#include "protocol.h"
#include "usart.h"
#include "i2c.h"
#include "tim.h"
#include "motor_control.h"
#include "navigation.h"
#include "nav_config.h"
#include "ssd1306.h"
#include <string.h>
#include <math.h>

volatile AppStats app_stats;
static LidarParser parser;
static uint8_t lidar_rx[APP_DMA_SIZE] __attribute__((aligned(4)));
static uint8_t lidar_copy[APP_DMA_SIZE/2];
static volatile uint32_t rx_produced, rx_last_cycles, lidar_error;
static uint32_t rx_consumed, lidar_last_ms, lidar_next_ms;
static uint8_t lidar_running, lidar_phase;
static LidarPoint points[APP_POINT_QUEUE];
static uint16_t point_head,point_tail;
static uint32_t select_count;
static uint8_t scan_pending;
static MazeScan robot_scan;
static uint32_t scan_started_ms;
static uint8_t scan_started;

typedef struct { uint8_t bytes[FRAME_MAX_SIZE]; uint16_t n; } TxSlot;
static TxSlot txq[APP_TX_QUEUE];
static volatile uint8_t tx_busy,tx_done,tx_fault;
static uint8_t tx_head,tx_tail;
static uint32_t frame_seq,tx_started,imu_send_ms,lidar_send_ms,stats_send_ms;
static UART_HandleTypeDef *tx_uart;
static uint8_t imu_raw[15];
static volatile uint8_t imu_busy,imu_ready,imu_fault;
static uint8_t imu_i2c_locked;
static volatile uint32_t imu_due;
static uint32_t imu_due_seen,imu_started_ms,imu_stamp_cycles,imu_prev_cycles;
static uint32_t imu_last_sample_ms;
static uint8_t imu_online,imu_step,imu_who;
static uint16_t imu_addr=0x68<<1;
static uint32_t imu_next_ms,cal_n,i2c_busy_since;
static float bias[3],cal_mean_g[3],cal_m2_g[3],cal_mean_a[3],cal_m2_a[3],heading;
static int16_t accel_mg[3],gyro_cdps[3];
static volatile uint8_t calibrated;
static uint8_t command_rx_byte,telemetry_enabled,extended_telemetry;
#define BT_RX_SIZE 128U
static uint8_t bt_rx[BT_RX_SIZE];
static volatile uint8_t bt_rx_head, bt_rx_tail, bt_rx_fault;
static char command_line[64];
static uint8_t command_line_length, command_discard;
static volatile uint32_t bt_rx_bytes, bt_valid_commands;
static volatile uint32_t host_last_ms;
static volatile uint8_t host_seen;
static uint32_t robot_send_ms, map_send_ms, control_send_ms, filtered_send_ms;
static uint8_t map_row;
static void parse_bt_line(const char *line,uint8_t length);

static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){__set_PRIMASK(p);}
static uint32_t elapsed_us(uint32_t cycles){return (DWT->CYCCNT-cycles)/(SystemCoreClock/1000000U);}
static int due(uint32_t now,uint32_t target){return (int32_t)(now-target)>=0;}
static void delay_us(uint32_t us){uint32_t c=DWT->CYCCNT;while(elapsed_us(c)<us){}}

static int send_frame(uint8_t type,const uint8_t *payload,uint16_t n){
 uint8_t next=(uint8_t)((tx_head+1)%APP_TX_QUEUE);
 /* Reserve a sequence even for a local queue drop; PC can see the gap. */
 uint32_t seq=frame_seq++;
 if(next==tx_tail){app_stats.tx_queue_drops++;return 0;}
 txq[tx_head].n=(uint16_t)frame_encode(txq[tx_head].bytes,type,seq,HAL_GetTick(),payload,n);
 __DMB();tx_head=next;return 1;
}
static void tx_poll(uint32_t now){
 if(tx_busy && !tx_done && now-tx_started>250U){app_stats.tx_timeouts++;tx_fault=1;}
 if(tx_fault){
  HAL_UART_AbortTransmit(tx_uart);app_stats.tx_errors++;tx_fault=0;tx_done=0;
  if(tx_busy)tx_tail=(uint8_t)((tx_tail+1)%APP_TX_QUEUE);
  tx_busy=0;
  HAL_UART_AbortReceive(tx_uart);
  uint32_t saved = lock();
  bt_rx_tail = bt_rx_head;
  command_line_length = command_discard = 0U;
  bt_rx_fault = 0U;
  host_seen = 0U;
  if (HAL_UART_Receive_IT(tx_uart, &command_rx_byte, 1U) != HAL_OK) {
   tx_fault = 1U;
  }
  unlock(saved);
 }
 if(tx_done){tx_done=0;app_stats.tx_bytes+=txq[tx_tail].n;app_stats.tx_frames++;tx_tail=(uint8_t)((tx_tail+1)%APP_TX_QUEUE);tx_busy=0;}
 if(!tx_busy && tx_tail!=tx_head){
  tx_busy=1;tx_started=now;
  if(HAL_UART_Transmit_DMA(tx_uart,txq[tx_tail].bytes,txq[tx_tail].n)!=HAL_OK){tx_busy=0;tx_fault=1;}
 }
}
static void lidar_event(uint8_t half){
 uint32_t c=DWT->CYCCNT;
 if(rx_produced){
  uint32_t dt=(c-rx_last_cycles)/(SystemCoreClock/1000000U);
  app_stats.half_interval_us_last=dt;
  if(!app_stats.half_interval_us_min||dt<app_stats.half_interval_us_min)app_stats.half_interval_us_min=dt;
  if(dt>app_stats.half_interval_us_max)app_stats.half_interval_us_max=dt;
 }
 rx_last_cycles=c;
 app_stats.lidar_bytes+=APP_DMA_SIZE/2;
 if(half==0)app_stats.dma_ht++;else app_stats.dma_tc++;
 __DMB();uint32_t seq=++rx_produced;
 if(!AppDay4_LidarNotifyFromISR(seq,half))app_stats.dma_overruns++;
}
static uint8_t active_half(void){return __HAL_DMA_GET_COUNTER(huart1.hdmarx)>APP_DMA_SIZE/2?0:1;}
static void lidar_process(uint32_t seq,uint8_t half){
 if(seq==rx_consumed)return;
 uint32_t begin=DWT->CYCCNT;
 uint32_t lag=seq-rx_consumed;
 if(lag>1){app_stats.dma_overruns+=lag-1;parser.record_n=0;scan_started=0;}
 rx_consumed=seq;
 /* Copy only a completed, still-inactive half, and verify again afterwards. */
 if(active_half()==half){app_stats.dma_overruns++;parser.record_n=0;scan_started=0;return;}
 memcpy(lidar_copy,lidar_rx+half*(APP_DMA_SIZE/2),APP_DMA_SIZE/2);
 __DMB();
 if(rx_produced!=seq || active_half()==half){app_stats.dma_overruns++;parser.record_n=0;scan_started=0;return;}
 lidar_last_ms=HAL_GetTick();
 uint32_t oldv=parser.valid,oldr=parser.rejected,oldb=parser.invalid_bytes;
 for(unsigned i=0;i<sizeof(lidar_copy);i++){
  LidarPoint pt;
  /* Start markers on filtered records must still start the next displayed scan. */
  uint32_t scans=parser.scans;
  int valid=lidar_feed(&parser,lidar_copy[i],&pt);
  if (parser.scans != scans) {
   const uint32_t marker = lidar_last_ms - (uint32_t)(sizeof(lidar_copy) - i - 1U) / 25U;
   if (scan_started) {
    robot_scan.stamp_ms = scan_started_ms + (marker - scan_started_ms) / 2U;
    AppDay4_PublishScan(&robot_scan);
   }
   scan_started = 1U;
   scan_started_ms = marker;
   memset(&robot_scan, 0, sizeof(robot_scan));
   scan_pending = 1U;
  }
  if(!valid)continue;
  if (scan_started && parser.streaming) {
   Maze_ScanPoint(&robot_scan, pt.angle_q6, pt.distance_q2);
  }
  if((select_count++%APP_LIDAR_DECIMATION)!=0){app_stats.lidar_decimated++;continue;}
  pt.start=scan_pending;
  uint16_t next=(uint16_t)((point_head+1)%APP_POINT_QUEUE);
  if(next==point_tail){app_stats.point_queue_drops++;continue;}
  points[point_head]=pt;point_head=next;scan_pending=0;
 }
 app_stats.lidar_valid+=parser.valid-oldv;app_stats.lidar_filtered+=parser.rejected-oldr;app_stats.lidar_bad_sync+=parser.invalid_bytes-oldb;
 app_stats.lidar_streaming=parser.streaming;
 uint32_t us=elapsed_us(begin);if(us>app_stats.lidar_process_us_max)app_stats.lidar_process_us_max=us;
}
static void lidar_control(uint32_t now){
 static const uint8_t stop[]={0xa5,0x25},scan[]={0xa5,0x20};
 if(lidar_running && (lidar_error || now-lidar_last_ms>(parser.streaming?1500U:4000U) || (!parser.streaming && now-lidar_next_ms>4000U))){
  HAL_UART_AbortReceive(&huart1);lidar_running=0;lidar_phase=0;lidar_error=0;app_stats.lidar_restarts++;lidar_next_ms=now+250U;
 }
 if(lidar_running || !due(now,lidar_next_ms))return;
 if(lidar_phase==0){
  HAL_UART_AbortReceive(&huart1);
  if(HAL_UART_Transmit(&huart1,(uint8_t*)stop,2,5)!=HAL_OK){lidar_next_ms=now+1000U;return;}
  lidar_phase=1;lidar_next_ms=now+100U;
 }else if(lidar_phase==1){
  /* Give MPU6050 a vibration-free boot window (~1.2 s) before spinning the LiDAR motor. */
  if(!calibrated && now<3000U){lidar_next_ms=now+50U;return;}
  /* C1 uses RPM control, as in Slamtec SDK startMotor() before SCAN. */
  uint8_t motor[]={0xa5,0xa8,0x02,(uint8_t)APP_LIDAR_MOTOR_RPM,(uint8_t)(APP_LIDAR_MOTOR_RPM>>8),0};
  for(unsigned i=0;i<5;i++)motor[5]^=motor[i];
  if(HAL_UART_Transmit(&huart1,motor,sizeof(motor),5)!=HAL_OK){lidar_phase=0;lidar_next_ms=now+1000U;return;}
  lidar_phase=2;lidar_next_ms=now+20U;
 }else{
  uint32_t p=lock();rx_produced=rx_consumed=0;unlock(p);
  lidar_parser_reset(&parser,1);select_count=0;scan_pending=1;scan_started=0;
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  if(HAL_UART_Receive_DMA(&huart1,lidar_rx,APP_DMA_SIZE)==HAL_OK && HAL_UART_Transmit(&huart1,(uint8_t*)scan,2,5)==HAL_OK){lidar_running=1;lidar_last_ms=now;lidar_next_ms=now;}
  else{HAL_UART_AbortReceive(&huart1);lidar_phase=0;lidar_next_ms=now+1000U;}
 }
}
static void i2c_bus_clear(void){
 /* Main context only. I2C3 uses PA8 SCL and PC9 SDA. */
 HAL_I2C_DeInit(&hi2c3);
 GPIO_InitTypeDef g={0};g.Mode=GPIO_MODE_OUTPUT_OD;g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_LOW;
 g.Pin=GPIO_PIN_8;HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,GPIO_PIN_SET);HAL_GPIO_Init(GPIOA,&g);
 g.Pin=GPIO_PIN_9;HAL_GPIO_WritePin(GPIOC,GPIO_PIN_9,GPIO_PIN_SET);HAL_GPIO_Init(GPIOC,&g);
 for(unsigned i=0;i<9;i++){HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,GPIO_PIN_RESET);delay_us(5);HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,GPIO_PIN_SET);delay_us(5);}
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_9,GPIO_PIN_RESET);delay_us(5);HAL_GPIO_WritePin(GPIOA,GPIO_PIN_8,GPIO_PIN_SET);delay_us(5);HAL_GPIO_WritePin(GPIOC,GPIO_PIN_9,GPIO_PIN_SET);
 MX_I2C3_Init();app_stats.imu_recoveries++;
}
static void calibration_reset(void){
 cal_n=0;memset(cal_mean_g,0,sizeof(cal_mean_g));memset(cal_m2_g,0,sizeof(cal_m2_g));
 memset(cal_mean_a,0,sizeof(cal_mean_a));memset(cal_m2_a,0,sizeof(cal_m2_a));
 calibrated=0;heading=0;imu_prev_cycles=0;
}
static int imu_i2c_acquire(uint32_t timeout);
static void imu_i2c_release(void);
static void imu_recover(uint32_t now){
 imu_online=0;imu_busy=imu_ready=0;imu_fault=0;imu_step=0;imu_next_ms=now+500U;imu_prev_cycles=0;calibration_reset();
 if(imu_i2c_acquire(osWaitForever)){i2c_bus_clear();imu_i2c_release();}
}
static int imu_i2c_acquire(uint32_t timeout){
 if(osMutexAcquire(I2cMutex,timeout)!=osOK)return 0;
 imu_i2c_locked=1;
 return 1;
}
static void imu_i2c_release(void){
 if(imu_i2c_locked){imu_i2c_locked=0;(void)osMutexRelease(I2cMutex);}
}
static int write_reg(uint8_t reg,uint8_t val){return HAL_I2C_Mem_Write(&hi2c3,imu_addr,reg,I2C_MEMADD_SIZE_8BIT,&val,1,3)==HAL_OK;}
static void imu_init_poll(uint32_t now){
 static const uint8_t regs[][2]={{0x6b,0x01},{0x6c,0x00},{0x1a,0x03},{0x1b,0x00},{0x1c,0x00},{0x1d,0x03},{0x19,(1000U/(2U*APP_IMU_HZ))-1U},{0x37,0x00},{0x38,0x01}};
 if(imu_online || !due(now,imu_next_ms))return;
 if(imu_step==0){
  uint8_t who=0;
  imu_addr=0x68<<1;
  HAL_StatusTypeDef st=HAL_I2C_Mem_Read(&hi2c3,imu_addr,0x75,I2C_MEMADD_SIZE_8BIT,&who,1,3);
  if(st!=HAL_OK){imu_addr=0x69<<1;st=HAL_I2C_Mem_Read(&hi2c3,imu_addr,0x75,I2C_MEMADD_SIZE_8BIT,&who,1,3);}
  imu_who=who;app_stats.imu_whoami=who;
  /* Do not silently configure an unknown chip on a shared breakout PCB. */
  if(st!=HAL_OK || (who!=0x68 && who!=0x70)){app_stats.imu_errors++;imu_next_ms=now+1000U;i2c_bus_clear();return;}
  if(!write_reg(0x6b,0x80)){app_stats.imu_errors++;imu_next_ms=now+1000U;return;}
  imu_step=1;imu_next_ms=now+100U;
 }else if(imu_step<=sizeof(regs)/sizeof(regs[0])){
  unsigned idx=imu_step-1;
  /* ACCEL_CONFIG2 (0x1D) exists on MPU6500 only. MPU6050 uses CONFIG DLPF. */
  if(!(imu_who==0x68 && regs[idx][0]==0x1d) && !write_reg(regs[idx][0],regs[idx][1])){app_stats.imu_errors++;imu_step=0;imu_next_ms=now+1000U;return;}
  imu_step++;imu_next_ms=now+(idx==0?30U:2U);
 }else{imu_online=1;imu_due_seen=imu_due;calibration_reset();}
}
static void imu_process(void){
 if(!imu_ready)return;
 __DMB();
 uint32_t stamp=imu_stamp_cycles;
 if(!(imu_raw[0]&1)){app_stats.imu_no_fresh++;imu_ready=0;__DMB();imu_busy=0;return;}
 float a[3],g[3];
 for(unsigned i=0;i<3;i++){a[i]=(float)read_be_i16(imu_raw+1+2*i)/16384.0f;g[i]=(float)read_be_i16(imu_raw+9+2*i)/131.0f;accel_mg[i]=(int16_t)lroundf(a[i]*1000.0f);}
 float norm=a[0]*a[0]+a[1]*a[1]+a[2]*a[2];
 if(!calibrated){
  /* Low-cost MPU6050 breakouts can have noticeable accelerometer scale error. */
  if(norm>0.50f && norm<1.69f && fabsf(g[0])<APP_CAL_MAX_RAW_DPS && fabsf(g[1])<APP_CAL_MAX_RAW_DPS && fabsf(g[2])<APP_CAL_MAX_RAW_DPS){
   /* Welford variance distinguishes a stable bias from movement/vibration. */
   cal_n++;
   for(unsigned i=0;i<3;i++){
    float dg=g[i]-cal_mean_g[i];cal_mean_g[i]+=dg/(float)cal_n;cal_m2_g[i]+=dg*(g[i]-cal_mean_g[i]);
    float da=a[i]-cal_mean_a[i];cal_mean_a[i]+=da/(float)cal_n;cal_m2_a[i]+=da*(a[i]-cal_mean_a[i]);
   }
   if(cal_n>=APP_CAL_SAMPLES){
    uint8_t stable=1;
    for(unsigned i=0;i<3;i++)if(cal_m2_g[i]/(float)(cal_n-1)>APP_CAL_GYRO_STD_DPS*APP_CAL_GYRO_STD_DPS || cal_m2_a[i]/(float)(cal_n-1)>APP_CAL_ACCEL_STD_G*APP_CAL_ACCEL_STD_G)stable=0;
    if(stable){for(unsigned i=0;i<3;i++)bias[i]=cal_mean_g[i];calibrated=1;heading=0;imu_prev_cycles=0;}
    else{calibration_reset();app_stats.imu_cal_rejects++;}
   }
  }else{calibration_reset();app_stats.imu_cal_rejects++;}
 }
 for(unsigned i=0;i<3;i++)gyro_cdps[i]=(int16_t)lroundf((g[i]-bias[i])*100.0f);
 if(calibrated && imu_prev_cycles){
  uint32_t dc=stamp-imu_prev_cycles,us=dc/(SystemCoreClock/1000000U);
  if(us>app_stats.imu_dt_us_max)app_stats.imu_dt_us_max=us;
  /* A long gap is unknown motion: do not integrate stale velocity across it. */
  if(us<100000U)heading=heading_step(heading,(g[2]-bias[2])*APP_GYRO_Z_SIGN,(float)dc/SystemCoreClock);
 }
 imu_prev_cycles=stamp;imu_last_sample_ms=HAL_GetTick();app_stats.imu_samples++;imu_ready=0;__DMB();imu_busy=0;
}
static void imu_poll(uint32_t now){
 if(imu_busy && !imu_ready && now-imu_started_ms>20U){app_stats.imu_timeouts++;imu_fault=1;}
 if(imu_ready || imu_fault)imu_i2c_release();
 if(imu_fault){imu_recover(now);return;}
 if(!imu_online){
  if(due(now,imu_next_ms) && imu_i2c_acquire(osWaitForever)){imu_init_poll(now);imu_i2c_release();}
  if(!imu_online)return;
 }
 imu_process();
 uint32_t target=imu_due;
 if(target==imu_due_seen)return;
 uint32_t ticks=target-imu_due_seen;imu_due_seen=target;
 if(ticks>1)app_stats.imu_busy_skips+=ticks-1;
 if(imu_busy){app_stats.imu_busy_skips++;return;}
 if (!imu_i2c_acquire(0U)) {
  app_stats.imu_busy_skips++;
  return;
 }
 if(__HAL_I2C_GET_FLAG(&hi2c3,I2C_FLAG_BUSY)){
  app_stats.imu_busy_skips++;
  if(!i2c_busy_since)i2c_busy_since=now;
  else if(now-i2c_busy_since>20U){app_stats.imu_timeouts++;imu_fault=1;i2c_busy_since=0;}
  imu_i2c_release();
  return;
 }
 i2c_busy_since=0;
 imu_busy=1;imu_started_ms=now;imu_stamp_cycles=DWT->CYCCNT;
 /* Timer schedules; main starts the non-blocking HAL transfer. I2C ISR completes it. */
 if(HAL_I2C_Mem_Read_IT(&hi2c3,imu_addr,0x3a,I2C_MEMADD_SIZE_8BIT,imu_raw,sizeof(imu_raw))!=HAL_OK){imu_busy=0;imu_i2c_release();app_stats.imu_errors++;imu_fault=1;}
}
static void telemetry_poll(uint32_t now){
 if (!App_BluetoothIsLive()) {
  telemetry_enabled=0;point_tail=point_head;
  imu_send_ms=lidar_send_ms=stats_send_ms=robot_send_ms=map_send_ms=control_send_ms=filtered_send_ms=now;
  map_row=0U;
  return;
 }
 if (!telemetry_enabled) {
  point_tail = point_head;
  telemetry_enabled = 1U;
 }
 uint8_t payload[FRAME_MAX_PAYLOAD];
 if(now-lidar_send_ms>=20U && point_tail!=point_head){
  lidar_send_ms=now;uint16_t tail=point_tail,n=0;
  while(tail!=point_head && n<32){LidarPoint *p=&points[tail];put_u16(payload+6*n,p->angle_q6);put_u16(payload+6*n+2,p->distance_q2);payload[6*n+4]=p->quality;payload[6*n+5]=p->start;n++;tail=(uint16_t)((tail+1)%APP_POINT_QUEUE);}
  if(send_frame(MSG_LIDAR,payload,n*6))point_tail=tail;
 }
 if(now-imu_send_ms>=APP_IMU_SEND_MS){
  imu_send_ms=now;put_u32(payload,app_stats.imu_samples);
  for(unsigned i=0;i<3;i++){put_u16(payload+4+2*i,(uint16_t)accel_mg[i]);put_u16(payload+10+2*i,(uint16_t)gyro_cdps[i]);}
  put_u32(payload+16,(uint32_t)(int32_t)lroundf(heading*1000));put_u32(payload+20,(uint32_t)(int32_t)lroundf(bias[2]*1000));payload[24]=imu_who;payload[25]=(calibrated?1:0)|(imu_online?2:0);
  send_frame(MSG_IMU,payload,26);
 }
 if(now-stats_send_ms>=1000U){
  stats_send_ms=now;app_stats.imu_state=imu_online?2:1;app_stats.imu_calibrated=calibrated;
  int32_t left_count=0,right_count=0;Motor_GetEncoderCounts(&left_count,&right_count);
  app_stats.encoder_left_count=(uint32_t)left_count;app_stats.encoder_right_count=(uint32_t)right_count;
  app_stats.nav_enabled=AppDay4_IsNavigationConfigured();
  app_stats.pc6_level=(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6)==GPIO_PIN_SET) ? 1U : 0U;
  app_stats.pc7_level=(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7)==GPIO_PIN_SET) ? 1U : 0U;
  /* Explicitly serialise counters; no compiler-ABI struct packing on wire. */
  uint32_t words[sizeof(AppStats)/4];uint32_t p=lock();memcpy(words,(const void*)&app_stats,sizeof(words));unlock(p);
  for(unsigned i=0;i<sizeof(words)/4;i++)put_u32(payload+4*i,words[i]);
  send_frame(MSG_STATS,payload,sizeof(words));
 }
 if (extended_telemetry && now - robot_send_ms >= 100U) {
  robot_send_ms = now;
  RobotDiagnostics data;
  AppDay4_GetDiagnostics(&data);
  const uint32_t values[] = {
   (uint32_t)(int32_t)lroundf(data.pose.x_m * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.pose.y_m * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.pose.heading_rad * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.left_mps * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.right_mps * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.left_duty * 1000.0f),
   (uint32_t)(int32_t)lroundf(data.right_duty * 1000.0f),
   data.exit_ms, data.return_ms, data.mapped_scans, data.icp_updates
  };
  for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
   put_u32(payload + 4U * i, values[i]);
  }
  payload[sizeof(values)] = (uint8_t)data.mode;
  payload[sizeof(values) + 1U] = (uint8_t)data.fault;
  send_frame(MSG_ROBOT, payload, sizeof(values) + 2U);
 }
 if (extended_telemetry && now - control_send_ms >= 150U) {
  control_send_ms = now;
  RobotControlStatus status;
  AppDay4_GetControlStatus(&status);
  put_u16(payload, status.settings.step_mm);
  put_u16(payload + 2, status.settings.inflation_mm);
  payload[4] = status.settings.directions;
  payload[5] = (status.configured ? 1U : 0U) | (status.has_waypoint ? 2U : 0U) |
               (status.lidar_live ? 4U : 0U) |
               (imu_online && now - imu_last_sample_ms < 250U ? 8U : 0U) |
               (calibrated ? 16U : 0U) | (OLED_IsOnline() ? 32U : 0U) |
               (Motor_IsReady() ? 64U : 0U) | (status.has_map ? 128U : 0U);
  put_u32(payload + 6, (uint32_t)status.start_x_mm);
  put_u32(payload + 10, (uint32_t)status.start_y_mm);
  put_u32(payload + 14, (uint32_t)status.exit_x_mm);
  put_u32(payload + 18, (uint32_t)status.exit_y_mm);
  put_u32(payload + 22, (uint32_t)(int32_t)lroundf(status.start_heading_rad * 1000.0f));
  put_u32(payload + 26, (uint32_t)(int32_t)lroundf(status.waypoint.x_m * 1000.0f));
  put_u32(payload + 30, (uint32_t)(int32_t)lroundf(status.waypoint.y_m * 1000.0f));
  put_u32(payload + 34, status.result_id);
  payload[38] = (uint8_t)status.command;
  payload[39] = (uint8_t)status.result;
  put_u16(payload + 40, (uint16_t)lroundf(status.forward_m * 1000.0f));
  put_u16(payload + 42, (uint16_t)lroundf(status.nearest_m * 1000.0f));
  put_u16(payload + 44, status.drive.speed_mm_s);
  put_u16(payload + 46, status.drive.kp_milli);
  put_u16(payload + 48, status.drive.ki_milli);
  put_u16(payload + 50, status.drive.kd_milli);
  put_u16(payload + 52, status.effective_speed_mm_s);
  put_u16(payload + 54, (uint16_t)status.lidar_yaw_cdeg);
  send_frame(MSG_CONTROL, payload, 56U);
 }
 if (extended_telemetry && now - filtered_send_ms >= 200U) {
  filtered_send_ms = now;
  MazeScan scan;
  NavPose pose;
  if (AppDay4_ReadFilteredScan(&scan, &pose)) {
   put_u32(payload, scan.stamp_ms);
   put_u32(payload + 4, (uint32_t)(int32_t)lroundf(pose.x_m * 1000.0f));
   put_u32(payload + 8, (uint32_t)(int32_t)lroundf(pose.y_m * 1000.0f));
   put_u32(payload + 12, (uint32_t)(int32_t)lroundf((pose.heading_rad +
       Nav_DegreesToRadians(scan.yaw_cdeg / 100.0f)) * 1000.0f));
   for (unsigned start = 0U; start < MAZE_SCAN_BINS; start += MAZE_SCAN_BINS / 2U) {
    payload[16] = (uint8_t)start;
    for (unsigned i = 0U; i < MAZE_SCAN_BINS / 2U; ++i) {
     put_u16(payload + 17U + 2U * i, scan.mm[start + i]);
    }
    if (!send_frame(MSG_FILTERED_SCAN, payload, 17U + MAZE_SCAN_BINS)) break;
   }
  }
 }
 if (extended_telemetry && now - map_send_ms >= 40U) {
  map_send_ms = now;
  const uint32_t session = AppDay4_ReadMapRows(map_row, payload + 5U);
  if (session != 0U) {
   put_u32(payload, session);
   payload[4] = map_row;
   if (send_frame(MSG_MAP, payload, 5U + MAZE_GRID_SIDE / 2U)) {
    map_row = (map_row + 2U) % MAZE_GRID_SIDE;
   }
  }
 }
}
#if APP_ANALOG_INPUTS
static void analog_init(void)
{
 GPIO_InitTypeDef gpio = { .Mode = GPIO_MODE_ANALOG, .Pull = GPIO_NOPULL };
 gpio.Pin = GPIO_PIN_0;
 HAL_GPIO_Init(GPIOA, &gpio); /* ADC1_IN0 button ladder */
 gpio.Pin = GPIO_PIN_2;
 HAL_GPIO_Init(GPIOC, &gpio); /* ADC1_IN12 speed potentiometer */
 __HAL_RCC_ADC1_CLK_ENABLE();
 MODIFY_REG(ADC->CCR, ADC_CCR_ADCPRE, ADC_CCR_ADCPRE_0);
 ADC1->SMPR1 = ADC_SMPR1_SMP12;
 ADC1->SMPR2 = ADC_SMPR2_SMP0;
 ADC1->CR2 = ADC_CR2_ADON;
}

static uint8_t analog_read(uint8_t channel, uint16_t *value)
{
 ADC1->SQR3 = channel;
 ADC1->CR2 |= ADC_CR2_SWSTART;
 const uint32_t started = DWT->CYCCNT;
 while ((ADC1->SR & ADC_SR_EOC) == 0U) {
  if (elapsed_us(started) >= 100U) {
   ADC1->CR2 = 0U;
   ADC1->CR2 = ADC_CR2_ADON;
   return 0U;
  }
 }
 *value = (uint16_t)ADC1->DR;
 return 1U;
}

static void analog_poll(uint32_t now)
{
 static uint32_t sampled;
 static uint8_t previous, state, repeats;
 if (now - sampled < 20U) {
  return;
 }
 sampled = now;
 uint16_t ladder, potentiometer;
 if (analog_read(12U, &potentiometer)) {
  AppDay4_SetSpeedLimit(NAV_DRIVE_MIN_MM_S / 1000.0f +
                       (NAV_DRIVE_MAX_MM_S - NAV_DRIVE_MIN_MM_S) / 1000.0f *
                       (float)potentiometer / 4095.0f);
 }
 if (!analog_read(0U, &ladder)) {
  return;
 }
 /* 12-bit ladder with idle pulled to 3.3 V. Verify these windows on the board. */
 const uint8_t pressed = ladder < 450U ? 1U : ladder < 1450U ? 2U :
                         ladder < 2550U ? 3U : 0U;
 if (pressed != previous) {
  previous = pressed;
  repeats = 1U;
 } else if (repeats < 3U && ++repeats == 3U && pressed != state) {
  state = pressed;
  if (state != 0U) {
   const AppNavCommand command = {
    .type = state == 1U ? APP_NAV_STOP : state == 2U ? APP_NAV_START : APP_NAV_RETURN
   };
   (void)AppDay4_PostCommand(&command);
  }
 }
}
#endif

void App_Init(void){
 CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
#if APP_ANALOG_INPUTS
 analog_init();
#endif
 huart3.Init.BaudRate=APP_BT_BAUD;if(HAL_UART_Init(&huart3)!=HAL_OK)Error_Handler();
 huart2.Init.BaudRate=APP_USB_BAUD;if(HAL_UART_Init(&huart2)!=HAL_OK)Error_Handler();
 tx_uart=APP_USB_TELEMETRY?&huart2:&huart3;
 if(HAL_UART_Receive_IT(tx_uart,&command_rx_byte,1)!=HAL_OK)Error_Handler();
 /* APB1 timer clock = 2*PCLK1 when prescaler is not 1. */
 uint32_t clk=HAL_RCC_GetPCLK1Freq();if((RCC->CFGR&RCC_CFGR_PPRE1)!=0)clk*=2;
 htim6.Init.Prescaler=clk/10000U-1;htim6.Init.Period=10000U/APP_IMU_HZ-1;
 if(HAL_TIM_Base_Init(&htim6)!=HAL_OK || HAL_TIM_Base_Start_IT(&htim6)!=HAL_OK)Error_Handler();
 lidar_next_ms=HAL_GetTick()+500U;imu_next_ms=HAL_GetTick()+100U;
}
void App_LidarTaskStep(uint8_t has_block,uint32_t sequence,uint8_t half){
 if(has_block)lidar_process(sequence,half);
 lidar_control(HAL_GetTick());
}
void App_ImuTaskStep(void){
 imu_poll(HAL_GetTick());
}
uint8_t App_BluetoothIsLive(void)
{
 return host_seen && !bt_rx_fault && !tx_fault && HAL_GetTick() - host_last_ms <= APP_HOST_TIMEOUT_MS;
}

void App_CommTaskStep(void)
{
 if (bt_rx_fault) {
  const uint32_t saved = lock();
  bt_rx_tail = bt_rx_head;
  bt_rx_fault = 0U;
  command_line_length = 0U;
  command_discard = 1U;
  host_seen = 0U;
  unlock(saved);
 }
 for (unsigned read = 0; read < BT_RX_SIZE && bt_rx_tail != bt_rx_head; ++read) {
  const uint8_t byte = bt_rx[bt_rx_tail];
  bt_rx_tail = (uint8_t)((bt_rx_tail + 1U) % BT_RX_SIZE);
  if (byte == '\n') {
   if (!command_discard) {
    parse_bt_line(command_line, command_line_length);
   }
   command_line_length = command_discard = 0U;
  } else if (command_line_length < sizeof(command_line) && !command_discard) {
   command_line[command_line_length++] = (char)byte;
  } else {
   command_discard = 1U;
  }
 }
 uint32_t now = HAL_GetTick();
 tx_poll(now);
 telemetry_poll(now);
#if APP_ANALOG_INPUTS
 analog_poll(now);
#endif
 static uint32_t led_ms;
 if (now - led_ms >= (calibrated ? 500U : 100U)) {
  led_ms = now;
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
 }
}
void App_GetBluetoothDiagnostics(uint32_t *rx_bytes,uint32_t *valid_commands){
 uint32_t p=lock();
 if(rx_bytes)*rx_bytes=bt_rx_bytes;
 if(valid_commands)*valid_commands=bt_valid_commands;
 unlock(p);
}
void App_GetNavigationHeading(float *heading_rad,uint8_t *fresh){
 uint32_t p=lock();
 if(heading_rad)*heading_rad=Nav_DegreesToRadians(heading);
 if(fresh)*fresh=(calibrated&&imu_online&&(HAL_GetTick()-imu_last_sample_ms<50U))?1U:0U;
 unlock(p);
}
static uint8_t parse_mm(const char *line,uint8_t length,uint8_t *index,int32_t *out){
 uint8_t i=*index;int32_t sign=1;uint32_t whole=0,fraction=0;uint8_t digits=0;
 if(i<length&&(line[i]=='-'||line[i]=='+')){if(line[i++]=='-')sign=-1;}
 uint8_t whole_digits=0;
 while(i<length&&line[i]>='0'&&line[i]<='9'){
  const uint32_t digit = (uint32_t)(line[i++] - '0');
  if (whole > ((uint32_t)INT32_MAX / 1000U - digit) / 10U) return 0U;
  ++whole_digits;
  whole=whole*10U+digit;
 }
 if(whole_digits==0U)return 0U;
 if(i<length&&line[i]=='.'){
  i++;
  while(i<length&&line[i]>='0'&&line[i]<='9'){
   if(++digits>3U)return 0U;
   fraction=fraction*10U+(uint32_t)(line[i++]-'0');
  }
  if(digits==0U)return 0U;
  while(digits++<3U)fraction*=10U;
 }
 if(whole*1000U+fraction>(uint32_t)INT32_MAX)return 0U;
 *out=sign*(int32_t)(whole*1000U+fraction);
 *index=i;
 return 1U;
}
static uint8_t parse_field(const char *line, uint8_t length, uint8_t *index,
                           int32_t *out)
{
 return *index < length && line[(*index)++] == ',' &&
        parse_mm(line, length, index, out);
}

static void parse_bt_line(const char *line, uint8_t length)
{
 if (length != 0U && line[length - 1U] == '\r') {
  --length;
 }
 AppNavCommand command = {0};
 const uint8_t view = length == 4U && memcmp(line, "VIEW", 4U) == 0;
 if (view || (length == 2U && memcmp(line, "GO", 2U) == 0)) {
  extended_telemetry = view;
  host_last_ms = HAL_GetTick();
  host_seen = 1U;
  ++bt_valid_commands;
  return;
 }
 if (length == 4U && memcmp(line, "STOP", 4U) == 0) {
  command.type = APP_NAV_STOP;
 } else if (length == 4U && memcmp(line, "ZERO", 4U) == 0) {
  command.type = APP_NAV_ZERO;
 } else if (length == 5U && memcmp(line, "START", 5U) == 0) {
  command.type = APP_NAV_START;
 } else if (length == 6U && memcmp(line, "RETURN", 6U) == 0) {
  command.type = APP_NAV_RETURN;
 } else if (length > 6U && memcmp(line, "LIDAR,", 6U) == 0) {
  uint8_t index = 6U;
  int32_t yaw_mdeg;
  if (!parse_mm(line, length, &index, &yaw_mdeg) || index != length ||
      yaw_mdeg < -180000 || yaw_mdeg > 180000) goto invalid;
  command.type = APP_NAV_LIDAR;
  command.lidar_yaw_cdeg = (int16_t)((yaw_mdeg + (yaw_mdeg >= 0 ? 5 : -5)) / 10);
 } else if (length > 6U && memcmp(line, "DRIVE,", 6U) == 0) {
  uint8_t index = 6U;
  int32_t speed, kp, ki, kd;
  if (!parse_mm(line, length, &index, &speed) ||
      !parse_field(line, length, &index, &kp) ||
      !parse_field(line, length, &index, &ki) ||
      !parse_field(line, length, &index, &kd) || index != length ||
      speed < NAV_DRIVE_MIN_MM_S || speed > NAV_DRIVE_MAX_MM_S ||
      kp < 0 || kp > NAV_DRIVE_MAX_KP_MILLI ||
      ki < 0 || ki > NAV_DRIVE_MAX_KI_MILLI ||
      kd < 0 || kd > NAV_DRIVE_MAX_KD_MILLI) goto invalid;
  command.type = APP_NAV_DRIVE;
  command.drive = (DriveTuning){ (uint16_t)speed, (uint16_t)kp, (uint16_t)ki, (uint16_t)kd };
 } else if (length > 5U && memcmp(line, "NAV,", 4U) == 0) {
  const int32_t directions = line[4] - '0';
  int32_t step_mm, inflation_mm;
  uint8_t index = 5U;
  if (!parse_field(line, length, &index, &step_mm) ||
      !parse_field(line, length, &index, &inflation_mm) || index != length ||
      !Maze_ValidSettings(directions, step_mm, inflation_mm)) goto invalid;
  command.type = APP_NAV_SETTINGS;
  if (inflation_mm > MAZE_INFLATION_FULL_MM) inflation_mm = MAZE_INFLATION_FULL_MM;
  command.settings = (MazeSettings){ (uint16_t)step_mm, (uint16_t)inflation_mm,
                                     (uint8_t)directions };
 } else if (length > 5U && memcmp(line, "GOAL,", 5U) == 0) {
  uint8_t index = 5U;
  if (!parse_mm(line, length, &index, &command.x_mm) ||
      !parse_field(line, length, &index, &command.y_mm) || index != length ||
      !Maze_InArena((float)command.x_mm / 1000.0f, (float)command.y_mm / 1000.0f)) goto invalid;
  command.type = APP_NAV_GOAL;
 } else if (length > 5U && memcmp(line, "GOTO,", 5U) == 0) {
  uint8_t index = 5U;
  if (!parse_mm(line, length, &index, &command.x_mm) ||
      !parse_field(line, length, &index, &command.y_mm) || index != length ||
      command.x_mm < -10000 || command.x_mm > 10000 ||
      command.y_mm < -10000 || command.y_mm > 10000) {
   goto invalid;
  }
  command.type = APP_NAV_GOTO;
 } else if (length > 5U && memcmp(line, "MAZE,", 5U) == 0) {
  uint8_t index = 5U;
  if (!parse_mm(line, length, &index, &command.x_mm) ||
      !parse_field(line, length, &index, &command.y_mm) ||
      !parse_field(line, length, &index, &command.exit_x_mm) ||
      !parse_field(line, length, &index, &command.exit_y_mm)) {
   goto invalid;
  }
  command.heading_rad = NAV_START_HEADING_RAD;
  if (index < length) {
   if (line[index++] != ',') {
    goto invalid;
   }
   const uint8_t direction = length - index;
   if (direction != 2U || (line[index] != '+' && line[index] != '-')) {
    goto invalid;
   }
   const uint8_t positive = line[index] == '+';
   if (line[index + 1U] == 'X') {
    command.heading_rad = positive ? 0.0f : Nav_DegreesToRadians(180.0f);
   } else if (line[index + 1U] == 'Y') {
    command.heading_rad = positive ? NAV_START_HEADING_RAD : -NAV_START_HEADING_RAD;
   } else {
    goto invalid;
   }
  }
  if (!Maze_InArena((float)command.x_mm / 1000.0f, (float)command.y_mm / 1000.0f) ||
      !Maze_InArena((float)command.exit_x_mm / 1000.0f, (float)command.exit_y_mm / 1000.0f) ||
      (command.x_mm == command.exit_x_mm && command.y_mm == command.exit_y_mm)) {
   goto invalid;
  }
  command.type = APP_NAV_MAZE;
 } else {
  goto invalid;
 }
 if (AppDay4_PostCommand(&command)) {
  ++bt_valid_commands;
 }
 return;
invalid:
 AppDay4_ReportCommand(APP_NAV_INVALID, APP_COMMAND_INVALID);
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *h)
{
 if (h->Instance == USART1) {
  lidar_event(0);
 }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
 if (h->Instance == USART1) {
  lidar_event(1);
 } else if (h == tx_uart) {
  ++bt_rx_bytes;
  const uint8_t next = (uint8_t)((bt_rx_head + 1U) % BT_RX_SIZE);
  if (next != bt_rx_tail) {
   bt_rx[bt_rx_head] = command_rx_byte;
   __DMB();
   bt_rx_head = next;
  } else {
   bt_rx_fault = 1U;
  }
  if (HAL_UART_Receive_IT(tx_uart, &command_rx_byte, 1U) != HAL_OK) {
   tx_fault = 1U;
  }
 }
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h){if(h==tx_uart){__DMB();tx_done=1;}}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h){
 uint32_t e=h->ErrorCode;
 if(e&HAL_UART_ERROR_ORE)app_stats.uart_ore++;
 if(e&HAL_UART_ERROR_FE)app_stats.uart_fe++;
 if(e&HAL_UART_ERROR_NE)app_stats.uart_ne++;
 if(e&HAL_UART_ERROR_DMA)app_stats.dma_errors++;
 if(h->Instance==USART1)lidar_error=1;
 if(h==tx_uart)tx_fault=1;
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h){if(h->Instance==TIM6){app_stats.imu_ticks++;imu_due++;if(!AppDay4_ImuSignalFromISR())app_stats.imu_busy_skips++;}}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h)
{
 if (h->Instance != I2C3 || !imu_busy) {
  return;
 }
 __DMB();
 imu_ready = 1U;
 /* Wake the bus owner now so OLED can acquire I2C before the next IMU tick. */
 (void)AppDay4_ImuSignalFromISR();
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h)
{
 if (h->Instance != I2C3 || !imu_busy) {
  return;
 }
 app_stats.imu_errors++;
 if (h->ErrorCode & HAL_I2C_ERROR_AF) {
  app_stats.i2c_nack++;
 }
 if (h->ErrorCode & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO)) {
  app_stats.i2c_bus_errors++;
 }
 imu_fault = 1U;
 (void)AppDay4_ImuSignalFromISR();
}
