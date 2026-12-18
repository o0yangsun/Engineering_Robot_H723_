/**
  ******************************************************************************
  * @file    transmission_task.c
  * @author  Liu JiaJun(187353224@qq.com) and RockZhang(2431952330@qq.com)
  * @version V2.0.0
  * @date    2025-10-16
  * @brief   机器人算法任务线程，处理复杂算法，避免在其他线程中计算造成阻塞
  ******************************************************************************
  * @attention
  *
  * 本代码遵循GPLv3开源协议，仅供学习交流使用
  * 未经许可不得用于商业用途
  *
  ******************************************************************************
  */
#include "transmission_task.h"
#include "cmsis_os.h"
#include "drv_dwt.h"
#include "msg_freertos.h"
#include "robot_task.h"
#include "usbd_cdc_if.h"
#include "cmd_task.h"

/* 2026-10-08: 60 -> 80。
 *   原值 60 对当前 0x20 帧(4+51+2 = 57)只剩 3 字节余量;
 *   本批要给上行数据段加夹爪位置+夹爪力矩共 8 字节, 帧长变 65;
 *   用 60 会越界写(usb_txbuffer 是同文件级 static, 越界会踩到 Rx_data/Data_len 等,
 *   症状是上行正常、下行解析偶发错乱, 极难查)。留到 80 给后续扩展余量。 */
#define MAX_USB_BUF_LEN     80
#define HEAD_BUF_LEN        4       // 帧头长度（0-3字节:帧头0xFF、地址、命名ID、数据长度）
#define CRC_BUF_LEN         2       // 帧头长度（0-3字节:帧头0xFF、地址、命名ID、数据长度）

#define USB_INS_DATA_LEN    36      // 数据部分长度（9个int32_t）
#define INS_BUF_LEN         (USB_INS_DATA_LEN+HEAD_BUF_LEN+CRC_BUF_LEN)      // 总长度：4(帧头)+36(数据)+2(校验)

#define USB_CMD_CHASSIS_DATA_LEN    12      // 数据部分长度（3个int32_t）
#define CMD_CHASSIS_BUF_LEN         (USB_CMD_CHASSIS_DATA_LEN+HEAD_BUF_LEN+CRC_BUF_LEN)      // 总长度：4(帧头)+12(数据)+2(校验)

#define USB_ARM_JOINTS_DATA_LEN    59      /* 数据部分长度
     * 2026-10-09: 51 -> 59。原 51 = 6*4(位置) + 6*4(速度) + 3(夹爪状态/常量1/auto)。
     * 本批追加【夹爪实测位置 + 夹爪实测力矩】共 8 字节(2 个 int32)，
     * 追加在数据段【末尾】(偏移 51..58)，原有字段偏移一律不变。
     * 帧长 4+59+2 = 65 <= MAX_USB_BUF_LEN(80)。
     * 注意：PC 侧 kernel 已同步改为【固定 6 关节 + 显式偏移 + 长度白名单】，
     * 旧的 (dlen-3)//8 反推法在 dlen=59 时会算成 7 关节 -> 必须两侧同批更新。 */
#define USB_ARM_JOINTS_GRIPPER_DATA_LEN    8
#define USB_ARM_JOINTS_POS_DATA_LEN    24
#define USB_ARM_JOINTS_VEL_DATA_LEN    24

/* 0x21 下行数据段长度: 6*4(目标角) + 1(夹爪力矩指令) + 1(control_state) + 1(process_state) = 27 */
#define USB_ARM_CMD_DATA_LEN    27
#define ARM_JOINTS_BUF_LEN         (USB_ARM_JOINTS_DATA_LEN+HEAD_BUF_LEN+CRC_BUF_LEN)      // 总长度：4(帧头)+59(数据)+2(校验)

#define USB_VOICE_CONTROL_LEN    24
#define VOICE_CONTROL_BUF_LEN         (HEAD_BUF_LEN+USB_VOICE_CONTROL_LEN+CRC_BUF_LEN)      // ??????4(??)+24(????)+2(У??)

#define HEADER_SOF 0xFF

/* -------------------------------- 线程间通讯Topics相关 ------------------------------- */
static struct ins_msg transmission_subscribe_ins_data;
static struct cmd_chassis_msg receive_pc_cmd_chassis_data;
static struct pc_cmd_arm_msg receive_pc_cmd_arm_msg_data;
static struct pc_cmd_voice_control_msg receive_pc_cmd_voice_control_data;
static dm_arm_feedback_msg_t transmission_subscribe_arm_feedback_data;

static uint16_t receive_pc_keyboard_data;
static publisher_t *pc_cmd_arm_topic_publish;
static publisher_t *pc_cmd_chassis_topic_publish;
static publisher_t *pc_cmd_voice_control_publisher;
static publisher_t *nuc_keyboard_publisher;
static subscriber_t *subscribe_ins_topic;
static subscriber_t *subscribe_cmd_chassis_topic;
static subscriber_t *subscribe_arm_feedback_topic;

static uint8_t usb_txbuffer[MAX_USB_BUF_LEN] = {0};

extern uint8_t USB_Received_Data[APP_RX_DATA_SIZE]; /* task-owned complete-frame scratch */
extern uint32_t USB_Received_Len;

/* USB CDC packet stream is assembled in task context; the ISR only enqueues packets. */
typedef struct
{
    uint8_t bytes[65]; /* 4-byte header + max 59-byte payload + 2 checksums */
    uint16_t used;
    uint32_t first_tick_ms;
} pc_rx_stream_t;
static pc_rx_stream_t pc_rx_stream;
static uint32_t pc_rx_stream_epoch = 0u;


static uint8_t Rx_data[64];
static uint8_t Data_len = 0;
static uint32_t num_count = 0;
static uint32_t sum_check = 0;
static uint32_t addr_check = 0;

/* 0x21 长度不符被拒的次数(正常应恒为 0), 供 GDB/RTT 观察 */
uint32_t arm_cmd_len_bad_cnt = 0;


static void transmission_topic_pub_init(void);
static void transmission_topic_sub_init(void);
static void transmission_topic_pub_push(void);
static void transmission_topic_sub_pull(void);

/* -------------------------------- 线程间通讯Topics相关 ------------------------------- */
/* -------------------------------- 调试监测线程相关 --------------------------------- */
static uint32_t transmission_task_dwt = 0;   // 毫秒监测
static float transmission_task_dt = 0;       // 线程实际运行时间dt
static float transmission_task_delta = 0;    // 监测线程运行时间
static float transmission_task_start_dt = 0; // 监测线程开始时间
/* -------------------------------- 调试监测线程相关 --------------------------------- */

void InsDataPack(void);
void CmdChassisDataPack(void);
void set_data(uint8_t rx_byte);
void UnpackPCData(void);
void ArmJointDataPack(void);
static void pc_rx_stream_reset(void);
static void pc_rx_stream_feed(const usb_cdc_rx_event_t *event);

/* -------------------------------- 线程入口 ------------------------------- */
void TransmissionTask_Entry(void const * argument)
{
/* -------------------------------- 外设初始化段落 ------------------------------- */

/* -------------------------------- 外设初始化段落 ------------------------------- */

/* -------------------------------- 线程间Topics初始化 ------------------------------- */
    transmission_topic_sub_init();
    transmission_topic_pub_init();
/* -------------------------------- 线程间Topics初始化 ------------------------------- */
/* -------------------------------- 调试监测线程调度 --------------------------------- */
    transmission_task_dt = dwt_get_delta(&transmission_task_dwt);
    transmission_task_start_dt = dwt_get_time_ms();
/* -------------------------------- 调试监测线程调度 --------------------------------- */
    for(;;)
    {
/* -------------------------------- 调试监测线程调度 --------------------------------- */
        transmission_task_delta = dwt_get_time_ms() - transmission_task_start_dt;
        transmission_task_start_dt = dwt_get_time_ms();
        transmission_task_dt = dwt_get_delta(&transmission_task_dwt);
/* -------------------------------- 调试监测线程调度 --------------------------------- */

/* -------------------------------- 线程订阅Topics信息 ------------------------------- */
        transmission_topic_sub_pull();
/* -------------------------------- 线程订阅Topics信息 ------------------------------- */

/* -------------------------------- 线程代码编写段落 ------------------------------- */
        /* Consume a bounded SPSC queue. A reset/overflow flushes queued bytes and
         * partial-frame state, but deliberately leaves the last valid command intact. */
        uint32_t rx_epoch = 0u;
        const uint8_t rx_fault = USBD_CDC_RxTakeFault(&rx_epoch);
        if (rx_fault != 0u || rx_epoch != pc_rx_stream_epoch)
        {
            pc_rx_stream_reset();
            pc_rx_stream_epoch = rx_epoch;
        }

        usb_cdc_rx_event_t rx_event;
        while (USBD_CDC_RxReceive(&rx_event) != 0u)
        {
            /* Fence a reset/overflow that races the pop. Keep the critical
             * section limited to one <=64-byte event and its frame dispatch. */
            taskENTER_CRITICAL();
            uint32_t event_epoch = 0u;
            const uint8_t event_fault = USBD_CDC_RxTakeFault(&event_epoch);
            if (event_fault != 0u || event_epoch != pc_rx_stream_epoch)
            {
                pc_rx_stream_reset();
                pc_rx_stream_epoch = event_epoch;
            }
            if (rx_event.epoch == pc_rx_stream_epoch)
            {
                pc_rx_stream_feed(&rx_event);
            }
            taskEXIT_CRITICAL();
        }
/* --------------------------------在此处添加要发给上位机的打包函数 --------------------------------- */
        //InsDataPack();
        //vTaskDelay(1);
        ArmJointDataPack();//发给上位机
        vTaskDelay(1);
/* --------------------------------在此处添加要发给上位机的打包函数 --------------------------------- */

/* -------------------------------- 线程代码编写段落 ------------------------------------------------------- */

/* -------------------------------- 线程发布Topics信息 ------------------------------- */
        transmission_topic_pub_push();
/* -------------------------------- 线程发布Topics信息 ------------------------------- */
        vTaskDelay(18);
    }
}
/* -------------------------------- 线程结束 ------------------------------- */

static void pc_rx_stream_reset(void)
{
    pc_rx_stream.used = 0u;
    pc_rx_stream.first_tick_ms = 0u;
}

/* Feed USB CDC OUT packets as a byte stream. Complete frames are passed to the
 * existing checksum/ID parser, preserving its command semantics. */
static void pc_rx_stream_feed(const usb_cdc_rx_event_t *event)
{
    if (event == NULL || event->len == 0u || event->len > USB_CDC_RX_PACKET_SIZE)
        return;

    for (uint16_t i = 0u; i < event->len; ++i)
    {
        const uint8_t byte = event->data[i];

        if (pc_rx_stream.used == 0u)
        {
            if (byte == HEADER_SOF)
            {
                pc_rx_stream.bytes[0] = byte;
                pc_rx_stream.used = 1u;
                pc_rx_stream.first_tick_ms = event->tick_ms;
            }
            continue;
        }

        if (pc_rx_stream.used == 1u)
        {
            if (byte == 0x05u)
            {
                pc_rx_stream.bytes[pc_rx_stream.used++] = byte;
            }
            else if (byte == HEADER_SOF)
            {
                pc_rx_stream.bytes[0] = byte;
                pc_rx_stream.used = 1u;
                pc_rx_stream.first_tick_ms = event->tick_ms;
            }
            else
            {
                pc_rx_stream_reset();
            }
            continue;
        }

        if (pc_rx_stream.used < HEAD_BUF_LEN)
        {
            pc_rx_stream.bytes[pc_rx_stream.used++] = byte;
            continue;
        }

        const uint16_t frame_len =
            (uint16_t)pc_rx_stream.bytes[3] + HEAD_BUF_LEN + CRC_BUF_LEN;
        if (frame_len > sizeof(pc_rx_stream.bytes))
        {
            pc_rx_stream_reset();
            if (byte == HEADER_SOF)
            {
                pc_rx_stream.bytes[0] = byte;
                pc_rx_stream.used = 1u;
                pc_rx_stream.first_tick_ms = event->tick_ms;
            }
            continue;
        }

        pc_rx_stream.bytes[pc_rx_stream.used++] = byte;
        if (pc_rx_stream.used == frame_len)
        {
            memcpy(USB_Received_Data, pc_rx_stream.bytes, frame_len);
            USB_Received_Len = frame_len;
            UnpackPCData();
            USB_Received_Len = 0u;
            pc_rx_stream_reset();
        }
    }
}

/* -------------------------------- 线程间通讯Topics相关 ------------------------------- */
static void transmission_topic_pub_init(void)
{
    pc_cmd_chassis_topic_publish = pub_register("pc_cmd_chassis",sizeof(struct cmd_chassis_msg));
    pc_cmd_arm_topic_publish = pub_register("pc_cmd_arm_pub",sizeof(struct pc_cmd_arm_msg));
    pc_cmd_voice_control_publisher =pub_register("voice_control_pub",sizeof(struct pc_cmd_voice_control_msg));
    nuc_keyboard_publisher =pub_register("nuc_keyboard_data",sizeof(uint16_t));
}

static void transmission_topic_sub_init(void)
{
    subscribe_ins_topic = sub_register("ins_pub", sizeof(struct ins_msg));
    subscribe_cmd_chassis_topic = sub_register("cmd_ch_pub", sizeof(struct cmd_chassis_msg));
    subscribe_arm_feedback_topic = sub_register("dm_arm_feedback_pub", sizeof(dm_arm_feedback_msg_t));
}

void uppack_pc_cmd_chassis_data(void)
{
    receive_pc_cmd_chassis_data.vx = (float)((Rx_data[4] << 0) |  // byte3占 31-24位
                                             (Rx_data[5] << 8) |  // byte2占 23-16位
                                             (Rx_data[6] << 16)  |  // byte1占 15-8位
                                             (Rx_data[7] << 24)) / 10000.0f;    // byte0占 7-0位
    receive_pc_cmd_chassis_data.vy = (float)((Rx_data[8] << 0) |  // byte3占 31-24位
                                             (Rx_data[9] << 8) |  // byte2占 23-16位
                                             (Rx_data[10] << 16)  |  // byte1占 15-8位
                                             (Rx_data[11] << 24)) / 10000.0f;    // byte0占 7-0位
    receive_pc_cmd_chassis_data.vw = (float)((Rx_data[24] << 0) |  // byte3占 31-24位
                                             (Rx_data[25] << 8) |  // byte2占 23-16位
                                             (Rx_data[26] << 16)  |  // byte1占 15-8位
                                             (Rx_data[27] << 24)) / 10000.0f;    // byte0占 7-0位
}

void uppack_keyboard_data(void)
{
    receive_pc_keyboard_data = (uint16_t)((Rx_data[4] << 0) | (Rx_data[5] << 8) );  // byte3占 31-24位

}

/* Assemble in unsigned arithmetic; convert without out-of-range signed casts. */
static int32_t arm_read_i32_le(const uint8_t *p)
{
    const uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return u <= INT32_MAX ? (int32_t)u : -1 - (int32_t)(UINT32_MAX - u);
}

void uppack_pc_cmd_arm_data(void)
{
    for (uint8_t i = 0; i < 6; ++i)
    {
        receive_pc_cmd_arm_msg_data.joint_pos[i] = (float)arm_read_i32_le(&Rx_data[4 + 4 * i]) / 10000.0f;
    }
    /* 2026-10-09: 改成【有符号】读取 —— 夹爪字段现在是归一化力矩指令 -100..+100。
     *   必须显式转 int8_t: 直接写 Rx_data[28] 是 uint8_t, 200 会读成 +200 而不是 -56。 */
    receive_pc_cmd_arm_msg_data.gripper_torque_cmd = (int8_t)Rx_data[28];
    receive_pc_cmd_arm_msg_data.control_state = (Rx_data[29] << 0);
    receive_pc_cmd_arm_msg_data.pc_ctrl_process_state = (int8_t)(Rx_data[30] << 0);
}


void uppack_pc_cmd_voice_control(void)
{
    receive_pc_cmd_voice_control_data.vx = (float)((Rx_data[4] << 0) |  // byte3占 31-24位
                                                   (Rx_data[5] << 8) |  // byte2占 23-16位
                                                   (Rx_data[6] << 16)  |  // byte1占 15-8位
                                                   (Rx_data[7] << 24)) / 10000.0f;    // byte0占 7-0位
    receive_pc_cmd_voice_control_data.vy = (float)((Rx_data[8] << 0) |  // byte3? 31-24λ
                                                   (Rx_data[9] << 8) |  // byte2? 23-16λ
                                                   (Rx_data[10] << 16)  |  // byte1? 15-8λ
                                                   (Rx_data[11] << 24)) / 10000.0f;    // byte0? 7-0λ
    receive_pc_cmd_voice_control_data.vw = (float)((Rx_data[24] << 0) |  // byte3? 31-24λ
                                                   (Rx_data[25] << 8) |  // byte2? 23-16λ
                                                   (Rx_data[26] << 16)  |  // byte1? 15-8λ
                                                   (Rx_data[27] << 24)) / 10000.0f;    // byte0? 7-0λ
}
static void transmission_topic_pub_push(void)
{
    pub_push_msg(pc_cmd_chassis_topic_publish,&receive_pc_cmd_chassis_data);
    pub_push_msg(pc_cmd_arm_topic_publish,&receive_pc_cmd_arm_msg_data);
    pub_push_msg(pc_cmd_voice_control_publisher,&receive_pc_cmd_voice_control_data);
    pub_push_msg(nuc_keyboard_publisher,&receive_pc_keyboard_data);
}

static void transmission_topic_sub_pull(void)
{
    sub_get_msg(subscribe_ins_topic, &transmission_subscribe_ins_data);
    sub_get_msg(subscribe_arm_feedback_topic, &transmission_subscribe_arm_feedback_data);
}


/* -------------------------------- 线程间通讯Topics相关 ------------------------------- */

/* -------------------------------- 线程间通讯数据包相关 ------------------------------- */

void InsDataPack()//目前上位机用不到下位机陀螺仪
{
    // 初始化缓冲区，避免脏数据
    memset(usb_txbuffer, 0, MAX_USB_BUF_LEN);

    // 填充帧头信息
    usb_txbuffer[0] = 0xFF;  // 帧头
    usb_txbuffer[1] = 0x05;  // 地址
    usb_txbuffer[2] = 0x13;  // 命名ID
    usb_txbuffer[3] = USB_INS_DATA_LEN;  // 数据长度

    const float scale = 10000.0f;
    int32_t chassis_imu_eul_yaw = (int32_t)(transmission_subscribe_ins_data.yaw * scale);
    int32_t chassis_imu_eul_pitch = (int32_t)(transmission_subscribe_ins_data.pitch * scale);
    int32_t chassis_imu_eul_roll = (int32_t)(transmission_subscribe_ins_data.roll * scale);
    int32_t chassis_imu_angle_x = (int32_t)(transmission_subscribe_ins_data.gyro[0] * scale);
    int32_t chassis_imu_angle_y = (int32_t)(transmission_subscribe_ins_data.gyro[1] * scale);
    int32_t chassis_imu_angle_z = (int32_t)(transmission_subscribe_ins_data.gyro[2] * scale);
    int32_t chassis_imu_accel_x = (int32_t)(transmission_subscribe_ins_data.accel[0] * scale);
    int32_t chassis_imu_accel_y = (int32_t)(transmission_subscribe_ins_data.accel[1] * scale);
    int32_t chassis_imu_accel_z = (int32_t)(transmission_subscribe_ins_data.accel[2] * scale);

    uint32_t offset = HEAD_BUF_LEN;  // 从帧头后开始
    memcpy(&usb_txbuffer[offset], &chassis_imu_eul_yaw, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_eul_pitch, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_eul_roll, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_angle_x, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_angle_y, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_angle_z, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_accel_x, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_accel_y, sizeof(int32_t)); offset += sizeof(int32_t);
    memcpy(&usb_txbuffer[offset], &chassis_imu_accel_z, sizeof(int32_t)); offset += sizeof(int32_t);

    // 计算校验码（覆盖0到最后一个数据字节）
    sum_check = 0;
    addr_check = 0;
    for (int i = 0; i < (HEAD_BUF_LEN + USB_INS_DATA_LEN); i++) {
        sum_check += usb_txbuffer[i];
        addr_check += sum_check;
    }
    usb_txbuffer[offset++] = sum_check & 0xFF;
    usb_txbuffer[offset] = addr_check & 0xFF;

    // 发送数据，检查返回值确保发送成功
    if (CDC_Transmit_HS(usb_txbuffer, INS_BUF_LEN) != USBD_OK) {
    }
}





void UnpackPCData(void)
{
    uint8_t rx_data_state = STEP_HEADER_SOF;
    Data_len = 0;
    sum_check = 0;
    addr_check = 0;
    memset(Rx_data, 0, sizeof(Rx_data));

    for (num_count = 0; num_count < USB_Received_Len; num_count++)
    {
        uint8_t curr_byte = USB_Received_Data[num_count];

        if (curr_byte == HEADER_SOF && rx_data_state == STEP_HEADER_SOF) // 等待帧头
        {
            set_data(curr_byte);
            rx_data_state = STEP_ADDRESS;
        }
        else if (curr_byte == 0x05 && rx_data_state == STEP_ADDRESS) // 等待地址//工程车固定ID号为0x05
        {
            set_data(curr_byte);
            rx_data_state = STEP_ID;
        }
        else if (rx_data_state == STEP_ID)
        {
            set_data(curr_byte);
            rx_data_state = STEP_LEN;
        }
        else if (rx_data_state == STEP_LEN)
        {
            if (Data_len == 3)//前三个帧头数量无误
            {
                set_data(curr_byte);
            }
            else
            {
                // 已接收数据字节数 = 总接收字节数 - 帧头长度（4字节）
                if ((Data_len - HEAD_BUF_LEN) <= Rx_data[3])//Rx_data[3]为数据包的长度
                {
                    set_data(curr_byte);
                }
                // 数据段接收完成，进入校验阶段
                if ((Data_len - HEAD_BUF_LEN) == Rx_data[3])
                {
                    rx_data_state = STEP_DATA;
                }
            }
            if (Data_len >= sizeof(Rx_data))//接收到的数据长度异常,抛弃
            {
                rx_data_state = STEP_HEADER_SOF;
                Data_len = 0;
                sum_check = 0;
                addr_check = 0;
            }
        }
        else if (rx_data_state == STEP_DATA) // 校验sum_check
        {
            if ((sum_check & 0xFF) == curr_byte)
            {
                rx_data_state = STEP_SC;
            }
            else
            {
                rx_data_state = STEP_HEADER_SOF;
                Data_len = 0;
                sum_check = 0;
                addr_check = 0;
            }
        }
        else if (rx_data_state == STEP_SC) // 校验addr_check
        {
            if ((addr_check & 0xFF) == curr_byte)
            {
                rx_data_state = STEP_HEADER_SOF;//数据校验成功，reset相关变量
                Data_len = 0;
                sum_check = 0;
                addr_check = 0;

/* --------------------------------在此处添加要从上位机接收的id以及解包函数 --------------------------------- */

                if(Rx_data[2] == 0x12)//导航数据包
                {
                    uppack_pc_cmd_chassis_data();
                }
                else if(Rx_data[2] == 0x14)//键盘数据包
                {
                    uppack_keyboard_data();
                }
                else if(Rx_data[2] == 0x21)//机械臂数据包
                {
                    /* 2026-10-09 长度校验: Rx_data[3] 是发送方自报的 LEN, 必须与固件期望一致。
                     *   动机: uppack_pc_cmd_arm_data() 用【固定下标 4..30】解析, 长度不符时
                     *   会读到 Rx_data 里【上一帧的残留字节】(memset 每次 UnpackPCData 只做一次),
                     *   静默把垃圾当成夹爪力矩指令 —— 无报错、无计数、极难查。
                     *   现在长度不等于 USB_ARM_CMD_DATA_LEN 直接拒收并计数;
                     *   将来若把夹爪并入第 7 个 int32(LEN=31), 请同步改那个宏。
                     *   用【精确等于】而不是【不小于】: 否则新帧会被放行却按旧偏移解析。 */
                    if (Rx_data[3] != USB_ARM_CMD_DATA_LEN)
                    {
                        arm_cmd_len_bad_cnt++;
                    }
                    else
                    {
                        uppack_pc_cmd_arm_data();
                    }
                }
                else if(Rx_data[2] == 0x38)
                {
                    uppack_pc_cmd_voice_control();
                }



/* --------------------------------在此处添加要从上位机接收的id以及解包函数 --------------------------------- */

            }
            else
            {
                rx_data_state = STEP_HEADER_SOF;//数据校验失败，reset相关变量
                Data_len = 0;
                sum_check = 0;
                addr_check = 0;
            }
        }
        else
        {
            rx_data_state = STEP_HEADER_SOF;//数据解包失败，reset相关变量
            Data_len = 0;
            sum_check = 0;
            addr_check = 0;
        }
    }
}


void set_data(uint8_t rx_byte)
{
    if (Data_len < sizeof(Rx_data))
    {
        Rx_data[Data_len] = rx_byte;
        Data_len++;
        sum_check += rx_byte;
        addr_check += sum_check;
    }
    else
    {
        Data_len = 0;
        sum_check = 0;
        addr_check = 0;
    }
}



void ArmJointDataPack(void) {
    // 初始化缓冲区，避免脏数据
    memset(usb_txbuffer, 0, MAX_USB_BUF_LEN);

    // 填充帧头信息
    usb_txbuffer[0] = 0xFF;  // 帧头
    usb_txbuffer[1] = 0x05;  // 地址
    usb_txbuffer[2] = 0x20;  // 命名ID
    usb_txbuffer[3] = USB_ARM_JOINTS_DATA_LEN;  // 数据长度

    // 将关节数据填入缓冲区
    for (int i = 0; i < 6; i++) {
        int32_t joint_position = (int32_t) (transmission_subscribe_arm_feedback_data.joint[i].pos_rad * 10000.0f);
        memcpy(&usb_txbuffer[HEAD_BUF_LEN + i * 4], &joint_position, sizeof(int32_t));  // 填充关节位置
    }
    for (int i = 0; i < 6; i++) {
        int32_t joint_velocity = (int32_t) (transmission_subscribe_arm_feedback_data.joint[i].vel_rad_s * 10000.0f);
        memcpy(&usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_POS_DATA_LEN + i * 4], &joint_velocity, sizeof(int32_t));  // 填充关节位置
    }

    // 添加 gripper_state 和 auto_state
    memcpy(&usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_POS_DATA_LEN + USB_ARM_JOINTS_VEL_DATA_LEN ], &transmission_subscribe_arm_feedback_data.gripper_state, sizeof(int8_t));
    usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_POS_DATA_LEN + USB_ARM_JOINTS_VEL_DATA_LEN + sizeof(int8_t) ] = 1; //不为1的话上位机不能初始化成功，所以强制发送0，目前不影响正常车的运动
    memcpy(&usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_POS_DATA_LEN + USB_ARM_JOINTS_VEL_DATA_LEN + 2 * sizeof(int8_t) ], &transmission_subscribe_arm_feedback_data.auto_ctrl_mode, sizeof(int8_t));

    /* 2026-10-09 新增：夹爪实测位置 + 实测力矩（评审 P2-5）。
     *   放在数据段【末尾】(偏移 51 / 55)，原有字段偏移不变。
     *   单位与 1~6 关节一致：位置 rad×10000、力矩 N·m×10000，int32 小端。
     *   用 DATA_LEN - GRIPPER_DATA_LEN 定位，改长度时不会错位。 */
    {
        int32_t gripper_pos_wire = (int32_t)(transmission_subscribe_arm_feedback_data.gripper_pos_rad * 10000.0f);
        int32_t gripper_tor_wire = (int32_t)(transmission_subscribe_arm_feedback_data.gripper_tor_nm * 10000.0f);
        uint8_t *g_base = &usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_DATA_LEN - USB_ARM_JOINTS_GRIPPER_DATA_LEN];
        memcpy(g_base, &gripper_pos_wire, sizeof(int32_t));
        memcpy(g_base + sizeof(int32_t), &gripper_tor_wire, sizeof(int32_t));
    }
    // 计算校验码（覆盖0到最后一个数据字节）
    sum_check = 0;
    addr_check = 0;
    for (int i = 0; i < (HEAD_BUF_LEN + USB_ARM_JOINTS_DATA_LEN); i++) {
        sum_check += usb_txbuffer[i];
        addr_check += sum_check;
    }
    usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_DATA_LEN ] = sum_check & 0xFF;
    usb_txbuffer[HEAD_BUF_LEN + USB_ARM_JOINTS_DATA_LEN + sizeof(int8_t)] = addr_check & 0xFF;

    // 发送数据
    if (CDC_Transmit_HS(usb_txbuffer, ARM_JOINTS_BUF_LEN) != USBD_OK) {
        // 发送失败处理
    }
}


/* -------------------------------- 线程间通讯数据包相关 ------------------------------- */