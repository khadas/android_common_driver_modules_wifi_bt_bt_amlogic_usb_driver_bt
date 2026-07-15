/*
* Copyright (c) 202X Amlogic, Inc. All rights reserved.
*
* This source code is subject to the terms and conditions defined in the
* file 'LICENSE' which is part of this source code package.
*
* Description:
*/
#ifndef __W2_USB_BT_NEW_H__
#define __W2_USB_BT_NEW_H__

typedef struct _rpa_list_t
{
    unsigned char info[40];
    unsigned int used;
} rpa_list_t;

/**
 * \struct amlbt_diag_entry
 * \brief Diagnostic entry structure
 *
 * Represents a single diagnostic log entry.
 */
struct amlbt_diag_entry {
    unsigned char type;                 /**< Entry type */
    unsigned int cmd_w;                 /**< Command write pointer */
    unsigned int cmd_r;                 /**< Command read pointer */
    unsigned int evt_w;                 /**< Event write pointer */
    unsigned int evt_r;                 /**< Event read pointer */
    unsigned char  rev_mon;             /**< Month */
    unsigned char  rev_day;             /**< Day */
    unsigned char  rev_hour;            /**< Hour */
    unsigned char  rev_min;             /**< Minute */
    unsigned char  rev_sec;             /**< Second */
    unsigned short rev_ms;              /**< Millisecond [0-999] */
    unsigned char  mon;                 /**< Month */
    unsigned char  day;                 /**< Day */
    unsigned char  hour;                /**< Hour */
    unsigned char  min;                 /**< Minute */
    unsigned char  sec;                 /**< Second */
    unsigned short ms;                  /**< Millisecond [0-999] */
    unsigned char  opcode;              /**< Opcode */
    unsigned char  info[7];             /**< Additional information */
    unsigned int fw_log_cnt;            /**< Firmware log count */
    unsigned int hci_cmd_cnt;           /**< HCI command count */
    unsigned int rx_queue_len;          /**< Driver rx queue length */
    unsigned int fw_interrupt_cnt;     /**< Firmware interrupt count */
    unsigned int work_cnt;             /**< Data work count */
    unsigned int event_cnt;            /**< Get event count */
} __packed;

/**
 * \struct amlbt_diag_time
 * \brief Diagnostic timestamp structure
 *
 * Represents a timestamp for diagnostic logging purposes.
 * Contains date and time information with millisecond precision.
 */
struct amlbt_diag_time
{
    unsigned char  mon;                 /**< Month */
    unsigned char  day;                 /**< Day */
    unsigned char  hour;                /**< Hour */
    unsigned char  min;                 /**< Minute */
    unsigned char  sec;                 /**< Second */
    unsigned short ms;                  /**< Millisecond [0-999] */
    unsigned int evt_r;
    unsigned int evt_w;
};

/**
 * \struct amlbt_diag_buf
 * \brief Diagnostic buffer structure
 *
 * Contains diagnostic buffer with entries.
 */
struct amlbt_diag_buf
{
    unsigned int count;                 /**< Entry count */
    unsigned int max;                   /**< Maximum entries */
    unsigned char fw_log[516];          /**< Firmware log buffer */
    struct amlbt_diag_entry entries[];  /**< Diagnostic entries */
} __packed;

/**
 * \struct amlbt_diag_remain_buf
 * \brief Diagnostic remaining buffer structure
 *
 * Contains remaining diagnostic buffer with entries.
 */
struct amlbt_diag_remain_buf
{
    unsigned int count;                 /**< Entry count */
    unsigned int max;                   /**< Maximum entries */
    struct amlbt_diag_entry entries[];  /**< Diagnostic entries */
};

/**
 * \struct amlbt_res_diag_t
 * \brief Diagnostic resource structure
 *
 * Contains diagnostic resources and state.
 */
typedef struct
{
    unsigned long fw_log_cnt;           /**< Firmware log count */
    unsigned long cmd_cnt;              /**< Hci command count */
    unsigned long acl_cnt;              /**< Hci acldata count */
    unsigned long fw_interrupt_cnt;     /**< Firmware interrupt count */
    unsigned long work_cnt;             /**< Data work count */
    unsigned long event_cnt;            /**< Get event count */
    spinlock_t diag_queue_lock;
    struct sk_buff_head diag_queue;     /**< Diagnostic queue */
} amlbt_res_diag_t;

typedef struct
{
    struct cdev dev_cdev;
    int         dev_major;
    struct class *dev_class;
    struct device *dev_device;
    struct early_suspend early_suspend;
    unsigned char firmware_start;
    struct completion comp;
    const unsigned char *iccm_buf;
    const unsigned char *dccm_buf;
    const unsigned char *rom_buf;
    unsigned int antenna;
    unsigned int fw_mode;
    unsigned int bt_sink;
    unsigned int pta_enable;
    unsigned int pin_mux;
    unsigned int br_digit_gain;
    unsigned int edr_digit_gain;
    unsigned int fw_log;
    unsigned int driver_log;
    unsigned int factory;
    unsigned int system;
    unsigned int isolation;
    unsigned int rd_state; //read state
    unsigned int project;
    unsigned int manf_cnt;
    unsigned int loop_cnt;
    unsigned int comm_flag;
    unsigned int event_cnt;
    //rx fifo
    gdsl_fifo_t *fw_type_fifo;
    gdsl_fifo_t *fw_evt_fifo;
    gdsl_fifo_t *fw_data_fifo;

    //temp store skb for consistent header & payload process
    spinlock_t rx_queue_lock;
    struct sk_buff_head bt_rx_queue;   /**< Bluetooth RX queue */
    struct sk_buff *current_skb;       /**< Current SKB being processed */
    struct sk_buff *hw_error_skb;      /**< Hardware error SKB */
    unsigned char flush_skb;           /**< Flush SKB flag */

    //tx dr skb
    spinlock_t dr_tx_skb_queue_lock;
    struct sk_buff_head dr_tx_skb_queue;

    //fwlog dr skb
    spinlock_t fwlog_queue_lock;
    struct sk_buff_head fwlog_rx_queue;

    //tx fifo
    gdsl_fifo_t *tx_cmd_fifo;
    gdsl_tx_q_t tx_q[8]; //USB_TX_Q_NUM
    //rc manfdata
    unsigned char new_manfdata[16][16];
    unsigned char old_manfdata[16][16];
    unsigned int manfdata_len;
    //mac addr
    unsigned char mac_addr[6];
    unsigned int sink_mode;
    unsigned int dr_state;
    unsigned char *usb_rx_buf;
    unsigned int usb_rx_len;
    unsigned int credit;
    struct workqueue_struct *write_work_wq;
    struct work_struct write_work;
    unsigned char usb_irq_task_quit;
    wait_queue_head_t rd_wait_queue;
    struct mutex bt_credit_mutex;
    struct mutex bt_debug_mutex;
    //ioctl
    unsigned int recovery_value;
    unsigned int shutdown_value;
    //input dev
    unsigned int input_key;
    struct input_dev *amlbt_input_dev;
    struct device_link *link;
    struct workqueue_struct *resume_wq;
    struct work_struct resume_work;
    //ktimer
    struct hrtimer poll_timer;
    ktime_t ktime;
    u64 wait_start;
    //irq
    int irq;
    int gpio_num;
    struct workqueue_struct *rx_work_wq;
    struct work_struct rx_work;
    //rpa list
    rpa_list_t rpa_list[8];
    amlbt_res_diag_t diag_res;          /**< Diagnostic resources */
} w2_usb_bt_new_t;

int amlbt_w2u_new_init(void);
void amlbt_w2u_new_exit(void);

#endif

