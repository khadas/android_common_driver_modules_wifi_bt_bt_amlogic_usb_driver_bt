/*
* Copyright (c) 202X Amlogic, Inc. All rights reserved.
*
* This source code is subject to the terms and conditions defined in the
* file 'LICENSE' which is part of this source code package.
*
* Description:
*/
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/sched.h>
#include <linux/errno.h>
#include <linux/skbuff.h>
#include <linux/usb.h>
#include <linux/cdev.h>
#include <linux/ioctl.h>
#include <linux/io.h>
#include <linux/compat.h>
#include <linux/firmware.h>
#include <linux/vmalloc.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/reboot.h>
#include <linux/time.h>
#include <linux/ktime.h>
#include <linux/kthread.h>
#include <linux/semaphore.h>
#include <linux/poll.h>
#include <linux/platform_device.h>
#include <linux/hrtimer.h>
#include <linux/wait.h>
#include <linux/spinlock.h>
#include <linux/amlogic/pm.h>
#include <linux/firmware.h>
#include <linux/jiffies.h>
#include <linux/wait.h>
#include <linux/input.h>
#include <linux/version.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(4, 11, 0)
#include <linux/sched/clock.h>
#endif

#include "common.h"
#include "amlbt.h"
#include "w2_usb_bt_new.h"
#include "rc_list.h"
#include "debug_dev.h"

/*------------------------------------------------------------------------------
Event FIFO,   start:0x00514000, end:0x005151fc, length:4604 bytes
    Rx Type FIFO Read Pointer     : 0x00514000  [0,1,2,3]
    HCI Event FIFO Read Pointer   : 0x00514004  [4,5,6,7]
    dummy                         : 0x00514008  [8,9,10,11]
    rx data fifo r reg            : 0x0051400c  [12,13,14,15]
    rx data fifo w reg            : 0x00514010  [16,17,18,19]
    sink mode status              : 0x00514014  [20,21,22,23]
    dummy                         : 0x00514018  [24,25,26,27]
    dummy                         : 0x0051401c  [28,29,30,31]
    Rx Type FIFO Write Pointer    : 0x00514020  [32,33,34,35]
    HCI Event FIFO Write Pointer  : 0x00514024  [36,37,38,39]
    dummy                         : 0x00514028  [40,41,42,43]
    dummy                         : 0x0051402c  [44,45,46,47]
    dummy                         : 0x00514030  [48,49,50,51]
    dummy                         : 0x00514034  [52,53,54,55]
    dummy                         : 0x00514038  [56,57,58,59]
    Rx Type FIFO                  : 0x0051403c  [256 bytes]
    HCI Event FIFO                : 0x0051413c  [2048 bytes]

Tx Queue,     start:0x00508000, end:0x0050a3fc, length:9212 bytes

Register RAM, start:0x00510000, end:0x00510200, length:512 bytes
    HCI Command FIFO Read Pointer : 0x00510000
    HCI Command FIFO Write Pointer: 0x00510004

    Tx Queue Prio Pointer         : 0x00510018
    Tx Queue Acl Handle Pointer   : 0x0051001c
    Tx Queue Status Pointer       : 0x00510020
    Dummy                         : 0x00510024

    Driver Firmware Status Pointer: 0x005101fc

Rx Queue,     start:0x00500000, end:0x00501000, length:4096 bytes

Command FIFO, start:0x00518000, end:0x00519000, length:4096 bytes
---------------------------------------------------------------------------------*/

#define GDSL_TX_Q_MAX           (8)
#define GDSL_TX_Q_USED          (1)
#define GDSL_TX_Q_COMPLETE      (2)
#define GDSL_TX_Q_UNUSED        (0)

#define USB_TX_Q_NUM            (8)
#define USB_TX_Q_LEN            (1032)
#define USB_RX_Q_LEN            (1032)
#define POLL_TOTAL_LEN          (2364)  //2048 + 316 bytes
#define RC_MANFDATA_LEN         (256)

#define HI_USB_RX_Q_ADDR        0x00500000  //length:4096 bytes
#define HI_USB_TX_Q_ADDR        0x00508000  //length:4096 bytes
#define HI_USB_MEM_ADDR         0x00510000  //length:512 bytes
#define HI_USB_EVENT_Q_ADDR     0x00514000  //length:2364 bytes
#define HI_USB_CMD_Q_ADDR       0x00518000  //length:4096 bytes

#define FIFO_FW_RX_TYPE_ADDR    HI_USB_EVENT_Q_ADDR + 0x3c
#define FIFO_FW_RX_TYPE_LEN     (256)
#define FIFO_FW_RX_TYPE_R       HI_USB_EVENT_Q_ADDR
#define FIFO_FW_RX_TYPE_W       HI_USB_EVENT_Q_ADDR + 0x20

#define FIFO_FW_EVT_ADDR        HI_USB_EVENT_Q_ADDR + 0x13c
#define FIFO_FW_EVT_LEN         (2048)
#define FIFO_FW_EVT_R           HI_USB_EVENT_Q_ADDR + 0x04
#define FIFO_FW_EVT_W           HI_USB_EVENT_Q_ADDR + 0x24

#define FIFO_FW_DATA_ADDR       HI_USB_RX_Q_ADDR
#define FIFO_FW_DATA_LEN        (USB_RX_Q_LEN * 4)
#define FIFO_FW_DATA_R          HI_USB_EVENT_Q_ADDR + 0x0c
#define FIFO_FW_DATA_W          HI_USB_EVENT_Q_ADDR + 0x10


#define FIFO_FW_CMD_ADDR        HI_USB_CMD_Q_ADDR
#define FIFO_FW_CMD_LEN         (4096)
#define FIFO_FW_CMD_R           HI_USB_MEM_ADDR
#define FIFO_FW_CMD_W           HI_USB_MEM_ADDR + 0x04

#define TX_Q_ADDR               HI_USB_TX_Q_ADDR
#define TX_Q_PRIO_ADDR          HI_USB_MEM_ADDR + 0x18
#define TX_Q_MAX_PRIO           0xFFFFFFFF
#define DRIVER_FW_STATUS        0x005101fc
#define SRAM_FD_INIT_FLAG       (1 << 1)
#define FIFO_FW_MANFDATA_ADDR   0x514970 //addr 0x514970 usb bulk 16 bit alignment,mandata len 256bit
#define FIFO_FW_MAC_ADDR        0x514a70 //addr 0x514a70 usb bulk 16 bit alignment, mac len 6bit
#define FIFO_FW_RPA_LIST_ADDR   0x514a80 //rpa list addr 0x514a80 usb bulk 16 bit alignment, rpa list len 336bit

enum bt_polling_interval {
    POLLING_LEVEL_1 = 1000000,
    POLLING_LEVEL_2 = 5000000,
    POLLING_LEVEL_3 = 8000000,
};

enum bt_rx_state {
    HCI_RX_TYPE,
    HCI_RX_HEADER,
    HCI_RX_PAYLOAD,
    HCI_RX_FATAL,
};

#define AML_BT_CHAR_DEVICE_NAME          "aml_btusb"
#define AML_BT_CONFIG_NAME               "aml_bt.conf"
#define AML_BT_FIRMWARE_NAME             "w2_bt_fw_usb.bin"
#define AML_BT_REVC_FIRMWARE_NAME        "w2_bt_revC_fw_usb.bin"
#define AML_BT_FIRMWARE_FT_NAME          "w2_bt_fw_usb_test.bin"
#define AML_BT_REVC_FIRMWARE_FT_NAME     "w2_bt_revC_fw_usb_test.bin"

#define ICCM_SIZE   0x40000
#define DCCM_SIZE   0x20000
#define ICCM_ROM_SIZE 256*1024
#define DOWNLOAD_SIZE 4096
#define ICCM_RAM_BASE           (0x000000)
#define DCCM_RAM_BASE           (0xd00000)
#define BT_ICCM_AHB_BASE        0x00300000
#define BT_DCCM_AHB_BASE        0x00400000
#define MAX_DOWNLOAD_RETRY      10
#define DEBUG_DCCM_ADDR         0x40a4f8  //Store information about the firmware crash

#ifndef BIT
#define BIT(_n)  (1 << (_n))
#endif

#define BT_DRV_STATE_SUSPEND_ENTRY     BIT(0)
#define BT_DRV_STATE_SUSPEND           BIT(1)
#define BT_DRV_STATE_RESUME            BIT(2)
#define BT_DRV_STATE_RECOVERY          BIT(3)
#define BT_DRV_STATE_SENDING           BIT(4)
#define BT_DRV_STATE_WAIT_RECOVERY     BIT(5)

enum bt_drv_state
{
    BT_DRV_NONE,
    BT_DRV_CLOSED,
    BT_DRV_SUSPEND_ENTRY,
    BT_DRV_SUSPEND,
    BT_DRV_RESUME_ENTRY,
    BT_DRV_RESUME,
    BT_DRV_WAIT_RECOVERY,
};

#define REG_DEV_RESET           0xf03058
#define REG_FW_MODE             0xf000e0
#define REG_PMU_POWER_CFG       0xf03040
#define REG_RAM_PD_SHUTDWONW_SW 0xf03050
#define REG_FW_PC               0x200034
#define REG_DF_A194             0xf06308

#define BIT_PHY                 1
#define BIT_MAC                 (1 << 1)
#define BIT_CPU                 (1 << 2)
#define BIT_RF_NUM              28
#define BT_SINK_MODE            25

#define CHIP_BT_PMU_REG_BASE               (0xf03000)
#define RG_BT_PMU_A11                             (CHIP_BT_PMU_REG_BASE + 0x2c)
#define RG_BT_PMU_A12                             (CHIP_BT_PMU_REG_BASE + 0x30)
#define RG_BT_PMU_A13                             (CHIP_BT_PMU_REG_BASE + 0x34)
#define RG_BT_PMU_A14                             (CHIP_BT_PMU_REG_BASE + 0x38)
#define RG_BT_PMU_A15                             (CHIP_BT_PMU_REG_BASE + 0x3c)
#define RG_BT_PMU_A16                             (CHIP_BT_PMU_REG_BASE + 0x40)
#define RG_BT_PMU_A17                             (CHIP_BT_PMU_REG_BASE + 0x44)
#define RG_BT_PMU_A18                             (CHIP_BT_PMU_REG_BASE + 0x48)
#define RG_BT_PMU_A20                             (CHIP_BT_PMU_REG_BASE + 0x50)
#define RG_BT_PMU_A22                             (CHIP_BT_PMU_REG_BASE + 0x58)
#define RG_BT_PMU_A30                             (CHIP_BT_PMU_REG_BASE + 0x78)

#define CHIP_INTF_REG_BASE               (0xf00000)
#define RG_AON_A07                                (CHIP_INTF_REG_BASE + 0x1c)
#define RG_AON_A09                                (CHIP_INTF_REG_BASE + 0x24)
#define RG_AON_A15                                (CHIP_INTF_REG_BASE + 0x3c)
#define RG_AON_A16                                (CHIP_INTF_REG_BASE + 0x40)
#define RG_AON_A17                                (CHIP_INTF_REG_BASE + 0x44)
#define RG_AON_A24                                (CHIP_INTF_REG_BASE + 0x60)
#define RG_AON_A30                                (CHIP_INTF_REG_BASE + 0x78)
#define RG_AON_A52                                (CHIP_INTF_REG_BASE + 0xd0)
#define RG_AON_A53                                (CHIP_INTF_REG_BASE + 0xd4)
/*********amlbt_tool*********/
#define RG_AON_A55                                (CHIP_INTF_REG_BASE + 0xdc)
#define RG_AON_A56                                (CHIP_INTF_REG_BASE + 0xe0)
#define RG_AON_A57                                (CHIP_INTF_REG_BASE + 0xe4)
#define RG_AON_A58                                (CHIP_INTF_REG_BASE + 0xe8)
#define RG_AON_A59                                (CHIP_INTF_REG_BASE + 0xec)
#define RG_AON_A60                                (CHIP_INTF_REG_BASE + 0xf0)
#define RG_AON_A61                                (CHIP_INTF_REG_BASE + 0xf4)
#define RG_AON_A62                                (CHIP_INTF_REG_BASE + 0xf8)

// pmu status
#define PMU_PWR_OFF       0x0
#define PMU_PWR_XOSC      0x1
#define PMU_XOSC_WAIT     0x2
#define PMU_XOSC_DPLL     0x3
#define PMU_DPLL_WAIT     0x4
#define PMU_DPLL_ACT      0x5
#define PMU_ACT_MODE      0x6
#define PMU_ACT_SLEEP     0x7
#define PMU_SLEEP_MODE    0x8
#define PMU_SLEEP_WAKE    0x9
#define PMU_WAKE_WAIT     0xa
#define PMU_WAKE_XOSC     0xb

enum wifi_cmd {
    CMD_DOWNLOAD_WIFI = 0xC1,
    CMD_START_WIFI,
    CMD_STOP_WIFI,
    CMD_READ_REG,
    CMD_WRITE_REG,
    CMD_READ_PACKET,
    CMD_WRITE_PACKET,
    CMD_WRITE_SRAM,
    CMD_READ_SRAM,
    CMD_DOWNLOAD_BT,
    CMD_GET_TX_CFM,
    CMD_OTHER_CMD,
    CMD_USB_IRQ
};

#define AML_SIG_CBW             0x43425355
#define AML_XFER_TO_DEVICE      0
#define AML_XFER_TO_HOST        0x80
#define AML_USB_CONTROL_MSG_TIMEOUT 3000

#define WRITE_SRAM_DATA_LEN 477

//dr skb queue
#define QUEUE_SIZE          2048
//wait usb recovery time 10s
#define MAX_TIMEOUT         10000000000

//static struct mutex bt_usb_mutex;
extern struct mutex auc_usb_mutex;

#ifdef CONFIG_AMLOGIC_GX_SUSPEND
extern unsigned int get_resume_method(void);
#endif

//read len
#define TYPE_SIZE               1
#define EVT_HEAD_SIZE           2
#define ACL_HEAD_SIZE           4

#define USB_BEGIN_LOCK() do {\
    mutex_lock(&auc_usb_mutex);\
} while (0)

#define USB_END_LOCK() do {\
    mutex_unlock(&auc_usb_mutex);\
} while (0)


struct crg_msc_cbw {
    unsigned int sig;
    unsigned int tag;
    unsigned int data_len;
    unsigned char flag;
    unsigned char lun;
    unsigned char len;
    unsigned int cdb[4];
    unsigned char resv[481];
}__attribute__ ((packed));

struct aml_bus_state_detect {
  unsigned char bus_err;
  unsigned char is_drv_load_finished;
  unsigned char bus_reset_ongoing;
  unsigned char is_load_by_timer;
  unsigned char is_recy_ongoing;
  struct timer_list timer;
  struct work_struct detect_work;
  int (*insmod_drv)(void);
};

extern struct usb_device *g_udev;
static struct crg_msc_cbw *g_cmd_buf;
extern struct aml_bus_state_detect bus_state_detect;
extern struct aml_pm_type g_wifi_pm;
extern unsigned int g_aml_device_id;

//extern unsigned char aml_wifi_detect_bt_status __attribute__((weak));

static w2_usb_bt_new_t amlbt_dev = {0};
static void amlbt_shutdown_func(void);

static int amlbt_probe(struct platform_device *dev);
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
static int amlbt_remove(struct platform_device *dev);
#else
static void amlbt_remove(struct platform_device *dev);
#endif
static int amlbt_suspend(struct platform_device *dev, pm_message_t state);
static int amlbt_resume(struct platform_device *dev);
static void amlbt_shutdown(struct platform_device *dev);

static int amlbt_open(struct inode *inode, struct file *file);
static int amlbt_close(struct inode *inode, struct file *file);
static ssize_t amlbt_write(struct file *file_p,
                                     const char __user *buf_p,
                                     size_t count,
                                     loff_t *pos_p);
static ssize_t amlbt_read(struct file *file_p,
                                   char __user *buf_p,
                                   size_t count,
                                   loff_t *pos_p);
static unsigned int amlbt_poll(struct file *file, poll_table *wait);
//static int amlbt_submit_poll_urb(w2_usb_bt_new_t *p_bt);

static void amlbt_lateresume(struct early_suspend *h);
static void amlbt_earlysuspend(struct early_suspend *h);
static int amlbt_download_firmware(w2_usb_bt_new_t *p_bt);
static int amlbt_load_firmware(w2_usb_bt_new_t *p_bt);
static int amlbt_load_conf(w2_usb_bt_new_t *p_bt);
static int amlbt_res_init(w2_usb_bt_new_t *p_bt);
static void amlbt_res_deinit(w2_usb_bt_new_t *p_bt);
static long amlbt_ioctl(struct file* filp, unsigned int cmd, unsigned long arg);
#ifdef CONFIG_COMPAT
static long amlbt_compat_ioctl(struct file* filp, unsigned int cmd, unsigned long arg);
#endif
static int amlbt_sw_reset(void);
static int amlbt_tx_enqueue(unsigned int type, unsigned char *buff, unsigned int size, struct sk_buff_head *skb_queue);
static void amlbt_tx_dequeue_func(struct work_struct *work);
static void amlbt_usb_fw_rx_work(struct work_struct *work);
//hrtimer
static enum hrtimer_restart amlbt_hrtime(struct hrtimer *timer);
static int amlbt_hrtimer_start(w2_usb_bt_new_t *p_bt);
static void amlbt_w2u_resume_work(struct work_struct *work);
static void amlbt_event_arbitration_to_host(w2_usb_bt_new_t *p_bt);
static void amlbt_fwlog_add_queue(struct sk_buff *skb, w2_usb_bt_new_t *p_bt);
static void amlbt_intf_diag_add(w2_usb_bt_new_t *p_bt, u8 type, u32 cmd_w, u32 cmd_r,
                                struct sk_buff *skb_tmp, u32 fw_log_cnt, u32 data_cnt);
static void amlbt_intf_skb_time(struct sk_buff *skb, unsigned int len);
static void amlbt_intf_diag_rx_remain_print(w2_usb_bt_new_t *p_bt);

static void amlbt_release(struct device *dev)
{
    return;
}

static struct platform_device amlbt_device =
{
    .name    = "sdio_bt",
    .id      = -1,
    .dev     = {
        .release = &amlbt_release,
    }
};

static struct platform_driver amlbt_driver =
{
    .probe = amlbt_probe,
    .remove = amlbt_remove,
    .suspend = amlbt_suspend,
    .resume = amlbt_resume,
    .shutdown = amlbt_shutdown,

    .driver = {
        .name = "sdio_bt",
        .owner = THIS_MODULE,
    },
};

static const struct file_operations amlbt_fops =
{
    .open       = amlbt_open,
    .release    = amlbt_close,
    .write      = amlbt_write,
    .read      = amlbt_read,
    .unlocked_ioctl = amlbt_ioctl,
#ifdef CONFIG_COMPAT
    .compat_ioctl = amlbt_compat_ioctl,
#endif
    .poll       = amlbt_poll,
    .fasync     = NULL
};

static void auc_build_cbw(struct crg_msc_cbw *cbw_buf,
                               unsigned char dir,
                               unsigned int len,
                               unsigned char cdb1,
                               unsigned int cdb2,
                               unsigned long cdb3,
                               unsigned long cdb4)
{
    cbw_buf->sig = AML_SIG_CBW;
    cbw_buf->tag = 0x5da729a0;
    cbw_buf->data_len = len;
    cbw_buf->flag = dir; //direction
    cbw_buf->len = 16; //command length
    cbw_buf->lun = 0;

    cbw_buf->cdb[0] = cdb1;
    cbw_buf->cdb[1] = cdb2; // read or write addr
    cbw_buf->cdb[2] = (unsigned int)(unsigned long)cdb3;
    cbw_buf->cdb[3] = cdb4; //read or write data length
}

static void auc_build_cbw_add_data(struct crg_msc_cbw *cbw_buf,
                               unsigned char dir,
                               unsigned int len,
                               unsigned char cdb1,
                               unsigned int cdb2,
                               unsigned long cdb3,
                               SYS_TYPE cdb4,unsigned char *data)
{
    cbw_buf->sig = AML_SIG_CBW;
    cbw_buf->tag = 0x5da729a0;
    cbw_buf->data_len = len;
    cbw_buf->flag = dir; //direction
    cbw_buf->len = 16; //command length
    cbw_buf->lun = 0;

    cbw_buf->cdb[0] = cdb1;
    cbw_buf->cdb[1] = cdb2; // read or write addr
    cbw_buf->cdb[2] = (unsigned int)(unsigned long)cdb3;
    cbw_buf->cdb[3] = cdb4; //read or write data length
    memcpy(cbw_buf->resv + 1, (unsigned char *) data, len);
    /*in case call cmd and data mode but fw call cmd+data stage*/
    cbw_buf->resv[479] = cbw_buf->resv[480] = 0xFF;
}

static void get_btwakeup_work(unsigned int key)
{
    switch (key)
    {
        case 0:
        {
            BTI("default value \n");
        }
        break;
        case 1:
        {
            input_event(amlbt_dev.amlbt_input_dev, EV_KEY, KEY_POWER, 1);
            input_sync(amlbt_dev.amlbt_input_dev);
            input_event(amlbt_dev.amlbt_input_dev, EV_KEY, KEY_POWER, 0);
            input_sync(amlbt_dev.amlbt_input_dev);
            amlbt_dev.input_key = 0;
            BTI("%s input power key\n", __func__);
        }
        break;
        case 2:
        {
            input_event(amlbt_dev.amlbt_input_dev, EV_KEY, KEY_NETFLIX, 1);
            input_sync(amlbt_dev.amlbt_input_dev);
            input_event(amlbt_dev.amlbt_input_dev, EV_KEY, KEY_NETFLIX, 0);
            input_sync(amlbt_dev.amlbt_input_dev);
            amlbt_dev.input_key = 0;
            BTI("%s input Netflix key\n", __func__);
        }
        break;
        default:
            BTF("No identification key\n");
        break;
    }
}

static void amlbt_drv_state_set(unsigned int bit)
{
    unsigned int reg_value = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    reg_value = p_bt->dr_state;
    BTD("amlbt_drv_state_set %#x: %#x\n", reg_value, bit);
    reg_value |= bit;
    BTD("amlbt_drv_state_set end %#x: %#x", reg_value, bit);
    p_bt->dr_state = reg_value;
    if (bit == BT_DRV_STATE_RECOVERY)
    {
        if (!p_bt->recovery_value)
        {
            p_bt->recovery_value = BT_DRV_STATE_RECOVERY;
        }
    }
}

static void amlbt_drv_state_clr(unsigned int bit)
{
    unsigned int reg_value = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    reg_value = p_bt->dr_state;
    BTD("amlbt_drv_state_clr %#x: %#x\n", reg_value, bit);
    reg_value &= ~bit;
    BTD("amlbt_drv_state_clr end %#x: %#x", reg_value, bit);
    p_bt->dr_state = reg_value;
}

static int amlbt_check_usb(void)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    if (g_udev == NULL)
    {
        BTE("interface NULL");
        return -1;
    }

    if (bus_state_detect.bus_err || bus_state_detect.bus_reset_ongoing || bus_state_detect.is_recy_ongoing || (enum usb_udev_state)g_udev->state != USB_CONFIGURED)
    {
        if (!(p_bt->dr_state & BT_DRV_STATE_WAIT_RECOVERY) && p_bt->firmware_start)
        {
            p_bt->wait_start = sched_clock();
            amlbt_drv_state_set(BT_DRV_STATE_WAIT_RECOVERY);
            amlbt_hrtimer_start(p_bt);
        }
        BTE("bus_err %d reset %d recy %d udev %d", bus_state_detect.bus_err, bus_state_detect.bus_reset_ongoing,
                    bus_state_detect.is_recy_ongoing, g_udev->state);
        return -1;
    }
    return 0;
}

static int auc_write_reg_by_ep(unsigned int addr, unsigned int value, unsigned int len, unsigned int ep)
{
    int ret = 0;
    int actual_length = 0;

    USB_BEGIN_LOCK();
    memset(g_cmd_buf, 0, sizeof(*g_cmd_buf));
    auc_build_cbw(g_cmd_buf, AML_XFER_TO_DEVICE, 0, CMD_WRITE_REG, addr, value, len);
    /* cmd stage */
    ret = usb_bulk_msg(g_udev, (unsigned int)usb_sndbulkpipe(g_udev, ep), (void *)g_cmd_buf, sizeof(*g_cmd_buf), &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
    if (ret) {
        BTE("auc_write_reg_by_ep Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d, value: 0x%x\n", ret, ep, addr, len, value);
        USB_END_LOCK();
        return ret;
    }
    USB_END_LOCK();

    return 0; //bt write maybe use the value
}

static int amlbt_write_word(unsigned int addr,unsigned int data, unsigned int ep)
{
    int len = 4;
    int ret = 0;

    if (amlbt_dev.dr_state & BT_DRV_STATE_SUSPEND)
    {
        BTE("%d:suspend state %d\n", __LINE__, amlbt_dev.dr_state);
        return -2;
    }

    ret = amlbt_check_usb();

    if (ret != 0)
    {
        BTE("%s:%d, error!\n", __func__, __LINE__);
        return -1;
    }


    switch (ep) {
        case USB_EP2:
            ret = auc_write_reg_by_ep(addr, data, len, ep);
            if (ret != 0)
            {
                return ret;
            }
            break;
        default:
            BTE("EP-%d unsupported!\n", ep);
            break;
    }
    return 0;
}

static int auc_read_reg_by_ep(unsigned int addr, unsigned int len, unsigned int ep, unsigned int *value)
{
    int ret = 0;
    int actual_length = 0;
    unsigned char *data = NULL;

    USB_BEGIN_LOCK();

    data = (unsigned char *)kzalloc(len, GFP_KERNEL);

    if (!data) {
        BTE("auc_read_reg_by_ep data malloc fail, ep: %d, addr: 0x%x, len: %d\n", ep, addr, len);
        goto err_unlock;
    }
    memset(g_cmd_buf, 0, sizeof(*g_cmd_buf));
    auc_build_cbw(g_cmd_buf, AML_XFER_TO_HOST, len, CMD_READ_REG, addr, 0, len);

    /* cmd stage */
    ret = usb_bulk_msg(g_udev, usb_sndbulkpipe(g_udev, ep), (void *)g_cmd_buf, sizeof(*g_cmd_buf), &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
    if (ret) {
        BTE("auc_read_reg_by_ep cmd Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret, ep, addr, len);
        goto err_kfree;
    }

    /* data stage */
    ret = usb_bulk_msg(g_udev, usb_rcvbulkpipe(g_udev, ep), (void *)data, len, &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
    if (ret) {
        BTE("auc_read_reg_by_ep data Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret ,ep, addr, len);
        goto err_kfree;
    }
    if (actual_length > len)
    {
        BTE("%s:%d, error! actual_length %#x\n", __func__, __LINE__, actual_length);
        goto err_kfree;
    }

    memcpy(value, data, actual_length);
    kfree(data);
    USB_END_LOCK();

    return ret;
err_kfree:
    kfree(data);
err_unlock:
    USB_END_LOCK();
    return ret;
}

static int amlbt_read_word(unsigned int addr, unsigned int ep, unsigned int *value)
{
    int len = 4;
    int ret = 0;

    if (amlbt_dev.dr_state & BT_DRV_STATE_SUSPEND)
    {
        BTE("%d:suspend state %d\n", __LINE__, amlbt_dev.dr_state);
        return -2;
    }

    ret = amlbt_check_usb();

    if (ret != 0)
    {
        BTE("%s:%d, error!\n", __func__, __LINE__);
        return -1;
    }

    switch (ep) {
        case USB_EP2:
            ret = auc_read_reg_by_ep(addr, len, ep, value);
            if (ret != 0)
            {
                return ret;
            }
            break;
        default:
            BTE("EP-%d unsupported!\n", ep);
            break;
    }
    return ret;
}

static int auc_write_sram_by_ep(unsigned char *pdata, unsigned int addr, unsigned int len, unsigned int ep)
{
    int ret = 0;
    int actual_length = 0;
    unsigned char *kmalloc_buf = NULL;

    USB_BEGIN_LOCK();

    //if (len < WRITE_SRAM_DATA_LEN)
    if (0)
    {
        memset(g_cmd_buf, 0, sizeof(*g_cmd_buf));
        auc_build_cbw_add_data(g_cmd_buf, AML_XFER_TO_DEVICE, len, CMD_WRITE_SRAM, addr, 0, len, pdata);
        /* cmd stage */
        ret = usb_bulk_msg(g_udev, usb_sndbulkpipe(g_udev, ep), (void *)g_cmd_buf, sizeof(*g_cmd_buf), &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
        if (ret) {
            BTE("auc_write_sram_by_ep 1 Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret, ep, addr, len);
            BTE("usb command transmit fail,g_cmd_buf->add is %d,len is %d\n", addr, len);
            goto err_unlock;
        }
        g_cmd_buf->resv[479] = g_cmd_buf->resv[480] = 0;
    }
    else
    {
        memset(g_cmd_buf, 0, sizeof(*g_cmd_buf));
        auc_build_cbw(g_cmd_buf, AML_XFER_TO_DEVICE, len, CMD_WRITE_SRAM, addr, 0, len);
        /* cmd stage */
        ret = usb_bulk_msg(g_udev, usb_sndbulkpipe(g_udev, ep), (void *)g_cmd_buf, sizeof(*g_cmd_buf), &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
        if (ret) {
            BTE("auc_write_sram_by_ep 2 Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret, ep, addr, len);
            BTE("usb command transmit fail,g_cmd_buf->add is %d,len is %d\n", addr, len);
            goto err_unlock;
        }

        kmalloc_buf = (unsigned char *)kzalloc(len,  GFP_KERNEL);
        if (kmalloc_buf == NULL)
        {
            BTE("kmalloc buf fail, ep: %d, addr: 0x%x, len: %d\n", ep, addr, len);
            goto err_unlock;
        }

        memcpy(kmalloc_buf, pdata, len);
        /* data stage */
        ret = usb_bulk_msg(g_udev, usb_sndbulkpipe(g_udev, ep), (void *)kmalloc_buf, len, &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
        if (ret) {
            BTE("auc_write_sram_by_ep data Failed to usb_bulk_msg, ret %d, ep: %d,  addr: 0x%x, len: %d\n", ret, ep, addr, len);
            goto err_kfree;
        }
        kfree(kmalloc_buf);
    }
    USB_END_LOCK();

    return ret;
err_kfree:
    kfree(kmalloc_buf);
err_unlock:
    USB_END_LOCK();
    return ret;
}

static int amlbt_write_sram(unsigned char *buf, unsigned char *sram_addr, unsigned int len, unsigned int ep)
{
    int ret = 0;

    if (amlbt_dev.dr_state & BT_DRV_STATE_SUSPEND)
    {
        BTE("%d:suspend state %d\n", __LINE__, amlbt_dev.dr_state);
        return -2;
    }

    if (len == 0)
    {
        BTE("EP-%d write len err!\n", ep);
        return -1;
    }

    ret = amlbt_check_usb();

    if (ret != 0)
    {
        BTE("%s:%d, error!\n", __func__, __LINE__);
        return -1;
    }

    switch (ep) {
        case USB_EP2:
            ret = auc_write_sram_by_ep(buf, (unsigned int)(unsigned long)sram_addr, len, ep);
            if (ret != 0)
            {
                return ret;
            }
            break;
        default:
            BTE("EP-%d unsupported!\n", ep);
            break;
    }
    return ret;
}

static int auc_read_sram_by_ep(unsigned char *pdata, unsigned int addr, unsigned int len, unsigned int ep)
{
    int ret = 0;
    int actual_length = 0;
    unsigned char *kmalloc_buf = NULL;

    USB_BEGIN_LOCK();
    memset(g_cmd_buf, 0, sizeof(*g_cmd_buf));
    auc_build_cbw(g_cmd_buf,  AML_XFER_TO_HOST, len, CMD_READ_SRAM, addr, 0, len);
    /* cmd stage */
    ret = usb_bulk_msg(g_udev, usb_sndbulkpipe(g_udev, ep), (void *)g_cmd_buf, sizeof(*g_cmd_buf), &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
    if (ret) {
        BTE("auc_read_sram_by_ep cmd Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret, ep, addr, len);
        BTE("usb command transmit fail,g_cmd_buf->add is %d,len is %d\n",addr,len);
        goto err_unlock;
    }

    kmalloc_buf = (unsigned char *)kzalloc(len, GFP_KERNEL);
    if (kmalloc_buf == NULL)
    {
        BTE("kmalloc buf fail, ep: %d, len: %d\n", ep, len);
        goto err_unlock;
    }

    /* data stage */
    ret = usb_bulk_msg(g_udev, usb_rcvbulkpipe(g_udev, ep),(void *)kmalloc_buf, len, &actual_length, AML_USB_CONTROL_MSG_TIMEOUT);
    if (ret) {
        BTE("auc_read_sram_by_ep cmd Failed to usb_bulk_msg, ret %d, ep: %d, addr: 0x%x, len: %d\n", ret, ep, addr, len);
        goto err_kfree;
    }
    if (actual_length > len)
    {
        BTE("%s:%d, error! actual_length %#x\n", __func__, __LINE__, actual_length);
        goto err_kfree;
    }

    memcpy(pdata, kmalloc_buf, actual_length);
    kfree(kmalloc_buf);

    USB_END_LOCK();
    return ret;
err_kfree:
    kfree(kmalloc_buf);
err_unlock:
    USB_END_LOCK();
    return ret;
}

static int amlbt_read_sram(unsigned char *buf,unsigned char *sram_addr, unsigned int len, unsigned int ep)
{
    int ret = 0;

    if (amlbt_dev.dr_state & BT_DRV_STATE_SUSPEND)
    {
        BTE("%d:suspend state %d\n", __LINE__, amlbt_dev.dr_state);
        return -2;
    }

    if (len == 0)
    {
        BTE("EP-%d read len err!\n", ep);
        return -1;
    }

    ret = amlbt_check_usb();

    if (ret != 0)
    {
        BTE("%s:%d, error!\n", __func__, __LINE__);
        return -1;
    }

    switch (ep) {
        case USB_EP2:
            ret = auc_read_sram_by_ep(buf, (unsigned int)(unsigned long)sram_addr, len, ep);
            if (ret != 0)
            {
                return ret;
            }
            break;
        default:
            BTE("EP-%d unsupported!\n", ep);
            break;
    }
    return ret;
}

static int amlbt_aon_addr_bit_set(unsigned int addr, unsigned int bit)
{
    int ret = 0;
    unsigned int reg_value = 0;

    ret = amlbt_read_word(addr, USB_EP2, &reg_value);
    if (ret != 0)
    {
        goto err_exit;
    }
    BTI("%#x: %#x\n", addr, reg_value);
    reg_value |= BIT(bit);
    ret = amlbt_write_word(addr, reg_value, USB_EP2);
    if (ret != 0)
    {
        goto err_exit;
    }
    ret = amlbt_read_word(addr, USB_EP2, &reg_value);
    if (ret != 0)
    {
        goto err_exit;
    }
    BTI("%#x: %#x", addr, reg_value);
    return ret;
err_exit:
    return ret;
}

static int amlbt_aon_addr_bit_clr(unsigned int addr, unsigned int bit)
{
    unsigned int reg_value = 0;
    int ret = 0;

    ret = amlbt_read_word(addr, USB_EP2, &reg_value);
    if (ret != 0)
    {
       goto err_exit;
    }
    BTI("%#x: %#x\n", addr, reg_value);
    reg_value &= ~BIT(bit);
    ret = amlbt_write_word(addr, reg_value, USB_EP2);
    if (ret != 0)
    {
       goto err_exit;
    }
    ret = amlbt_read_word(addr, USB_EP2, &reg_value);
    if (ret != 0)
    {
       goto err_exit;
    }
    BTI("%#x: %#x", addr, reg_value);

    return 0;
err_exit:
    return ret;
}

static int amlbt_aon_addr_bit_get(unsigned int addr, unsigned int bit)
{
    unsigned int reg_value = 0;
    int bit_value = 0;
    int ret;

    ret = amlbt_read_word(addr, USB_EP2, &reg_value);
    if (ret == -1)
    {
        return ret;
    }
    bit_value = (reg_value >> bit) & 0x1;
    BTI("get %#x bit%#d: %#x\n", addr, bit, bit_value);

    return bit_value;
}

static unsigned int amlbt_fw_pmu_sleep_get(void)
{
    unsigned int reg_value = 0;

    amlbt_read_word(RG_BT_PMU_A15, USB_EP2, &reg_value);
    BTI("%s PMU FSM %#x\n", __func__, (reg_value & 0xF));

    if (((reg_value & 0xF) == PMU_SLEEP_MODE) || ((reg_value & 0xF) == PMU_ACT_SLEEP))
    {
        return TRUE;
    }
    else
    {
        return FALSE;
    }
}

static int amlbt_wake_fw(void)
{
    unsigned int reg_value = 0;
    int ret = 0;

    ret = amlbt_read_word(RG_BT_PMU_A16, USB_EP2, &reg_value);
    if (ret != 0)
    {
        goto err_exit;
    }
    reg_value &= ~BIT(0);
    reg_value |= BIT(1);
    ret = amlbt_write_word(RG_BT_PMU_A16, reg_value, USB_EP2);
    if (ret != 0)
    {
        goto err_exit;
    }
    ret = amlbt_read_word(RG_BT_PMU_A16, USB_EP2, &reg_value);
    if (ret != 0)
    {
        goto err_exit;
    }

    BTI("%s RG_BT_PMU_A16 %#x\n", __func__, reg_value);
    return ret;
err_exit:
    return ret;
}

static int amlbt_powersave_clear(void)
{
    int wait_cnt = 0;
    int ret = 0;
    // clear shutdown bit
    ret = amlbt_aon_addr_bit_clr(RG_AON_A24, 27);
    if (ret != 0)
    {
        goto exit;
    }
    // clear suspend bit
    ret = amlbt_aon_addr_bit_clr(RG_AON_A24, 26);
    if (ret != 0)
    {
        goto exit;
    }
    // wake bt fw
    if (amlbt_fw_pmu_sleep_get())
    {
        usleep_range(1000, 1000);
        ret = amlbt_wake_fw();
        if (ret != 0)
        {
            goto exit;
        }
    }
    // wait bt  wake done 1s

    do
    {
        ret = amlbt_aon_addr_bit_get(RG_AON_A17, 29);
        if (ret == -1)
        {
            goto exit;
        }
        usleep_range(20000, 20000);
        if (wait_cnt++ > 50)
            break;
    } while (ret);
    return 0;
exit:
    return ret;
}

static int amlbt_resume_fw(w2_usb_bt_new_t *p_bt)
{
    int wait_cnt = 0;
    int retry_cnt = 0;
    int ret;
    unsigned int key_value = 0;
    unsigned int reg_value = 0;
    unsigned int wake_value = 0;

    //wait usb bus ready
    //if ((atomic_read(&g_wifi_pm.bus_suspend_cnt) == 0 && (enum usb_udev_state)g_udev->state == USB_CONFIGURED)
    //                            || bus_state_detect.is_recy_ongoing)
    {
        //BTI("g_wifi_pm.bus_suspend_cnt 0\n");
        //forbid fw sleep
        ret = amlbt_aon_addr_bit_set(RG_AON_A24, 25);
        if (ret != 0)
        {
            goto error;
        }
        usleep_range(1000, 1000);
        // wake bt fw
wake_retry:
        if (amlbt_fw_pmu_sleep_get() == TRUE)
        {
            usleep_range(1000, 1000);
            ret = amlbt_wake_fw();
            if (ret != 0)
            {
                goto error;
            }
        }
        wait_cnt = 0;
        // wait bt fw wake done
         //fw will clear bit after wake done
        do
        {
            ret = amlbt_read_word(RG_AON_A17, USB_EP2, &reg_value);
            if (ret == -1)
            {
                goto error;
            }
            key_value = (reg_value >> 5) & 0x3;
            wake_value = (reg_value >> 29) & 0x1;
            BTI("reg value: %#x, key value:%#x, wake value:%#x\n", reg_value, key_value, wake_value);
            usleep_range(10000, 10000);
            if (wait_cnt++ > 5)//wait 50ms
            {
                BTE("%s wake fw failed\n", __func__);
                if (retry_cnt++ < 3)
                    goto wake_retry;
                break;
            }
        } while (wake_value);
#ifdef  CONFIG_AMLOGIC_GX_SUSPEND
        if ((get_resume_method() == BT_WAKEUP))
        {
            if (!key_value)
            {
                BTE("%s bt wake no write key value\n", __func__);
            }
        }
#endif
        amlbt_clear_rclist_from_firmware();
        amlbt_intf_queue_work(p_bt->write_work_wq, &p_bt->write_work);
    }

    return ret;
error:
    return ret;
}

static int amlbt_suspend_fw(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;

    ret = amlbt_write_rclist_to_firmware();
    if (ret != 0)
    {
        goto err_exit;
    }
    //set suspend bit
    ret = amlbt_aon_addr_bit_set(RG_AON_A24, 26);
    if (ret != 0)
    {
        goto err_exit;
    }
    //allow fw sleep
    ret = amlbt_aon_addr_bit_clr(RG_AON_A24, 25);
    if (ret != 0)
    {
        goto err_exit;
    }
    return ret;
 err_exit:
    return ret;
}

static int amlbt_check_rpa_exist(char *data)
{
    unsigned int i = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    for (i = 0; i < MAX_MAC_LIST; i++)
    {
        if (p_bt->rpa_list[i].used && !memcmp(data, p_bt->rpa_list[i].info, RESOLVING_LIST_LEN))
        {
            BTI("%s rpa list exist!!\n", __func__);
            return 1;
        }
    }

    return 0;
}

static int amlbt_add_rpa_list(char *data)
{
    unsigned int i = 0;
    unsigned int ret = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    ret = amlbt_check_rpa_exist(data);
    if (!ret)
    {
        for (i = 0; i < MAX_MAC_LIST; i++)
        {
            if (!p_bt->rpa_list[i].used)
            {
                p_bt->rpa_list[i].used = 1;
                memcpy(p_bt->rpa_list[i].info, data, RESOLVING_LIST_LEN);
                BTI("rpa info:[%#x,%#x,%#x,%#x,%#x,%#x]\n", p_bt->rpa_list[i].info[0], p_bt->rpa_list[i].info[1], p_bt->rpa_list[i].info[2],
                    p_bt->rpa_list[i].info[3], p_bt->rpa_list[i].info[4], p_bt->rpa_list[i].info[5]);
                return 1;
            }
        }
        BTE("%s rpa list full!!\n", __func__);
    }

    return 0;
}

static int amlbt_write_rpalist_to_firmware(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    unsigned int i = 0;
    unsigned char list[RESOLVING_LIST_LEN*MAX_MAC_LIST+4] = {0};
    unsigned int cnt = 0;

    for (i = 0; i < MAX_MAC_LIST; i++)
    {
        if (p_bt->rpa_list[i].used)
        {
            memcpy(&list[i*RESOLVING_LIST_LEN+1], p_bt->rpa_list[0].info, RESOLVING_LIST_LEN);
            BTI("rpa list:[%#x,%#x,%#x,%#x,%#x,%#x]\n", list[i*RESOLVING_LIST_LEN], list[i*RESOLVING_LIST_LEN+1], list[i*RESOLVING_LIST_LEN+2],
                list[i*RESOLVING_LIST_LEN+3], list[i*RESOLVING_LIST_LEN+4], list[i*RESOLVING_LIST_LEN+5]);
                cnt++;
        }
    }
    list[0] = cnt;
    if (cnt)
    {
        ret = amlbt_write_sram(list, (unsigned char *)FIFO_FW_RPA_LIST_ADDR, cnt*RESOLVING_LIST_LEN+1, USB_EP2);
    }
    else
    {
        BTF("%s cnt %d no list peer", __func__, cnt);
    }
    return ret;
}

static int amlbt_select_manfdata(w2_usb_bt_new_t *p_bt, unsigned char (*target)[16], unsigned char *data)
{
    int i = 0;
    unsigned int total_len = 0;
    unsigned char p_manfdata[16][16] = {0};
    size_t max_groups = 16;
    unsigned char len = 0;
    char line[128] = {0};
    char tmp[8];
    size_t pos = 0;
    unsigned int b = 0;

    memcpy(p_manfdata, target, sizeof(p_manfdata));
    for (i = 0; i < max_groups; i++)
    {
        if (BIT(i) & p_bt->manf_cnt)
        {
            len = p_manfdata[i][0] + 1;

            if (len == 0 || len > 16) {
                BTE("Invalid TLV length %u at group %d", len, i);
                continue;
            }

            if ((total_len + len) > RC_MANFDATA_LEN) {
                BTE("Buffer overflow at group %d! total_len=%u, len=%u",
                    i, total_len, len);
                break;
            }

            memcpy(&data[total_len], p_manfdata[i], len);
            total_len += len;

            memset(line, 0, sizeof(line));
            pos = 0;
            for (b = 0; b < len; b++) {
                snprintf(tmp, sizeof(tmp), "%02X ", p_manfdata[i][b]);
                pos += snprintf(line + pos, sizeof(line) - pos, "%s", tmp);
            }
            BTI("Group %d (len=%u): %s", i, len, line);
        }
    }

    return total_len;
}

static int amlbt_write_manfdata_to_firmware(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    int i = 0;
    unsigned int total_len = 0;
    unsigned char total_manf_data[RC_MANFDATA_LEN] = {0};

    if (p_bt->project & BIT(0))
    {
        total_len = amlbt_select_manfdata(p_bt, p_bt->old_manfdata, total_manf_data);
    }
    else
    {
        total_len = amlbt_select_manfdata(p_bt, p_bt->new_manfdata, total_manf_data);
    }

    BTI("Total %u bytes TLV data to write", total_len);

    printk(KERN_CONT "manfdata:[ ");
    for (i = 0; i < total_len; i++)
        printk(KERN_CONT "%02x ", total_manf_data[i]);
    printk(KERN_CONT "]\n");

    ret = amlbt_write_sram(total_manf_data,
                           (unsigned char *)FIFO_FW_MANFDATA_ADDR,
                           total_len, USB_EP2);

    BTI("Write TLV manfdata done, total_len=%u, ret=%d", total_len, ret);
    return ret;
}

static int amlbt_write_macaddr_to_firmware(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    ret = amlbt_write_sram(p_bt->mac_addr, (unsigned char *)FIFO_FW_MAC_ADDR, 6, USB_EP2);
    BTI("macaddr:[%#x,%#x,%#x,%#x,%#x,%#x]\n", p_bt->mac_addr[0], p_bt->mac_addr[1], p_bt->mac_addr[2],
                                                p_bt->mac_addr[3], p_bt->mac_addr[4], p_bt->mac_addr[5]);
    BTI("mac addr end");
    return ret;
}

static int amlbt_recy_shutdown_download(void)
{
    int ret = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    //stop cpu
    ret = amlbt_sw_reset();
    if (ret != 0)
    {
        goto exit;
    }
    //init fifo
    if (amlbt_res_init(p_bt) != 0)
    {
        BTI("amlbt_res_init failed!\n");
        goto err_buf;
    }
    //read config
    amlbt_load_conf(p_bt);
    //download fw
    ret = amlbt_load_firmware(p_bt);
    if (ret != 0)
    {
        BTI("amlbt_load_firmware failed!\n");
        goto err_buf;
    }
    //set mac addr
    ret = amlbt_write_macaddr_to_firmware(p_bt);
    if (ret != 0)
    {
        goto err_buf;
    }
    //set rc list
    ret = amlbt_write_rclist_to_firmware();
    if (ret != 0)
    {
        goto err_buf;
    }
    //set rpa list
    ret = amlbt_write_rpalist_to_firmware(p_bt);
    if (ret != 0)
    {
        goto err_buf;
    }
    ret = amlbt_write_word(REG_DEV_RESET, 0, USB_EP2);
    if (ret != 0)
    {
        goto err_buf;
    }
    amlbt_res_deinit(p_bt);
    BTI("%s end\n", __func__);
    return 0;
err_buf:
    amlbt_res_deinit(p_bt);
exit:
    return ret;
}

static void amlbt_shutdown_func(void)
{
    int ret = 0;
    unsigned int retry = 2;
    amlbt_drv_state_clr(BT_DRV_STATE_SUSPEND);
    BTI("driver state %d amlbt_dev.firmware %d", amlbt_dev.dr_state, amlbt_dev.firmware_start);
    while (retry)
    {
        ret = amlbt_recy_shutdown_download();
        if (ret == 0)
        {
            ret = amlbt_aon_addr_bit_set(RG_AON_A24, 27);
            if (ret == 0)
            {
                break;
            }
        }
        retry--;
    }
    BTI("%s end\n", __func__);
}

static unsigned int gdsl_write_data_by_ep(gdsl_fifo_t *p_fifo, unsigned char *data, unsigned int len, unsigned int ep)
{
    int ret = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    unsigned long offset = (unsigned long)p_fifo->w;

    BTA("%s len:%d\n", __func__, len);

    len = ((len + 3) & 0xFFFFFFFC);
    if (gdsl_fifo_remain(p_fifo) < len)
    {
        BTE("write data no space!!\n");
        if (!(p_bt->dr_state & BT_DRV_STATE_WAIT_RECOVERY))
        {
            amlbt_drv_state_set(BT_DRV_STATE_RECOVERY);
        }
        return -1;
    }

    if (len < (p_fifo->size - offset))
    {
        ret = amlbt_write_sram(data, (unsigned char *)((unsigned long)p_fifo->w + (unsigned long)p_fifo->base_addr), len, ep);
        if (ret != 0)
        {
            BTE("%s:%d Failed : %d len %d\n", __func__, __LINE__, ret, len);
            return -1;
        }
        p_fifo->w = (unsigned char *)(((unsigned long)p_fifo->w + len) % p_fifo->size);
    }
    else
    {
        ret = amlbt_write_sram(data, (unsigned char *)((unsigned long)p_fifo->w + (unsigned long)p_fifo->base_addr),
            p_fifo->size - offset, ep);
        if (ret != 0)
        {
            BTE("%s:%d Failed : %d len %d\n", __func__, __LINE__, ret, len);
            return -1;
        }
        if ((len - (p_fifo->size - offset)) != 0)
        {
            ret = amlbt_write_sram(&data[p_fifo->size - offset], p_fifo->base_addr, (len - (p_fifo->size - offset)), ep);
            if (ret != 0)
            {
                BTE("%s:%d Failed : %d len %d\n", __func__, __LINE__, ret, len);
                return -1;
            }
        }
        p_fifo->w = (unsigned char *)((len - (p_fifo->size - offset)) % p_fifo->size);
    }
    return len;
}

static gdsl_fifo_t *amlbt_fifo_init(gdsl_fifo_t **p_fifo, unsigned int len, unsigned char *base_addr,
    unsigned int r_point_addr, unsigned int w_point_addr)
{
    int ret = 0;
    unsigned int w = 0;
    unsigned int r = 0;

    if (*p_fifo == NULL)
    {
        *p_fifo = gdsl_fifo_init(len, base_addr);
        if (*p_fifo != NULL)
        {
            amlbt_write_word(r_point_addr, (unsigned int)(unsigned long)(*p_fifo)->r, USB_EP2);
            amlbt_write_word(w_point_addr, (unsigned int)(unsigned long)(*p_fifo)->w, USB_EP2);
            ret = amlbt_read_word(r_point_addr, USB_EP2, &r);
            BTI("%s, %d, %#x r:%#lx", __func__, ret, r_point_addr, r);
            ret = amlbt_read_word(w_point_addr, USB_EP2, &w);
            BTI("%s, %d, %#x w:%#lx", __func__, ret, w_point_addr, w);
        }
    }
    return *p_fifo;
}

static void amlbt_fifo_deinit(gdsl_fifo_t **p_fifo, w2_usb_bt_new_t *p_bt, unsigned int r_point_addr, unsigned int w_point_addr)
{
    if (!(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        amlbt_write_word(r_point_addr, 0, USB_EP2);
        amlbt_write_word(w_point_addr, 0, USB_EP2);
    }
    if (*p_fifo != NULL)
    {
        gdsl_fifo_deinit(*p_fifo);
        *p_fifo = NULL;
    }
}

static void amlbt_res_deinit(w2_usb_bt_new_t *p_bt)
{
    unsigned int st_reg = 0;
    BTI("%s \n", __func__);

    if (p_bt->write_work_wq != NULL)
    {
        flush_workqueue(p_bt->write_work_wq);
        destroy_workqueue(p_bt->write_work_wq);
        p_bt->write_work_wq = NULL;
    }

    if (p_bt->rx_work_wq != NULL)
    {
        flush_workqueue(p_bt->rx_work_wq);
        destroy_workqueue(p_bt->rx_work_wq);
        p_bt->rx_work_wq = NULL;
    }

    if (p_bt->resume_wq != NULL)
    {
        flush_workqueue(p_bt->resume_wq);
        destroy_workqueue(p_bt->resume_wq);
        p_bt->resume_wq = NULL;
    }

    if (p_bt->hw_error_skb)
    {
        kfree_skb(p_bt->hw_error_skb);
        p_bt->hw_error_skb = NULL;
    }

    if (p_bt->usb_rx_buf != NULL)
    {
        kfree(p_bt->usb_rx_buf);
        p_bt->usb_rx_buf = NULL;
    }
    if (!(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        amlbt_read_word(DRIVER_FW_STATUS, USB_EP2, &st_reg);
        st_reg |= SRAM_FD_INIT_FLAG;
        amlbt_write_word(DRIVER_FW_STATUS, st_reg, USB_EP2);
    }
    amlbt_fifo_deinit(&p_bt->fw_type_fifo, p_bt, FIFO_FW_RX_TYPE_R, FIFO_FW_RX_TYPE_W);
    amlbt_fifo_deinit(&p_bt->fw_evt_fifo, p_bt, FIFO_FW_EVT_R, FIFO_FW_EVT_W);
    amlbt_fifo_deinit(&p_bt->fw_data_fifo, p_bt, FIFO_FW_DATA_R, FIFO_FW_DATA_W);
    amlbt_fifo_deinit(&p_bt->tx_cmd_fifo, p_bt, FIFO_FW_CMD_R, FIFO_FW_CMD_W);

    if (!(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        st_reg &= ~(SRAM_FD_INIT_FLAG);
        amlbt_write_word(DRIVER_FW_STATUS, st_reg, USB_EP2);
    }
    //if (!p_bt->shutdown_value)
    //{
    //    g_bt_shutdown_func = NULL;
    //}
    //dr skb deinit
    spin_lock(&(p_bt->rx_queue_lock));
    skb_queue_purge(&p_bt->bt_rx_queue);
    spin_unlock(&(p_bt->rx_queue_lock));

    spin_lock(&(p_bt->dr_tx_skb_queue_lock));
    skb_queue_purge(&p_bt->dr_tx_skb_queue);
    spin_unlock(&(p_bt->dr_tx_skb_queue_lock));

    spin_lock(&(p_bt->fwlog_queue_lock));
    skb_queue_purge(&p_bt->fwlog_rx_queue);
    spin_unlock(&(p_bt->fwlog_queue_lock));

    spin_lock(&(p_bt->fwlog_queue_lock));
    skb_queue_purge(&p_bt->diag_res.diag_queue);
    spin_unlock(&(p_bt->fwlog_queue_lock));

    mutex_destroy(&p_bt->bt_credit_mutex);
    mutex_destroy(&p_bt->bt_debug_mutex);

    p_bt->firmware_start = 0;
    p_bt->dr_state = 0;
    hrtimer_cancel(&p_bt->poll_timer);
    BTI("%s finished \n", __func__);
}

static int amlbt_res_init(w2_usb_bt_new_t *p_bt)
{
    unsigned int i = 0;
    unsigned int st_reg = 0;
    unsigned int tx_info[USB_TX_Q_NUM * 4] = {0};
    unsigned char buf[2*RC_MANFDATA_LEN] = {0};
    unsigned char hw_error_evt[4] = {0x04, 0x10, 0x01, 0x00};

    BTI("%s \n", __func__);

    //mutex_init(&bt_usb_mutex);

    p_bt->antenna = 2;
    p_bt->fw_mode = 1;
    p_bt->bt_sink = 0;
    p_bt->pin_mux = 0;
    p_bt->br_digit_gain = 66;
    p_bt->edr_digit_gain = 98;
    p_bt->fw_log = 0;
    p_bt->driver_log = 3;
    p_bt->factory = 0;
    p_bt->dr_state = 0;
    p_bt->rd_state = 0;
    p_bt->sink_mode = 0;
    p_bt->recovery_value= 0;
    p_bt->credit = 8;
    p_bt->system = 1;
    p_bt->project = 0;
    p_bt->manf_cnt = 0;
    p_bt->comm_flag = 0;
    p_bt->input_key = 0;
    p_bt->shutdown_value = 0;
    p_bt->wait_start = 0;
    p_bt->usb_irq_task_quit = 0;
    p_bt->loop_cnt = 2;
    p_bt->irq = -1;
    p_bt->event_cnt = 0;
    p_bt->flush_skb = 0;

    p_bt->diag_res.fw_interrupt_cnt = 0;
    p_bt->diag_res.work_cnt = 0;
    p_bt->diag_res.event_cnt = 0;
    p_bt->diag_res.acl_cnt = 0;
    p_bt->diag_res.cmd_cnt = 0;

    /* coverity[USELESS_CALL:SUPPRESS] */
    spin_lock_init(&p_bt->rx_queue_lock);
    skb_queue_head_init(&(p_bt->bt_rx_queue));
    //tx dr skb init
    /*
     * Describe the reason for the coverity ignore.
     */
    /* coverity[USELESS_CALL:SUPPRESS] */
    spin_lock_init(&p_bt->dr_tx_skb_queue_lock);
    skb_queue_head_init(&(p_bt->dr_tx_skb_queue));

    /* coverity[USELESS_CALL:SUPPRESS] */
    spin_lock_init(&p_bt->fwlog_queue_lock);
    skb_queue_head_init(&(p_bt->fwlog_rx_queue));

    /* coverity[USELESS_CALL:SUPPRESS] */
    spin_lock_init(&p_bt->diag_res.diag_queue_lock);
    skb_queue_head_init(&p_bt->diag_res.diag_queue);

    mutex_init(&p_bt->bt_credit_mutex);
    mutex_init(&p_bt->bt_debug_mutex);
    init_completion(&p_bt->comp);
    init_waitqueue_head(&p_bt->rd_wait_queue);

    if (g_bt_shutdown_func == NULL)
    {
        g_bt_shutdown_func = amlbt_shutdown_func;
    }
    INIT_WORK(&p_bt->write_work, amlbt_tx_dequeue_func);
    INIT_WORK(&p_bt->rx_work, amlbt_usb_fw_rx_work);
    INIT_WORK(&p_bt->resume_work, amlbt_w2u_resume_work);
    hrtimer_init(&p_bt->poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
    p_bt->poll_timer.function = amlbt_hrtime;
    p_bt->write_work_wq = create_singlethread_workqueue("write_work_wq");
    if (p_bt->write_work_wq == NULL)
    {
        BTE("%s:%d write_work_wq create Failed\n", __func__, __LINE__);
        goto error;
    }
    p_bt->rx_work_wq = alloc_workqueue("rx_work_wq",
                                       WQ_HIGHPRI | WQ_MEM_RECLAIM,
                                       1);
    if (p_bt->rx_work_wq == NULL)
    {
        BTE("%s:%d rx_work_wq create Failed\n", __func__, __LINE__);
        goto error;
    }
    p_bt->resume_wq = create_singlethread_workqueue("resume_wq");
    if (p_bt->resume_wq == NULL)
    {
        BTE("%s:%d resume_wq create Failed\n", __func__, __LINE__);
        goto error;
    }

    p_bt->hw_error_skb = alloc_skb(sizeof(hw_error_evt), GFP_KERNEL);
    if (!p_bt->hw_error_skb)
    {
        BTE("%s:%d alloc_bt_skb Failed\n", __func__, __LINE__);
        goto error;
    }

    if (skb_put_data(p_bt->hw_error_skb, hw_error_evt, sizeof(hw_error_evt)) == NULL)
    {
        BTE("%s: skb_put_data failed\n", __func__);
        goto error;
    }

    amlbt_read_word(DRIVER_FW_STATUS, USB_EP2, &st_reg);
    st_reg |= SRAM_FD_INIT_FLAG;
    amlbt_write_word(DRIVER_FW_STATUS, st_reg, USB_EP2);

    p_bt->usb_rx_buf = kzalloc(POLL_TOTAL_LEN, GFP_DMA|GFP_ATOMIC);
    if (!p_bt->usb_rx_buf)
    {
        BTE("%s:%d usb_rx_buf failed!\n", __func__, __LINE__);
        goto error;
    }

    //fw type fifo init
    if (NULL == amlbt_fifo_init(&p_bt->fw_type_fifo, FIFO_FW_RX_TYPE_LEN, (unsigned char *)FIFO_FW_RX_TYPE_ADDR,
            FIFO_FW_RX_TYPE_R, FIFO_FW_RX_TYPE_W))
    {
        BTE("%s:%d fw type fifo init failed!\n", __func__, __LINE__);
        goto error;
    }
    //fw event fifo init
    if (NULL == amlbt_fifo_init(&p_bt->fw_evt_fifo, FIFO_FW_EVT_LEN, (unsigned char *)FIFO_FW_EVT_ADDR,
            FIFO_FW_EVT_R, FIFO_FW_EVT_W))
    {
        BTE("%s:%d fw event fifo init failed!\n", __func__, __LINE__);
        goto error;
    }
    //mac & rclist & mandata addr init
    amlbt_write_sram(buf, (unsigned char *)FIFO_FW_RC_LIST_ADDR, sizeof(buf), USB_EP2);

    //fw data fifo init
    if (NULL == amlbt_fifo_init(&p_bt->fw_data_fifo, FIFO_FW_DATA_LEN, (unsigned char *)FIFO_FW_DATA_ADDR,
            FIFO_FW_DATA_R, FIFO_FW_DATA_W))
    {
        BTE("%s:%d fw data fifo init failed!\n", __func__, __LINE__);
        goto error;
    }

    //tx hci cmd fifo init
    if (NULL == amlbt_fifo_init(&p_bt->tx_cmd_fifo, FIFO_FW_CMD_LEN, (unsigned char *)FIFO_FW_CMD_ADDR,
            FIFO_FW_CMD_R, FIFO_FW_CMD_W))
    {
        BTE("%s:%d tx hci cmd fifo init failed!\n", __func__, __LINE__);
        goto error;
    }

    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        p_bt->tx_q[i].tx_q_addr = (unsigned char *)(unsigned long)(HI_USB_TX_Q_ADDR + i * USB_TX_Q_LEN);

        p_bt->tx_q[i].tx_q_prio_addr = (unsigned int *)(unsigned long)(TX_Q_PRIO_ADDR + i * 16);
        p_bt->tx_q[i].tx_q_dev_index_addr = (unsigned int *)((unsigned long)p_bt->tx_q[i].tx_q_prio_addr + 4);
        p_bt->tx_q[i].tx_q_status_addr = (unsigned int *)((unsigned long)p_bt->tx_q[i].tx_q_dev_index_addr + 4);

        p_bt->tx_q[i].tx_q_dev_index = 0;
        p_bt->tx_q[i].tx_q_prio = TX_Q_MAX_PRIO;
        p_bt->tx_q[i].tx_q_status = GDSL_TX_Q_UNUSED;
        tx_info[i*4] = p_bt->tx_q[i].tx_q_prio;
        tx_info[i*4+1] = p_bt->tx_q[i].tx_q_dev_index;
        tx_info[i*4+2] = p_bt->tx_q[i].tx_q_status;
        BTP("tx_addr:%#x,%#x,%#x\n", (unsigned long)p_bt->tx_q[i].tx_q_prio_addr,
            (unsigned long)p_bt->tx_q[i].tx_q_dev_index_addr,
            (unsigned long)p_bt->tx_q[i].tx_q_status_addr);
    }

    amlbt_write_sram((unsigned char *)tx_info, (unsigned char *)TX_Q_PRIO_ADDR, sizeof(tx_info), USB_EP2);

    st_reg &= ~(SRAM_FD_INIT_FLAG);
    amlbt_write_word(DRIVER_FW_STATUS, st_reg, USB_EP2);
    return 0;
error:
    amlbt_res_deinit(p_bt);

    return -1;
}

static void amlbt_w2u_resume_work(struct work_struct *work)
{
    int ret = 0;
    int wait_cnt = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    unsigned int key_value;

    BTI("%s %#x,%#x\n", __func__, p_bt->firmware_start, p_bt->dr_state);
    BTI("g_wifi_pm.bus_suspend_cnt:%#x\n", atomic_read(&g_wifi_pm.bus_suspend_cnt));
    BTI("g_wifi_pm.drv_suspend_cnt:%#x\n", atomic_read(&g_wifi_pm.drv_suspend_cnt));
    BTI("WAKE REASON %d\n", get_resume_method());

    while ((atomic_read(&g_wifi_pm.bus_suspend_cnt) != 0))
    {
        usleep_range(10000, 10000);
        wait_cnt++;
        if (wait_cnt > 100)
        {
            BTF("wifi resume failed!!!!, %#x,%#x\n", atomic_read(&g_wifi_pm.bus_suspend_cnt),
                atomic_read(&g_wifi_pm.drv_suspend_cnt));
            break ;
        }
    }

    amlbt_drv_state_set(BT_DRV_STATE_RESUME);
    amlbt_drv_state_clr(BT_DRV_STATE_SUSPEND);
#ifdef  CONFIG_AMLOGIC_GX_SUSPEND
    if (((get_resume_method() != REMOTE_WAKEUP) && (get_resume_method() != BT_WAKEUP))
                        && (get_resume_method() != REMOTE_CUS_WAKEUP))
    {
        p_bt->input_key = 1;
    }
#endif
    ret = amlbt_resume_fw(p_bt);
    if (ret == -1)
    {
        BTE("%s:%d resume fw failed! \n", __func__, __LINE__);
    }
    amlbt_drv_state_clr(BT_DRV_STATE_RESUME);
    amlbt_intf_queue_work(p_bt->write_work_wq, &p_bt->write_work);
}

static int amlbt_create_device(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    int cdevErr = 0;
    dev_t dev = 0;

    BTI("%s \n", __func__);

    ret = alloc_chrdev_region(&dev, 0, 1, AML_BT_CHAR_DEVICE_NAME);
    if (ret)
    {
        BTE("fail to allocate chrdev\n");
        return ret;
    }

    p_bt->dev_major = MAJOR(dev);
    BTI("major number:%d\n", p_bt->dev_major);
    cdev_init(&p_bt->dev_cdev, &amlbt_fops);
    p_bt->dev_cdev.owner = THIS_MODULE;

    cdevErr = cdev_add(&p_bt->dev_cdev, dev, 1);
    if (cdevErr)
    {
        goto error;
    }

    BTI("driver(major %d) installed.\n", p_bt->dev_major);

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
        p_bt->dev_class = class_create(THIS_MODULE, AML_BT_CHAR_DEVICE_NAME);
#else
        p_bt->dev_class = class_create(AML_BT_CHAR_DEVICE_NAME);
#endif
    if (IS_ERR(p_bt->dev_class))
    {
        BTE("class create fail, error code(%ld)\n", PTR_ERR(p_bt->dev_class));
        goto err1;
    }

    p_bt->dev_device = device_create(p_bt->dev_class, NULL, dev, NULL, AML_BT_CHAR_DEVICE_NAME);
    if (IS_ERR(p_bt->dev_device))
    {
        BTE("device create fail, error code(%ld)\n", PTR_ERR(p_bt->dev_device));
        goto err2;
    }

    BTI("%s: BT_major %d\n", __func__, p_bt->dev_major);
    BTI("%s: dev id %d\n", __func__, dev);

    return 0;

err2:
    if (p_bt->dev_class)
    {
        class_destroy(p_bt->dev_class);
        p_bt->dev_class = NULL;
    }

err1:

error:
    if (cdevErr == 0)
        cdev_del(&p_bt->dev_cdev);

    if (ret == 0)
        unregister_chrdev_region(dev, 1);

    return -1;
}

static int amlbt_destroy_device(w2_usb_bt_new_t *p_bt)
{
    dev_t dev = MKDEV(p_bt->dev_major, 0);

    BTI("%s dev id %d\n", __func__, dev);

    if (p_bt->dev_device)
    {
        device_destroy(p_bt->dev_class, dev);
        p_bt->dev_device = NULL;
    }
    if (p_bt->dev_class)
    {
        class_destroy(p_bt->dev_class);
        p_bt->dev_class = NULL;
    }
    cdev_del(&p_bt->dev_cdev);

    unregister_chrdev_region(dev, 1);

    BTI("%s driver removed.\n", AML_BT_CHAR_DEVICE_NAME);
    return 0;
}

static void amlbt_register_early_suspend(struct platform_device *dev)
{
    BTI("%s \n", __func__);

    amlbt_dev.early_suspend.level = EARLY_SUSPEND_LEVEL_DISABLE_FB;
    amlbt_dev.early_suspend.suspend = amlbt_earlysuspend;
    amlbt_dev.early_suspend.resume = amlbt_lateresume;
    amlbt_dev.early_suspend.param = dev;
    register_early_suspend(&amlbt_dev.early_suspend);
}

static void amlbt_unregister_early_suspend(struct platform_device *dev)
{
    BTI("%s \n", __func__);

    unregister_early_suspend(&amlbt_dev.early_suspend);
}

static int amlbt_input_device_init(struct platform_device *pdev)
{
    int err;
    amlbt_dev.amlbt_input_dev = input_allocate_device();
    if (!amlbt_dev.amlbt_input_dev)
    {
        BTF("[abner test]input_allocate_device failed:");
        return -EINVAL;
    }
    set_bit(EV_KEY,  amlbt_dev.amlbt_input_dev->evbit);
    set_bit(KEY_POWER, amlbt_dev.amlbt_input_dev->keybit);
    set_bit(KEY_NETFLIX, amlbt_dev.amlbt_input_dev->keybit);

    amlbt_dev.amlbt_input_dev->name = INPUT_NAME;
    amlbt_dev.amlbt_input_dev->phys = INPUT_PHYS;
    amlbt_dev.amlbt_input_dev->dev.parent = &pdev->dev;
    amlbt_dev.amlbt_input_dev->id.bustype = BUS_ISA;
    amlbt_dev.amlbt_input_dev->id.vendor = 0x0001;
    amlbt_dev.amlbt_input_dev->id.product = 0x0001;
    amlbt_dev.amlbt_input_dev->id.version = 0x0100;
    amlbt_dev.amlbt_input_dev->rep[REP_DELAY] = 0xffffffff;
    amlbt_dev.amlbt_input_dev->rep[REP_PERIOD] = 0xffffffff;
    amlbt_dev.amlbt_input_dev->keycodesize = sizeof(unsigned short);
    amlbt_dev.amlbt_input_dev->keycodemax = 0x1ff;
    err = input_register_device(amlbt_dev.amlbt_input_dev);
    if (err < 0)
    {
        pr_err("[abner test]input_register_device failed: %d\n", err);
        input_free_device(amlbt_dev.amlbt_input_dev);
        return -EINVAL;
    }

    return err;
}

static irqreturn_t gpio_irq_handler(int irq, void *dev_id)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    p_bt->diag_res.fw_interrupt_cnt++;

    if (p_bt->dr_state == 0)
    {
        amlbt_intf_queue_work(p_bt->rx_work_wq, &p_bt->rx_work);
    }

    return IRQ_HANDLED;
}

static int amlbt_register_interrupt_gpio(w2_usb_bt_new_t *p_bt)
{
    struct device_node *node;
    int gpio_num;
    int irq;
    int ret;

    BTI("%s \n", __func__);

    node = of_find_node_by_name(NULL, "aml_bt");
    if (!node)
    {
        BTE("Failed to find device node\n");
        return -1;
    }
    BTI("%s find node success!\n", __func__);
    gpio_num = of_get_named_gpio(node, "btwakeup-gpios", 0);
    if (gpio_num < 0)
    {
        BTE("Failed to get GPIO\n");
        return -1;
    }
    BTI("%s find gpio %d success!\n", __func__, gpio_num);

    ret = gpio_request(gpio_num, "btwakeup_gpio");
    if (ret)
    {
        BTE("Failed to request gpio %d: %d\n", gpio_num, ret);
        return ret;
    }
    ret = gpio_direction_input(gpio_num);
    if (ret)
    {
        BTE("Failed to set gpio %d as input: %d\n", gpio_num, ret);
        gpio_free(gpio_num);
        return ret;
    }
    p_bt->gpio_num = gpio_num;
    BTI("%s gpio request and direction success!\n", __func__);

    irq = gpio_to_irq(gpio_num);
    if (irq < 0)
    {
        BTE("Failed to get IRQ for GPIO\n");
        gpio_free(gpio_num);
        return -1;
    }
    BTI("%s find irq %d success!\n", __func__, irq);

    ret = request_irq(irq, gpio_irq_handler, IRQF_TRIGGER_FALLING, "usb_gpio_irq", p_bt->dev_device);
    if (ret)
    {
        BTE("Failed to request IRQ %d: %d\n", irq, ret);
        gpio_free(gpio_num);
        return -1;
    }
    BTI("%s request irq %d success!\n", __func__, irq);
    p_bt->irq = irq;
    return 0;
}

static void amlbt_unregister_interrupt_gpio(w2_usb_bt_new_t *p_bt)
{
    if (p_bt->irq > 0)
    {
        BTI("%s free irq %d success!\n", __func__, p_bt->irq);
        free_irq(p_bt->irq, p_bt->dev_device);
        p_bt->irq = -1;
    }

    if (p_bt->gpio_num > 0)
    {
        gpio_free(p_bt->gpio_num);
        p_bt->gpio_num = -1;
    }
}


static int amlbt_probe(struct platform_device *dev)
{
    BTI("%s \n", __func__);

    amlbt_create_device(&amlbt_dev);
    amlbt_debug_dev_init(amlbt_write_sram, amlbt_read_sram, amlbt_write_word, amlbt_read_word, &amlbt_dev);
    amlbt_rc_list_init(amlbt_dev.dev_device, amlbt_write_sram, amlbt_read_sram, NULL, NULL);
    amlbt_register_early_suspend(dev);
    //amlbt_dev->wake_mux = 0;
    g_cmd_buf = kzalloc(sizeof(*g_cmd_buf), GFP_DMA | GFP_ATOMIC);
    if (!g_cmd_buf) {
        BTE("%s:%d g_cmd_buf kzalloc failed!\n", __func__, __LINE__);
        return -EINVAL;
    }
    //input devices
    amlbt_input_device_init(dev);
    return 0;
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
static int amlbt_remove(struct platform_device *dev)
#else
static void amlbt_remove(struct platform_device *dev)
#endif
{
    BTI("%s \n", __func__);

    input_unregister_device(amlbt_dev.amlbt_input_dev);
    amlbt_dev.amlbt_input_dev = NULL;
    amlbt_unregister_early_suspend(dev);
    amlbt_debug_dev_deinit();
    amlbt_rc_list_deinit(amlbt_dev.dev_device);
    amlbt_destroy_device(&amlbt_dev);
    if (g_cmd_buf != NULL)
    {
        kfree(g_cmd_buf);
        g_cmd_buf = NULL;
    }
    if (g_bt_shutdown_func != NULL)
    {
        g_bt_shutdown_func = NULL;
    }
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
    return 0;
#endif
}

static int amlbt_suspend(struct platform_device *dev, pm_message_t state)
{
    int ret = 0;
    int wait_cnt = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    p_bt->input_key = 0;

    BTI("%s %#x,%#x\n", __func__, p_bt->firmware_start, p_bt->dr_state);

    if (p_bt->firmware_start && !(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        BTI("%s start\n", __func__);
#if 1
        while (!skb_queue_empty(&p_bt->dr_tx_skb_queue))
        {
            usleep_range(10000, 10000); //wait SENDING 1s
            wait_cnt++;
            if (wait_cnt > 100)
            {
                BTE("%s:%d suspend failed wait send!\n", __func__, __LINE__);
                return -EBUSY;
            }
        }
#endif
        if (p_bt->rx_work_wq != NULL)
        {
            flush_workqueue(p_bt->rx_work_wq);
        }
        amlbt_drv_state_set(BT_DRV_STATE_SUSPEND_ENTRY);
        ret = amlbt_suspend_fw(p_bt);
        if (ret != 0)
        {
            BTE("%s:%d entery lowpower failed \n", __func__, __LINE__);
            return -EBUSY;
        }
        amlbt_drv_state_set(BT_DRV_STATE_SUSPEND);
        amlbt_drv_state_clr(BT_DRV_STATE_SUSPEND_ENTRY);
    }
    BTI("%s end\n", __func__);
    return 0;
}

static int amlbt_resume(struct platform_device *dev)
{
    //unsigned long timeout = msecs_to_jiffies(2000);
    int ret = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    unsigned int key_value;

    BTI("%s %#x,%#x\n", __func__, p_bt->firmware_start, p_bt->dr_state);

    if (p_bt->firmware_start && !(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        if ((atomic_read(&g_wifi_pm.bus_suspend_cnt) != 0))
        {
            BTW("%s failed, start resume work!\n", __func__);
            amlbt_intf_queue_work(p_bt->resume_wq, &p_bt->resume_work);
        }
        else
        {
            amlbt_drv_state_set(BT_DRV_STATE_RESUME);
            amlbt_drv_state_clr(BT_DRV_STATE_SUSPEND);
            BTI("%s start\n", __func__);
#ifdef  CONFIG_AMLOGIC_GX_SUSPEND
            BTI("WAKE REASON %d\n", get_resume_method());
            if (((get_resume_method() != REMOTE_WAKEUP) && (get_resume_method() != BT_WAKEUP))
                                && (get_resume_method() != REMOTE_CUS_WAKEUP))
            {
                p_bt->input_key = 1;
            }
#endif
            ret = amlbt_resume_fw(p_bt);
            if (ret == -1)
            {
                BTE("%s:%d resume fw failed! \n", __func__, __LINE__);
                ret = 0; //SWPL-222378 use-after-free
            }
            amlbt_drv_state_clr(BT_DRV_STATE_RESUME);
        }
    }

    BTI("%s end\n", __func__);

    return ret;
}

static void amlbt_shutdown(struct platform_device *dev)
{
    BTI("%s \n", __func__);
}

static void amlbt_earlysuspend(struct early_suspend *h)
{
    BTI("%s \n", __func__);
}

static void amlbt_lateresume(struct early_suspend *h)
{
    int wait_cnt = 0;
    unsigned int reg_value = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    p_bt->input_key = 0;

    BTI("%s %#x,%#x\n", __func__, p_bt->firmware_start, p_bt->dr_state);

    if (p_bt->firmware_start && !(p_bt->dr_state & BT_DRV_STATE_RECOVERY))
    {
        while (p_bt->dr_state & BT_DRV_RESUME)
        {
            usleep_range(10000, 10000); //wait resume 1s
            wait_cnt++;
            if (wait_cnt > 100)
            {
                BTW("%s:%d amlbt_lateresume timeout!\n", __func__, __LINE__);
                break;
            }
        }

        amlbt_read_word(RG_AON_A24, USB_EP2, &reg_value);
        BTI("%s RG_AON_A24:%#x\n", __func__, reg_value);
        reg_value &= ~(1 << 26);
        amlbt_write_word(RG_AON_A24, reg_value, USB_EP2);
        amlbt_read_word(RG_AON_A24, USB_EP2, &reg_value);
        BTI("RG_AON_A24:%#x\n", reg_value);
    }
    BTI("%s end\n", __func__);
}
#if LINUX_VERSION_CODE > KERNEL_VERSION(4, 10, 0)
static int amlbt_bind_bus(void)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    if (g_udev == NULL)
    {
        BTE("g_udev is NULL");
        return -ENOMEM;
    }
    else
    {
        if (p_bt->link == NULL)
        {
            p_bt->link = device_link_add(&amlbt_device.dev, &g_udev->dev, DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
            if (p_bt->link == NULL)
            {
                BTE("Failed to create device link");
                return -ENOMEM;
            }
            else
            {
                BTI("Success to create device link");
            }
        }
    }
    return 0;
}

static struct device_link *find_device_link(struct device *consumer, struct device *supplier)
{
    struct device_link *link;

    list_for_each_entry(link, &consumer->links.suppliers, c_node)
    {
        if (link->supplier == supplier)
        {
            return link;
        }
    }

    return NULL;
}

static void amlbt_unbind_bus(void)
{
    struct device_link *link = NULL;

    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    if (p_bt->link != NULL)
    {
        if (g_udev && device_is_registered(&g_udev->dev))
        {
            link = find_device_link(&amlbt_device.dev, &g_udev->dev);
            BTI("find_device_link : %#x", (unsigned long)link);
        }
        if (link != NULL && link == p_bt->link)
        {
            device_link_del(p_bt->link);
            BTI("Success to del device link");
        }
        p_bt->link = NULL;
    }
}
#endif
static int amlbt_sw_reset(void)
{
    int ret = 0;

    ret = amlbt_write_word(REG_DEV_RESET, ((BIT_PHY|BIT_CPU)<<16)|(BIT_PHY|BIT_CPU), USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        goto error;
    }
    usleep_range(1000, 1000);
    ret = amlbt_write_word(REG_DEV_RESET, ((BIT_CPU)<<16)|(BIT_CPU), USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        goto error;
    }
    return ret;
error:
    return ret;
}

static void amlbt_get_manfdata(const char *ptr, const char *key)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    unsigned char (*target)[16] = NULL;
    size_t max_groups = 16;
    size_t max_bytes_per_group = 16;
    size_t len = strlen(ptr);
    size_t group = 0;
    size_t byte = 0;
    char sub_str[3] = {0};
    size_t i = 0;
    size_t g = 0;
    char line[256] = {0};
    char tmp[8];
    size_t pos = 0;
    size_t b = 0;

    if (strcmp(key, "W1UManfData") == 0)
        target = p_bt->new_manfdata;
    else if (strcmp(key, "PattData") == 0)
        target = p_bt->old_manfdata;
    else {
        BTE("amlbt_get_manfdata key value error!\n");
        return;
    }

    BTI("PTR %s len %zu", ptr, len);

    for (i = 0; i + 1 < len && group < max_groups; ) {
        if (ptr[i] == ' ') {
            group++;
            byte = 0;
            i++;
            continue;
        }

        if (byte >= max_bytes_per_group)
            break;

        sub_str[0] = ptr[i];
        sub_str[1] = ptr[i+1];
        target[group][byte++] = (unsigned char)simple_strtoul(sub_str, NULL, 16);
        i += 2;
    }

    p_bt->manfdata_len = group + 1;
    BTI("Parsed %zu groups", p_bt->manfdata_len);

    for (g = 0; g < p_bt->manfdata_len; g++) {
        memset(line, 0, sizeof(line));
        pos = 0;
        for (b = 0; b < max_bytes_per_group; b++) {
            if (b > 0 && target[g][b] == 0 && target[g][b-1] == 0)
                break;
            snprintf(tmp, sizeof(tmp), "%02X ", target[g][b]);
            pos += snprintf(line + pos, sizeof(line) - pos, "%s", tmp);
        }
        BTI("Group %zu: %s", g, line);
    }
}

static int parse_int_value(char *start, const char *key, int *value)
{
    size_t key_len = strlen(key);
    char *ptr = NULL;

    if (strncmp(start, key, key_len) == 0 && start[key_len] == '=')
    {
        ptr = (start + key_len + 1);
        if (strcmp(key, "W1UManfData") == 0 || strcmp(key, "PattData") == 0)
        {
            amlbt_get_manfdata(ptr, key);
        }
        else
        {
            *value = simple_strtol(ptr, NULL, 10);
        }
        return 1;
    }
    return 0;
}

static int amlbt_load_conf(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    const struct firmware *fw_entry = NULL;
    char *data;
    size_t len, pos = 0;

    BTI("Firmware load:%s\n", AML_BT_CONFIG_NAME);
    ret = request_firmware(&fw_entry, AML_BT_CONFIG_NAME, p_bt->dev_device);
    if (ret)
    {
        BTE("%s:%d Failed to load config file: %d\n", __func__, __LINE__, ret);
        return -EINVAL;
    }

    if (!fw_entry || !fw_entry->data)
    {
        BTE("Failed to load conf or data is empty\n");
        release_firmware(fw_entry);
        return -EINVAL;
    }

    data = (char *)fw_entry->data;
    len = fw_entry->size;

    // Manual parsing loop
    while (pos < len)
    {
        char *line_start = data + pos;
        char *line_end = strchr(line_start, '\n');  // Find end of line
        if (!line_end)
        {
            line_end = data + len;  // If no newline, this is the last line
        }

        *line_end = '\0';  // Null-terminate the current line

        // Parse known keys
        if (parse_int_value(line_start, "BtAntenna", &p_bt->antenna))
        {
            BTI("Parsed BtAntenna: %d\n", p_bt->antenna);
        }
        else if (parse_int_value(line_start, "FirmwareMode", &p_bt->fw_mode))
        {
            BTI("Parsed FirmwareMode: %d\n", p_bt->fw_mode);
        }
        else if (parse_int_value(line_start, "BtSink", &p_bt->bt_sink)) {
            BTI("Parsed BtSink: %d\n", p_bt->bt_sink);
        }
        else if (parse_int_value(line_start, "PtaEnable", &p_bt->pta_enable)) {
            BTI("Parsed PtaEnable: %d\n", p_bt->pta_enable);
        }
        else if (parse_int_value(line_start, "ChangePinMux", &p_bt->pin_mux))
        {
            BTI("Parsed ChangePinMux: %d\n", p_bt->pin_mux);
        }
        else if (parse_int_value(line_start, "BrDigitGain", &p_bt->br_digit_gain))
        {
            BTI("Parsed BrDigitGain: %d\n", p_bt->br_digit_gain);
        }
        else if (parse_int_value(line_start, "EdrDigitGain", &p_bt->edr_digit_gain))
        {
            BTI("Parsed EdrDigitGain: %d\n", p_bt->edr_digit_gain);
        }
        else if (parse_int_value(line_start, "Btfwlog", &p_bt->fw_log))
        {
            BTI("Parsed Btfwlog: %d\n", p_bt->fw_log);
        }
        else if (parse_int_value(line_start, "Btlog", &p_bt->driver_log))
        {
            BTI("Parsed Btlog: %d\n", p_bt->driver_log);
        }
        else if (parse_int_value(line_start, "Btfactory", &p_bt->factory))
        {
            BTI("Parsed Btfactory: %d\n", p_bt->factory);
        }
        else if (parse_int_value(line_start, "Manfcnt", &p_bt->manf_cnt))
        {
            BTI("Parsed Manfcnt: %d\n", p_bt->manf_cnt);
        }
        else if (parse_int_value(line_start, "W1UManfData", NULL))
        {
            BTI("Parsed W1UManfData len: %d\n", p_bt->manfdata_len);
        }
        else if (parse_int_value(line_start, "Btsystem", &p_bt->system))
        {
            BTI("Parsed Btsystem: %d\n", p_bt->system);
        }
        else if (parse_int_value(line_start, "BtIsolation", &p_bt->isolation))
        {
            BTI("Parsed isolatvalue: %d\n", p_bt->isolation);
        }
        else if (parse_int_value(line_start, "BtProject", &p_bt->project))
        {
            BTI("Parsed BtProject: %d\n", p_bt->project);
        }
        else if (parse_int_value(line_start, "PattData", NULL))
        {
            BTI("Parsed PattData: %d\n", p_bt->manfdata_len);
        }
        else if (parse_int_value(line_start, "BtLoop", &p_bt->loop_cnt))
        {
            BTI("Parsed BtLoop: %d\n", p_bt->loop_cnt);
        }
        else if (parse_int_value(line_start, "BTCOMM_Flag", &p_bt->comm_flag))
        {
            BTI("Parsed BTCOMM_Flag: %d\n", p_bt->comm_flag);
        }
        // Move to the next line
        pos = (line_end - data) + 1;
    }

    release_firmware(fw_entry);
    return 0;
}

static int amlbt_load_firmware(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    unsigned int reg = 0;
    const struct firmware *fw_entry = NULL;
    unsigned int iccm_size;
    unsigned int dccm_size;
    const char *fw_name = NULL;

    if (!amlbt_ft_mode)
    {
        fw_name = ((g_aml_device_id == W2u_C_PRODUCT_AMLOGIC_EFUSE) ? \
                AML_BT_REVC_FIRMWARE_NAME : AML_BT_FIRMWARE_NAME);
    }
    else
    {
        fw_name = ((g_aml_device_id == W2u_C_PRODUCT_AMLOGIC_EFUSE) ? \
                AML_BT_REVC_FIRMWARE_FT_NAME : AML_BT_FIRMWARE_FT_NAME);
    }
    BTI("Firmware load:%s g_aml_device_id %#x\n", fw_name, g_aml_device_id);
    ret = request_firmware(&fw_entry, fw_name, p_bt->dev_device);
    if (ret)
    {
        BTE("%s:%d Failed to load firmware: %d\n", __func__, __LINE__, ret);
        return ret;
    }
    BTI("Firmware [%#x,%#x,%#x,%#x,%#x,%#x,%#x,%#x]\n",
        fw_entry->data[0], fw_entry->data[1], fw_entry->data[2], fw_entry->data[3],
        fw_entry->data[4], fw_entry->data[5], fw_entry->data[6], fw_entry->data[7]);
    iccm_size = ((fw_entry->data[3]<<24)|(fw_entry->data[2]<<16)|(fw_entry->data[1]<<8)|(fw_entry->data[0]));
    dccm_size = ((fw_entry->data[7]<<24)|(fw_entry->data[6]<<16)|(fw_entry->data[5]<<8)|(fw_entry->data[4]));

    BTI("Firmware loaded successfully, iccm_size: %#x, dccm_size:%#x\n", iccm_size - ICCM_ROM_SIZE, dccm_size);

    p_bt->iccm_buf = &fw_entry->data[ICCM_ROM_SIZE + 8];
    p_bt->dccm_buf = &fw_entry->data[iccm_size + 8];
    p_bt->rom_buf = &fw_entry->data[8];

    amlbt_write_word(REG_RAM_PD_SHUTDWONW_SW, 0, USB_EP2);
    ret = amlbt_download_firmware(p_bt);
    release_firmware(fw_entry);
    if (ret != 0)
    {
        BTE("Download firmware failed!!\n");
        return ret;
    }
    amlbt_read_word(REG_DF_A194, USB_EP2, &reg);
    reg &= 0xfffffffc;
    reg |= (p_bt->isolation & 0x3);
    amlbt_write_word(REG_DF_A194, reg, USB_EP2);

    amlbt_read_word(REG_PMU_POWER_CFG, USB_EP2, &reg);
    reg &= 0xedffffff;
    reg |= ((p_bt->antenna << BIT_RF_NUM)|(p_bt->bt_sink << BT_SINK_MODE));
    amlbt_write_word(REG_PMU_POWER_CFG, reg, USB_EP2);

    amlbt_read_word(RG_AON_A53, USB_EP2, &reg);
    reg &= 0xf14f0000;
    reg |= ((p_bt->pin_mux << 20) | (p_bt->factory << 21) | (p_bt->system << 23) | (p_bt->project << 25) | (p_bt->pta_enable << 27));
    reg |= (((p_bt->edr_digit_gain & 0xff) << 8) | (p_bt->br_digit_gain & 0xff));
    amlbt_write_word(RG_AON_A53, reg, USB_EP2);

    amlbt_read_word(RG_AON_A55, USB_EP2, &reg);
    reg &= 0xffbfffff;
    reg |= (p_bt->comm_flag << 22);
    amlbt_write_word(RG_AON_A55, reg, USB_EP2);

    amlbt_read_word(RG_AON_A59, USB_EP2, &reg);
    reg &= 0xfffffffc;
    reg |= (p_bt->fw_log & 0x3);
    amlbt_write_word(RG_AON_A59, reg, USB_EP2);

    amlbt_write_manfdata_to_firmware(p_bt);
    p_bt->firmware_start = 1;

    p_bt->iccm_buf = NULL;
    p_bt->dccm_buf = NULL;
    p_bt->rom_buf = NULL;

    return 0;
}

static int amlbt_show_fw_debug_info(void)
{
    unsigned int value1 = 0, value2 = 0, value3 = 0;
    int ret = 0;
    unsigned char debug_fw[128] = {0}; //32 *int
    unsigned int *p_int;
    unsigned int i;

    ret = amlbt_read_word(REG_PMU_POWER_CFG, USB_EP2, &value1);
    BTI("PMU 0x00f03040:%#x \n", value1);
    if (ret != 0)
    {
        goto exit;
    }
    usleep_range(10000, 10000);
    ret = amlbt_read_word(REG_FW_PC, USB_EP2, &value1);
    value1 = (value1 >> 6);
    BTI("pc1 0x200034:%#x\n", value1);
    if (ret != 0)
    {
        goto exit;
    }
    usleep_range(10000, 10000);
    ret = amlbt_read_word(REG_FW_PC, USB_EP2, &value2);
    value2 = (value2 >> 6);
    BTI("pc2 0x200034:%#x\n", value2);
    if (ret != 0)
    {
        goto exit;
    }
    usleep_range(10000, 10000);
    ret = amlbt_read_word(REG_FW_PC, USB_EP2, &value3);
    value3 = (value3 >> 6);
    BTI("pc3 0x200034:%#x\n", value3);
    if (ret != 0)
    {
        goto exit;
    }
    if (value1 == value2 && value2 == value3)
    {
        ret = amlbt_read_sram(debug_fw,
                              (unsigned char *)(unsigned long)DEBUG_DCCM_ADDR,
                              sizeof(debug_fw), USB_EP2);
        if (ret != 0)
        {
            goto exit;
        }
        p_int = (unsigned int *)debug_fw;
        for (i = 0; i < sizeof(debug_fw) / 4; i++)
        {
            BTI("%#x: %#x \n", DEBUG_DCCM_ADDR+i*4, p_int[i]);
        }
    }

    return ret;
exit:
    return ret;
}

static void amlbt_chip_bt_power_on(void)
{
    int ret = 0;
    unsigned int reg = 0;

    //pull up bt_en
    ret = amlbt_aon_addr_bit_set(RG_AON_A09, 11);
    if (ret != 0)
    {
        goto error;
    }

    //check bt_en
    ret = amlbt_read_word(RG_AON_A07, USB_EP2, &reg);
    if (ret != 0)
    {
        goto error;
    }
    BTI("%#x: %#x\n", RG_AON_A07, reg);
    if (!(reg & BIT(11)))
    {
        ret = amlbt_aon_addr_bit_set(RG_AON_A07, 11);
        if (ret != 0)
        {
            goto error;
        }
    }
    //power on bt
    ret = amlbt_aon_addr_bit_set(RG_BT_PMU_A16, 1);
    if (ret != 0)
    {
        goto error;
    }
    usleep_range(10000, 10000);
    //check bt pmu state
    ret = amlbt_read_word(RG_BT_PMU_A30, USB_EP2, &reg);
    if (ret != 0)
    {
        goto error;
    }
    BTI("%#x: %#x\n", RG_BT_PMU_A30, reg);
    if ((reg & 0x0f) == PMU_ACT_MODE)   //bit 0~3, PMU ACTIVE
    {
        BTI("BT PMU OK\n");
    }
    else
    {
        BTE("BT PMU ERROR\n");
    }

    ret = amlbt_aon_addr_bit_clr(RG_BT_PMU_A16, 1);
    if (ret != 0)
    {
        goto error;
    }

    return ;
error:
    BTF("amlbt_chip_bt_power_on failed!");
}

static int amlbt_open(struct inode *inode, struct file *file)
{
    int ret = 0;
    BTI("%s, version:%s ftmode %d start %d\n", __func__, AML_W2U_VERSION, amlbt_ft_mode, amlbt_dev.firmware_start);

    file->private_data = &amlbt_dev;
    ret = amlbt_check_usb();
    if (ret != 0)
    {
        return nonseekable_open(inode, file);
    }
    if (amlbt_ft_mode && amlbt_dev.firmware_start)
    {
        BTI("%s FT MODE", __func__);
        return nonseekable_open(inode, file);
    }
    else if (amlbt_dev.firmware_start)
    {
        BTE("repetition open!");
        return nonseekable_open(inode, file);
    }
    else
    {
        amlbt_chip_bt_power_on();
        ret = amlbt_powersave_clear();
        if (ret != 0)
        {
            goto err_exit;
        }
        //stop bt cpu
        ret = amlbt_sw_reset();
        if (ret != 0)
        {
            goto err_exit;
        }

        if (amlbt_res_init(&amlbt_dev) != 0)
        {
            BTI("amlbt_res_init failed!\n");
            goto err_exit;
        }

        amlbt_load_conf(&amlbt_dev);
        ret = amlbt_load_firmware(&amlbt_dev);
        if (ret != 0)
        {
            BTI("amlbt_load_firmware failed!\n");
            goto err_buf;
        }
        ret = amlbt_aon_addr_bit_set(RG_AON_A52, 0);
        if (ret != 0)
        {
            goto err_buf;
        }

        ret = amlbt_register_interrupt_gpio(&amlbt_dev);
        if (ret != 0)
        {
            BTI("irq register failed!\n");
            goto err_buf;
        }

        ret = amlbt_write_word(REG_DEV_RESET, 0, USB_EP2);
        if (ret != 0)
        {
            BTI("start cpu failed!\n");
            goto err_buf;
        }
        ret = amlbt_show_fw_debug_info();
        if (ret != 0)
        {
            BTI("show fw failed!\n");
            goto err_buf;
        }
#if LINUX_VERSION_CODE > KERNEL_VERSION(4, 10, 0)
        ret = amlbt_bind_bus();
        if (ret != 0)
        {
            goto err_buf;
        }
#endif
        return nonseekable_open(inode, file);
    err_buf:
        amlbt_unregister_interrupt_gpio(&amlbt_dev);
        amlbt_res_deinit(&amlbt_dev);
    err_exit:
        return nonseekable_open(inode, file);
    }
}

static int amlbt_close(struct inode *inode, struct file *file)
{
    w2_usb_bt_new_t *p_bt = (w2_usb_bt_new_t *)file->private_data;

    if (p_bt->firmware_start && !amlbt_ft_mode)
    {
        BTI("%s, version:%s ftmode %d start %d\n", __func__, AML_W2U_VERSION, amlbt_ft_mode, p_bt->firmware_start);
        amlbt_intf_diag_rx_remain_print(p_bt);
        amlbt_show_fw_debug_info();
        p_bt->usb_irq_task_quit = 1;
        amlbt_unregister_interrupt_gpio(p_bt);
        //wait_for_completion(&p_bt->comp);
#if LINUX_VERSION_CODE > KERNEL_VERSION(4, 10, 0)
        amlbt_unbind_bus();
#endif
        amlbt_res_deinit(&amlbt_dev);
    }

    BTI("BT closed\n");
    return 0;
}

static int amlbt_split_event_packets_to_skb(w2_usb_bt_new_t *p_bt,
                                            unsigned char *evt_buf,
                                            unsigned int len)
{
    struct sk_buff *skb = NULL;
    unsigned int read_len = 0;
    unsigned int i = 0;
    unsigned char *p = evt_buf;
    int ret = 0;
    unsigned int push_len = 0;

    while (i < len)
    {
        read_len = 3 + p[2];
        push_len = read_len;
        read_len = (read_len + 3) & ~3;

        if (i + read_len > len)
        {
            BTE("%s: Event exceeds buffer [%u,%u,%u], %u > %u\n", __func__,
                i, push_len, read_len, i+read_len, len);
            return -EMSGSIZE;
        }

        /* coverity[var_assign:SUPPRESS] */
        /* coverity[alloc_fn:SUPPRESS] */
        skb = alloc_skb(read_len, GFP_KERNEL);
        if (!skb)
        {
            BTE("%s:%d alloc_skb Failed\n", __func__, __LINE__);
            ret = -ENOMEM;
            goto error;
        }
        /* coverity[noescape:SUPPRESS] */
        if (skb_tailroom(skb) < read_len) {
            BTE("%s skb_tailroom(skb) failed!\n", __func__);
            ret = -ENOSPC;
            goto error;
        }
        /* coverity[noescape:SUPPRESS] */
        if (skb_put_data(skb, p, push_len) == NULL)
        {
            BTE("%s: skb_put_data failed\n", __func__);
            ret = -EFAULT;
            goto error;
        }

        if (0 == amlbt_debug_filter_event(p))
        {
            amlbt_intf_skb_time(skb, i);
        }
        /* coverity[noescape:SUPPRESS] */
        if (p[0] == HCI_EVENT_PKT && p[1] == HCI_FWLOG_PKT)
        {
            amlbt_fwlog_add_queue(skb, p_bt);
        }
        else
        {
            skb_queue_tail(&p_bt->bt_rx_queue, skb);
        }
        p += read_len;
        i += read_len;
    }
    return 0;

error:
    if (skb) {
    /* coverity[noescape:SUPPRESS] */
        kfree_skb(skb);
    }
    /* coverity[leaked_storage:SUPPRESS] */
    return ret;
}

static int amlbt_split_acl_packets_to_skb(w2_usb_bt_new_t *p_bt,
                                          unsigned char *data_buf,
                                          unsigned int len)
{
    struct sk_buff *skb = NULL;
    unsigned int read_len = 0;
    unsigned int pkt_len = 0;
    unsigned int i = 0;
    unsigned char *p = data_buf;
    int ret = 0;

    while (i < len)
    {
        if (i + 8 > len)
        {
            BTE("%s: Not enough data for packet header [i=%u, len=%u]\n", \
                __func__, i, len);
            return -EMSGSIZE;
        }
        read_len = 5 + ((p[7] << 8) | (p[6]));
        pkt_len = 8 + ((p[7] << 8) | (p[6]));
        pkt_len = (pkt_len + 3) & ~3;
        if (read_len < 5)
        {
            BTE("%s: Invalid read_len: %u (should be >= 5)\n", \
                __func__, read_len);
            return -EINVAL;
        }
        if (i + pkt_len > len)
        {
            BTE("%s: Data exceeds buffer [%u,%u,%u], %u > %u\n",
                __func__, i, pkt_len, read_len, i+pkt_len, len);
            return -EMSGSIZE;
        }
        /* coverity[var_assign:SUPPRESS] */
        /* coverity[alloc_fn:SUPPRESS] */
        /* coverity[tainted_data:SUPPRESS] */
        skb = alloc_skb(read_len, GFP_KERNEL);
        if (!skb)
        {
            BTE("%s:%d alloc_skb Failed\n", __func__, __LINE__);
            ret = -ENOMEM;
            goto error;
        }
        /* coverity[noescape:SUPPRESS] */
        if (skb_tailroom(skb) < read_len) {
            BTE("%s skb_tailroom(skb) failed!\n", __func__);
            ret = -ENOSPC;
            goto error;
        }
        /* coverity[noescape:SUPPRESS] */
        if (skb_put_data(skb, p, 1) == NULL) //The type field is 4-byte aligned, but only one byte is actually used.
        {
            BTE("%s: skb_put_data failed\n", __func__);
            ret = -EFAULT;
            goto error;
        }
        p += 4;       //The type field is 4-byte aligned, but only one byte is actually used.
        /* coverity[noescape:SUPPRESS] */
        /* coverity[overflow_const:SUPPRESS] */
        if (skb_put_data(skb, p, read_len-1) == NULL)
        {
            BTE("%s: skb_put_data failed\n", __func__);
            ret = -EFAULT;
            goto error;
        }
        amlbt_intf_skb_time(skb, i);
        /* coverity[noescape:SUPPRESS] */
        skb_queue_tail(&p_bt->bt_rx_queue, skb);
        p -= 4;
        p += pkt_len;
        i += pkt_len;
    }

    return 0;

error:
    if (skb) {
    /* coverity[noescape:SUPPRESS] */
        kfree_skb(skb);
    }
    /* coverity[leaked_storage:SUPPRESS] */
    return ret;
}

static enum hrtimer_restart amlbt_hrtime(struct hrtimer *timer)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    if (p_bt->dr_state & BT_DRV_STATE_RECOVERY)
    {
        BTE("%s:%d bt recovery stop hrtime : %#x\n", __func__, __LINE__, p_bt->dr_state);
        return HRTIMER_NORESTART;
    }

    if (p_bt->dr_state & BT_DRV_STATE_WAIT_RECOVERY)
    {
        if (bus_state_detect.bus_err || \
                bus_state_detect.bus_reset_ongoing || \
                    bus_state_detect.is_recy_ongoing || \
                        (enum usb_udev_state)g_udev->state != USB_CONFIGURED)
        {
            if ((sched_clock() - p_bt->wait_start) >= MAX_TIMEOUT)
            {
                BTE("%s bus_err %d reset %d recy %d udev %d", __func__, bus_state_detect.bus_err, bus_state_detect.bus_reset_ongoing,
                    bus_state_detect.is_recy_ongoing, g_udev->state);
                amlbt_wakeup_lock();
                amlbt_drv_state_set(BT_DRV_STATE_RECOVERY);
                amlbt_drv_state_clr(BT_DRV_STATE_WAIT_RECOVERY);
            }
        }
        else
        {
            amlbt_wakeup_lock();
            amlbt_drv_state_set(BT_DRV_STATE_RECOVERY);
            amlbt_drv_state_clr(BT_DRV_STATE_WAIT_RECOVERY);
        }
    }

    if (p_bt->dr_state & BT_DRV_STATE_RECOVERY)
    {
        p_bt->usb_irq_task_quit = 1;
        BTI("%s bt close", __func__);
        wake_up_interruptible(&p_bt->rd_wait_queue);
        return HRTIMER_NORESTART;
    }

    p_bt->ktime = ktime_set(0, POLLING_LEVEL_3); // 8 millisecond
    hrtimer_start(timer, p_bt->ktime, HRTIMER_MODE_REL);

    return HRTIMER_RESTART;
}

static int amlbt_hrtimer_start(w2_usb_bt_new_t *p_bt)
{
    BTI("%s", __func__);
    p_bt->ktime = ktime_set(0, POLLING_LEVEL_3); // 8 millisecond
    hrtimer_start(&p_bt->poll_timer, p_bt->ktime, HRTIMER_MODE_REL);
    return 0;
}

static int amlbt_firmware_data_process(w2_usb_bt_new_t *p_bt)
{
    unsigned char *p_buf = p_bt->usb_rx_buf;
    gdsl_fifo_t read_fifo = {0};
    unsigned int reg = 0;
    unsigned int type_size = 0;
    unsigned int evt_size = 0;
    unsigned int data_size = 0;
    unsigned int i = 0;
    unsigned char read_reg[16] = {0};
    unsigned int key_value = 0;
    static unsigned char type_buff[FIFO_FW_RX_TYPE_LEN] = {0};
    static unsigned char fw_read_buff[USB_RX_Q_LEN*4] = {0};
    static unsigned char fw_data_buff[USB_RX_Q_LEN*4] = {0};
    int ret = 0;
    unsigned int q_len = 0;
    gdsl_fifo_t ro_fw_evt_fifo = *p_bt->fw_evt_fifo;
    gdsl_fifo_t ro_fw_type_fifo = *p_bt->fw_type_fifo;
    gdsl_fifo_t ro_fw_data_fifo = *p_bt->fw_data_fifo;

    p_bt->diag_res.work_cnt++;

    //check dr skb full
    spin_lock(&(p_bt->rx_queue_lock));
    q_len = skb_queue_len(&(p_bt->bt_rx_queue));
    spin_unlock(&(p_bt->rx_queue_lock));
    if (q_len > QUEUE_SIZE)
    {
        BTE("bt_rx_queue len %d wait \n", q_len);
        return 0;
    }

    //check fw gpio
    if (p_bt->input_key)
    {
        ret = amlbt_read_word(RG_AON_A17, USB_EP2, &key_value);
        if (ret != 0)
        {
            BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
            return -EFAULT;
        }
        //BTI("RG_AON_A17 %#x", key_value);
        key_value = (key_value >> 5) & 0x3;
        //BTI("key_value %#x", key_value);
        if (key_value != 0)
        {
            get_btwakeup_work(key_value);
        }
    }

    p_bt->fw_type_fifo->w = (unsigned char *)(unsigned long)((p_buf[35]<<24)|(p_buf[34]<<16)|(p_buf[33]<<8)|p_buf[32]);
    if (p_bt->fw_type_fifo->w == p_bt->fw_type_fifo->r) // no data
    {
        return 0;
    }
    memset(type_buff, 0, sizeof(type_buff));
    p_bt->fw_evt_fifo->w = (unsigned char *)(unsigned long)((p_buf[39]<<24)|(p_buf[38]<<16)|(p_buf[37]<<8)|p_buf[36]);
    p_bt->fw_data_fifo->w = (unsigned char *)(unsigned long)((p_buf[19]<<24)|(p_buf[18]<<16)|(p_buf[17]<<8)|p_buf[16]);
    p_bt->sink_mode = ((p_buf[23]<<24)|(p_buf[22]<<16)|(p_buf[21]<<8)|p_buf[20]);
    if (((unsigned long)p_bt->fw_type_fifo->w > FIFO_FW_RX_TYPE_LEN) ||
                ((unsigned long)p_bt->fw_evt_fifo->w > FIFO_FW_EVT_LEN) ||
                    ((unsigned long)p_bt->fw_data_fifo->w > FIFO_FW_DATA_LEN))
    {
        amlbt_show_fw_debug_info();
        BTF("%s fw_type_fifo->w:%#x fw_type_fifo->r:%#x", __func__, p_bt->fw_type_fifo->w, p_bt->fw_type_fifo->r);
        BTF("%s fw_evt_fifo->w:%#x fw_evt_fifo->r:%#x", __func__, p_bt->fw_evt_fifo->w, p_bt->fw_evt_fifo->r);
        BTF("%s fw_data_fifo->w:%#x fw_data_fifo->r:%#x", __func__, p_bt->fw_data_fifo->w, p_bt->fw_data_fifo->r);
        return -1;
    }

    BTD("dp1 type:w %#lx, r %#lx\n", (unsigned long)p_bt->fw_type_fifo->w, (unsigned long)p_bt->fw_type_fifo->r);
    BTD("dp1 evt:w %#lx, r %#lx\n", (unsigned long)p_bt->fw_evt_fifo->w, (unsigned long)p_bt->fw_evt_fifo->r);
    BTD("dp1 data:w %#lx, r %#lx\n", (unsigned long)p_bt->fw_data_fifo->w, (unsigned long)p_bt->fw_data_fifo->r);

    //copy type fifo
    read_fifo.base_addr = &p_buf[FIFO_FW_RX_TYPE_ADDR - HI_USB_EVENT_Q_ADDR];
    read_fifo.r = p_bt->fw_type_fifo->r;
    read_fifo.w = p_bt->fw_type_fifo->w;
    read_fifo.size = FIFO_FW_RX_TYPE_LEN;

    type_size = gdsl_fifo_get_data(&read_fifo, type_buff, FIFO_FW_RX_TYPE_LEN);
    for (i = 0; i < type_size; i += 4)
    {
        if (type_buff[i] != HCI_ACLDATA_PKT && type_buff[i] != HCI_EVENT_PKT && type_buff[i] != HCI_ISO_PKT)
        {
            BTE("%s:%d type error!\n", __func__, __LINE__);
            BTE("type_size:%d, i :%d, type_buff:[%#x,%#x,%#x,%#x]", type_size, i,
                type_buff[i], type_buff[i+1], type_buff[i+2], type_buff[i+3]);
            BTE("fw_type_fifo->w:%#x fw_type_fifo->r:%#x", p_bt->fw_type_fifo->w, p_bt->fw_type_fifo->r);
            BTE("fw_evt_fifo->w:%#x fw_evt_fifo->r:%#x", p_bt->fw_evt_fifo->w, p_bt->fw_evt_fifo->r);
            BTE("fw_data_fifo->w:%#x fw_data_fifo->r:%#x", p_bt->fw_data_fifo->w, p_bt->fw_data_fifo->r);
            return -1;
        }
    }
    BTP("T %d:w %#lx, r %#lx\n", type_size, (unsigned long)p_bt->fw_type_fifo->w, (unsigned long)p_bt->fw_type_fifo->r);
    BTP("[%#x,%#x,%#x,%#x]\n", type_buff[0], type_buff[4], type_buff[8], type_buff[12]);
    p_bt->fw_type_fifo->r = read_fifo.r;

    reg = (((unsigned int)(unsigned long)read_fifo.r) & 0xff);
    read_reg[0] = (reg & 0xff);
    read_reg[1] = ((reg >> 8) & 0xff);
    read_reg[2] = ((reg >> 16) & 0xff);
    read_reg[3] = ((reg >> 24) & 0xff);

    //copy event fifo
    if (p_bt->fw_evt_fifo->w != p_bt->fw_evt_fifo->r)
    {
        read_fifo.base_addr = &p_buf[FIFO_FW_EVT_ADDR - HI_USB_EVENT_Q_ADDR];
        read_fifo.r = p_bt->fw_evt_fifo->r;
        read_fifo.w = p_bt->fw_evt_fifo->w;
        read_fifo.size = FIFO_FW_EVT_LEN;
        evt_size = gdsl_fifo_get_data(&read_fifo, fw_read_buff, FIFO_FW_EVT_LEN);
    }
    BTP("E:w %#lx, r %#lx\n", (unsigned long)p_bt->fw_evt_fifo->w, (unsigned long)p_bt->fw_evt_fifo->r);
    if (evt_size)
    {
        p_bt->diag_res.event_cnt++;
        if (evt_size > FIFO_FW_EVT_LEN)
        {
            BTE("evt_size %#x \n", evt_size);
            return -1;
        }

        BTP("E: %d, %#x,%#x\n",evt_size, fw_read_buff[4], fw_read_buff[5]);

        if (-1 == amlbt_split_event_packets_to_skb(p_bt, fw_read_buff, evt_size))
        {
            return -1;
        }
        p_bt->fw_evt_fifo->r = read_fifo.r;
    }
    reg = (((unsigned int)(unsigned long)p_bt->fw_evt_fifo->r) & 0x1fff);
    read_reg[4] = (reg & 0xff);
    read_reg[5] = ((reg >> 8) & 0xff);
    read_reg[6] = ((reg >> 16) & 0xff);
    read_reg[7] = ((reg >> 24) & 0xff);

    //copy data fifo
    if (p_bt->fw_data_fifo->w != p_bt->fw_data_fifo->r)
    {
        ret = amlbt_read_sram(&fw_data_buff[0],
                                              (unsigned char *)(unsigned long)(FIFO_FW_DATA_ADDR), FIFO_FW_DATA_LEN,
                                              USB_EP2);
        if (ret == -1)
        {
            BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
            return -EFAULT;
        }
        else if (ret == -2)
        {
            *p_bt->fw_evt_fifo = ro_fw_evt_fifo;
            *p_bt->fw_type_fifo =  ro_fw_type_fifo;
            *p_bt->fw_data_fifo = ro_fw_data_fifo;
            BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
            return -2;
        }
        read_fifo.base_addr = fw_data_buff;
        read_fifo.r = p_bt->fw_data_fifo->r;
        read_fifo.w = p_bt->fw_data_fifo->w;
        read_fifo.size = FIFO_FW_DATA_LEN;
        data_size = gdsl_fifo_get_data(&read_fifo, fw_read_buff, FIFO_FW_DATA_LEN);
    }
    BTP("A :w %#lx, r %#lx\n", (unsigned long)p_bt->fw_data_fifo->w, (unsigned long)p_bt->fw_data_fifo->r);
    if (data_size)
    {
        if (data_size > FIFO_FW_DATA_LEN)
        {
            BTE("data_size %#x \n", data_size);
            return -1;
        }

        BTP("event: %d, %#x,%#x\n",data_size, fw_read_buff[6], fw_read_buff[7]);

        if (-1 == amlbt_split_acl_packets_to_skb(p_bt, fw_read_buff, data_size))
        {
            return -1;
        }
        p_bt->fw_data_fifo->r = read_fifo.r;
    }

    reg = (((unsigned int)(unsigned long)p_bt->fw_data_fifo->r) & 0x1fff);
    read_reg[12] = (reg & 0xff);
    read_reg[13] = ((reg >> 8) & 0xff);
    read_reg[14] = ((reg >> 16) & 0xff);
    read_reg[15] = ((reg >> 24) & 0xff);

    ret = amlbt_write_sram(&read_reg[0], (unsigned char *)(unsigned long)(FIFO_FW_RX_TYPE_R), sizeof(read_reg), USB_EP2);
    if (ret == -1)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        return ret;
    }
    else if (ret == -2)
    {
        *p_bt->fw_evt_fifo = ro_fw_evt_fifo;
        *p_bt->fw_type_fifo =  ro_fw_type_fifo;
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        return -2;
    }

    wake_up_interruptible(&p_bt->rd_wait_queue);

    return 0;
}

static int amlbt_drv_state_process(w2_usb_bt_new_t *p_bt)
{
    int ret = BT_DRV_NONE;

    if (p_bt->usb_irq_task_quit)
    {
        BTW("%s:%d usb_irq_task_quit == 1!\n", __func__, __LINE__);
        ret = BT_DRV_CLOSED;
        goto exit;
    }

    if (p_bt->dr_state & BT_DRV_STATE_WAIT_RECOVERY)
    {
        ret = BT_DRV_WAIT_RECOVERY;
        goto exit;
    }

    if (p_bt->dr_state & BT_DRV_STATE_RECOVERY)
    {
        ret = BT_DRV_CLOSED;
    }

    if ((p_bt->dr_state & BT_DRV_STATE_SUSPEND_ENTRY) || \
           (p_bt->dr_state & BT_DRV_STATE_SUSPEND))
    {
        ret = BT_DRV_SUSPEND;
        goto exit;
    }
    if (p_bt->dr_state & BT_DRV_STATE_RESUME)
    {
        ret = BT_DRV_RESUME;
        goto exit;
    }
exit:
    return ret;
}

static void amlbt_get_poll_total_data(void)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    //process data
    int actual_length = 0;
    int ret = 0;
    int err = 0;
    unsigned char *data;

    ret = amlbt_drv_state_process(p_bt);

    if (ret == BT_DRV_NONE)
    {
        mutex_lock(&p_bt->bt_debug_mutex);
        ret = amlbt_read_sram(p_bt->usb_rx_buf, (unsigned char *)(unsigned long)HI_USB_EVENT_Q_ADDR, POLL_TOTAL_LEN, USB_EP2);
        if (ret != 0)
        {
            BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
            p_bt->usb_rx_len = 0;
            mutex_unlock(&p_bt->bt_debug_mutex);
            return ;
        }
        p_bt->usb_rx_len = POLL_TOTAL_LEN;
        data = p_bt->usb_rx_buf;
        actual_length = p_bt->usb_rx_len;
        if (actual_length == POLL_TOTAL_LEN)
        {
            err = amlbt_firmware_data_process(p_bt);
            if (err == -1)
            {
                BTE("%s:%d Failed : %d\n", __func__, __LINE__, err);
                amlbt_drv_state_set(BT_DRV_STATE_RECOVERY);
                mutex_unlock(&p_bt->bt_debug_mutex);
                wake_up_interruptible(&p_bt->rd_wait_queue);
                return ;
            }
        }
        else
        {
            BTE("%s:%d usb rx data length not match!!, %d\n", __func__, __LINE__, actual_length);
        }
        p_bt->usb_rx_len = 0;
        mutex_unlock(&p_bt->bt_debug_mutex);
    }
    else if (ret == BT_DRV_CLOSED)
    {
        BTW("%s:%d BT_DRV_CLOSED!\n", __func__, __LINE__);
    }
    else if (ret == BT_DRV_SUSPEND || ret == BT_DRV_RESUME || ret == BT_DRV_WAIT_RECOVERY)
    {
        BTA("%s:%d BT_DRV_SUSPEND or BT_DRV_RESUME!\n", __func__, __LINE__);
    }
}

static void amlbt_usb_fw_rx_work(struct work_struct *work)
{
    int cnt = 0;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;

    while ((cnt++ < p_bt->loop_cnt))
    {
        amlbt_get_poll_total_data();
    }
}

static int amlbt_download_firmware(w2_usb_bt_new_t *p_bt)
{
    int ret = 0;
    unsigned int retry = 0;
    unsigned int offset = 0;
    unsigned int remain_len = 0;
    unsigned int iccm_base_addr = BT_ICCM_AHB_BASE + ICCM_ROM_SIZE;
    unsigned int dccm_base_addr = BT_DCCM_AHB_BASE;
#ifdef ROM_CHECK
    unsigned int rom_base_addr = BT_ICCM_AHB_BASE;
#endif
    uint8_t *check_buf = kzalloc(DOWNLOAD_SIZE, GFP_DMA|GFP_ATOMIC);

    if (check_buf == NULL)
    {
        BTF("amlbt_download_firmware check_buf alloc failed!!!\n");
        return -1;
    }
    memset(check_buf, 0, DOWNLOAD_SIZE);
    //rom check
#ifdef ROM_CHECK
    remain_len = ICCM_ROM_SIZE;
    while (offset < ICCM_ROM_SIZE)
    {
        if (remain_len < DOWNLOAD_SIZE)
        {
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)rom_base_addr, remain_len, USB_EP2);
            if (memcmp(check_buf, &p_bt->rom_buf[offset], remain_len))
            {
                BTE("Firmware rom check2 error! addr %#x offset %#x, retry:%d\n",
                    rom_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += remain_len;
            rom_base_addr += remain_len;
            BTD("amlbt_download_firmware rom1 offset %#x, write_len %#x\n", offset, remain_len);
        }
        else
        {
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)rom_base_addr, DOWNLOAD_SIZE, USB_EP2);
            if (memcmp(check_buf, &p_bt->rom_buf[offset], DOWNLOAD_SIZE))
            {
                BTE("Firmware rom check error! addr %#x offset %#x, retry:%d\n",
                    rom_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += DOWNLOAD_SIZE;
            remain_len -= DOWNLOAD_SIZE;
            rom_base_addr += DOWNLOAD_SIZE;
        }
    }
    BTI("Firmware rom check pass, offset %#x\n", offset);
#endif
    //download bt iccm
    remain_len = ICCM_SIZE;
    offset = 0;
    retry = 0;
    BTI("amlbt_download_firmware:iccm size %#x, remain_len %#x\n", ICCM_SIZE, remain_len);
    while (offset < ICCM_SIZE)
    {
        if (remain_len < DOWNLOAD_SIZE)
        {
            BTD("amlbt_download_firmware iccm1 offset %#x, addr %#x\n", offset, iccm_base_addr);
            amlbt_write_sram((unsigned char *)&p_bt->iccm_buf[offset], (unsigned char *)(unsigned long)iccm_base_addr, remain_len, USB_EP2);
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)iccm_base_addr, remain_len, USB_EP2);
            if (memcmp(check_buf, &p_bt->iccm_buf[offset], remain_len))
            {
                BTE("Firmware iccm check2 error! addr %#x offset %#x retry\n",
                    iccm_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += remain_len;
            iccm_base_addr += remain_len;
            BTD("amlbt_download_firmware iccm1 offset %#x, write_len %#x\n", offset, remain_len);
        }
        else
        {
            BTD("amlbt_download_firmware iccm2 offset %#x, write_len %#x, addr %#x\n", offset, DOWNLOAD_SIZE, iccm_base_addr);
            amlbt_write_sram((unsigned char *)&p_bt->iccm_buf[offset], (unsigned char *)(unsigned long)iccm_base_addr, DOWNLOAD_SIZE, USB_EP2);
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)iccm_base_addr, DOWNLOAD_SIZE, USB_EP2);
            if (memcmp(check_buf, &p_bt->iccm_buf[offset], DOWNLOAD_SIZE))
            {
                BTE("Firmware iccm check error! addr %#x offset %#x retry\n",
                    iccm_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += DOWNLOAD_SIZE;
            remain_len -= DOWNLOAD_SIZE;
            iccm_base_addr += DOWNLOAD_SIZE;
        }
        BTD("amlbt_download_firmware iccm remain_len %#x\n", remain_len);
    }

    BTI("Firmware iccm check pass, offset %#x\n", offset);
    offset = 0;
    retry = 0;
    remain_len = DCCM_SIZE;
    //download bt dccm
    BTI("amlbt_download_firmware:dccm size %#x, remain_len %#x\n", DCCM_SIZE, remain_len);
    while (offset < DCCM_SIZE)
    {
        if (remain_len < DOWNLOAD_SIZE)
        {
            BTD("amlbt_download_firmware dccm1 offset %#x, addr %#x\n", offset, dccm_base_addr);
            amlbt_write_sram((unsigned char *)&p_bt->dccm_buf[offset], (unsigned char *)(unsigned long)dccm_base_addr, remain_len, USB_EP2);
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)dccm_base_addr, remain_len, USB_EP2);
            if (memcmp(check_buf, &p_bt->dccm_buf[offset], remain_len))
            {
                BTE("Firmware dccm check2 error! addr %#x offset %#x retry\n",
                    dccm_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += remain_len;
            dccm_base_addr += remain_len;
            BTD("amlbt_download_firmware dccm1 offset %#x, write_len %#x\n", offset, remain_len);
        }
        else
        {
            BTD("amlbt_download_firmware dccm2 offset %#x, write_len %#x, addr%#x\n", offset, DOWNLOAD_SIZE, dccm_base_addr);
            amlbt_write_sram((unsigned char *)&p_bt->dccm_buf[offset], (unsigned char *)(unsigned long)dccm_base_addr, DOWNLOAD_SIZE, USB_EP2);
            amlbt_read_sram(check_buf, (unsigned char *)(unsigned long)dccm_base_addr, DOWNLOAD_SIZE, USB_EP2);
            if (memcmp(check_buf, &p_bt->dccm_buf[offset], DOWNLOAD_SIZE))
            {
                BTE("Firmware dccm check error! addr %#x offset %#x retry\n",
                    dccm_base_addr, offset, retry);
                if (retry < MAX_DOWNLOAD_RETRY)
                {
                    retry++;
                    continue;
                }
                ret = -1;
                goto error;
            }
            offset += DOWNLOAD_SIZE;
            remain_len -= DOWNLOAD_SIZE;
            dccm_base_addr += DOWNLOAD_SIZE;
        }
        BTD("amlbt_download_firmware dccm remain_len %#x \n", remain_len);
    }
    BTI("Firmware dccm check pass, offset %#x\n", offset);
error:
    kfree(check_buf);
    return ret;
}

static int amlbt_send_hci_cmd(w2_usb_bt_new_t *p_bt, struct sk_buff *skb, unsigned int len)
{
    int ret = 0;
    unsigned int val = 0;
    gdsl_fifo_t t_fifo;
    BTA("%s, len %d \n", __func__, len);

    if (p_bt->tx_cmd_fifo == NULL)
    {
        BTE("%s: p_bt->tx_cmd_fifo NULL!!!!\n", __func__);
        goto err_exit;
    }
    t_fifo = *p_bt->tx_cmd_fifo;

    len = ((len + 3) & 0xFFFFFFFC);//Keep 4 bytes aligned
    BTA("%s, Actual length %d \n", __func__, len);
    //step 1: Update the command FIFO read pointer
    ret = amlbt_read_word(FIFO_FW_CMD_R, USB_EP2, &val);
    BTA("cmd r %#x\n", val);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        goto err_exit;
    }
    t_fifo.r = (unsigned char *)(unsigned long)val;
    //step 3: Write HCI commands to WiFi SRAM
    ret = gdsl_write_data_by_ep(&t_fifo, skb->data, len, USB_EP2);
    //step 4: Update the write pointer and write to WiFi SRAM
    if (ret < 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        goto err_exit;
    }

    BTA("before write:r:%#lx, w:%#lx\n", (unsigned long)p_bt->tx_cmd_fifo->r, (unsigned long)p_bt->tx_cmd_fifo->w);

    ret = amlbt_write_word(FIFO_FW_CMD_W, (unsigned long)t_fifo.w & 0xfff, USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        goto err_exit;
    }
    *p_bt->tx_cmd_fifo = t_fifo;
    BTP("len %#x:w %#lx, r %#lx\n", len, (unsigned long)p_bt->tx_cmd_fifo->w, (unsigned long)p_bt->tx_cmd_fifo->r);
    p_bt->diag_res.cmd_cnt++;
    amlbt_intf_diag_add(p_bt,
                        HCI_COMMAND_PKT,
                        (unsigned int)(unsigned long)p_bt->tx_cmd_fifo->w,
                        (unsigned int)(unsigned long)p_bt->tx_cmd_fifo->r,
                        skb,
                        0,
                        p_bt->diag_res.cmd_cnt);

    return ret;
err_exit:
    return ret;
}

static unsigned int amlbt_get_tx_prio(gdsl_tx_q_t *p_fifo, unsigned int acl_handle)
{
    unsigned int prio = 0;
    unsigned int i = 0;
    unsigned int find = 0;

    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        if (p_fifo[i].tx_q_dev_index == acl_handle/* && p_fifo[i].tx_q_status == GDSL_TX_Q_USED*/)
        {
            if (p_fifo[i].tx_q_prio >= prio)
            {
                prio = p_fifo[i].tx_q_prio;
                find = 1;
            }
        }
    }

    if (!find)
    {
        prio = TX_Q_MAX_PRIO;
    }

    return prio;
}


static int amlbt_send_hci_data(w2_usb_bt_new_t *p_bt, struct sk_buff *skb, unsigned int len)
{
    int ret = 0;
    unsigned int i = 0;
    unsigned int used_cnt = 0;
    unsigned int acl_handle = (((skb->data[1] << 8) | skb->data[0]) & 0xfff);
    unsigned int prio = 0;
    unsigned int tx_q_prio[USB_TX_Q_NUM] = {0};
    unsigned int tx_q_index[USB_TX_Q_NUM] = {0};
    unsigned int tx_q_status[USB_TX_Q_NUM] = {0};
    unsigned int tx_buff[USB_TX_Q_NUM * 4] = {0};//prio, index, status
    gdsl_tx_q_t ro_tx_q = *p_bt->tx_q;
    BTA("%s, len:%d\n", __func__, len);

    ret = amlbt_read_sram((unsigned char *)tx_buff, (unsigned char *)p_bt->tx_q[0].tx_q_prio_addr,
                                          sizeof(tx_buff), USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        USB_END_LOCK();
        goto err_exit;
    }
    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        tx_q_prio[i] = tx_buff[i*4];
        tx_q_index[i]  = tx_buff[i*4+1];
        tx_q_status[i]   = tx_buff[i*4+2];
    }
    BTA("P %#x,%#x,%#x,%#x,%#x,%#x,%#x,%#x\n", tx_q_prio[0],tx_q_prio[1],tx_q_prio[2],tx_q_prio[3],
        tx_q_prio[4],tx_q_prio[5],tx_q_prio[6],tx_q_prio[7]);
    BTA("A %#x,%#x,%#x,%#x,%#x,%#x,%#x,%#x\n", tx_q_index[0],tx_q_index[1],tx_q_index[2],tx_q_index[3],
        tx_q_index[4],tx_q_index[5],tx_q_index[6],tx_q_index[7]);
    BTA("S %#x,%#x,%#x,%#x,%#x,%#x,%#x,%#x\n", tx_q_status[0],tx_q_status[1],tx_q_status[2],tx_q_status[3],
        tx_q_status[4],tx_q_status[5],tx_q_status[6],tx_q_status[7]);
    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        if (tx_q_status[i] == GDSL_TX_Q_COMPLETE)
        {
            tx_q_index[i] = 0;
            tx_q_status[i] = GDSL_TX_Q_UNUSED;
            tx_q_prio[i] = TX_Q_MAX_PRIO;
        }

        if (tx_q_status[i] == GDSL_TX_Q_USED)
        {
            used_cnt++;
        }
    }

    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        p_bt->tx_q[i].tx_q_dev_index = tx_q_index[i];
        p_bt->tx_q[i].tx_q_status = tx_q_status[i];
        p_bt->tx_q[i].tx_q_prio = tx_q_prio[i];
    }

    for (i = 0; i < USB_TX_Q_NUM; i++)
    {
        if (p_bt->tx_q[i].tx_q_status == GDSL_TX_Q_UNUSED)
        {
            break;
        }
    }

    if (i == USB_TX_Q_NUM)
    {
        BTE("%s: hci data space invalid!!!!\n", __func__);
        for (i = 0; i < USB_TX_Q_NUM; i++)
        {
            BTI("[%#x,%#x,%#x]", (unsigned int)p_bt->tx_q[i].tx_q_prio,
                    (unsigned int)p_bt->tx_q[i].tx_q_dev_index,
                    (unsigned int)p_bt->tx_q[i].tx_q_status);
            BTI("{%#x,%#x,%#x}", tx_q_prio[i], tx_q_index[i],tx_q_status[i]);
        }
        return 0;
    }
    ro_tx_q = *p_bt->tx_q;

    prio = amlbt_get_tx_prio(p_bt->tx_q, acl_handle);

    p_bt->tx_q[i].tx_q_prio = (++prio & TX_Q_MAX_PRIO);
    p_bt->tx_q[i].tx_q_dev_index = acl_handle;
    p_bt->tx_q[i].tx_q_status = GDSL_TX_Q_USED;


    len = (len + 3) & ~3;
    ret = amlbt_write_sram(skb->data, p_bt->tx_q[i].tx_q_addr, len, USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        USB_END_LOCK();
        *p_bt->tx_q = ro_tx_q;
        goto err_exit;
    }

    tx_buff[0] = p_bt->tx_q[i].tx_q_prio;
    tx_buff[1] = p_bt->tx_q[i].tx_q_dev_index;
    tx_buff[2] = p_bt->tx_q[i].tx_q_status;
    tx_buff[3] = 0;

    BTA("TX:%d,%d,%#x,%#x\n", i, len, acl_handle, p_bt->tx_q[i].tx_q_prio);
    ret = amlbt_write_sram((unsigned char *)&tx_buff[0], (unsigned char *)p_bt->tx_q[i].tx_q_prio_addr,
                                      sizeof(unsigned int)*4, USB_EP2);
    if (ret != 0)
    {
        BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
        *p_bt->tx_q = ro_tx_q;
        goto err_exit;
    }
    p_bt->diag_res.acl_cnt++;
    amlbt_intf_diag_add(p_bt,
                        HCI_ACLDATA_PKT,
                        i,
                        used_cnt,
                        skb,
                        0,
                        p_bt->diag_res.acl_cnt);

    return 0;
err_exit:
    return ret;
}

static void amlbt_tx_dequeue_func(struct work_struct *work)
{
    struct sk_buff *skb = NULL;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    int ret = 0;
    unsigned char *p;

    while (!skb_queue_empty(&p_bt->dr_tx_skb_queue))
    {
        spin_lock(&(p_bt->dr_tx_skb_queue_lock));
        skb = __skb_dequeue(&p_bt->dr_tx_skb_queue);
        spin_unlock(&(p_bt->dr_tx_skb_queue_lock));

        if (skb)
        {
            if (skb->len < 1 || skb->len-1 > HCI_MAX_FRAME_SIZE) {
                BTE("%s: invalid skb length %d\n", __func__, skb->len);
                kfree_skb(skb);
                continue;
            }
            p = skb->data;
            skb_pull(skb, 1);
            BTP("%s skb %p len %d", __func__, skb, skb->len);
            //memcpy(data_buf, &skb->data[1], skb->len-1);
            if (*p == HCI_COMMAND_PKT)
            {
                //Record remote control RPA information for shutdown wake-up
                if (p[1] == (HCI_RESOLVING_LIST_CMD & 0xff) && p[2] == ((HCI_RESOLVING_LIST_CMD >> 8) & 0xff))
                {
                    amlbt_add_rpa_list(&p[4]);
                }
                ret = amlbt_send_hci_cmd(p_bt, skb, skb->len);
                if (ret != 0)
                {
                    BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
                    goto exit;
                }
            }
            else if (*p == HCI_ACLDATA_PKT || *p == HCI_ISO_PKT)
            {
                ret = amlbt_send_hci_data(p_bt, skb, skb->len);
                if (ret != 0)
                {
                    BTE("%s:%d Failed : %d\n", __func__, __LINE__, ret);
                    goto exit;
                }
            }
            kfree_skb(skb);
        }
        else
        {
            BTE("%s:%d p_bt->dr_tx_skb_queue NULL!\n", __func__, __LINE__);
            goto exit;
        }
    }
    //amlbt_drv_state_clr(BT_DRV_STATE_SENDING);
    return ;
exit:
    if (skb)
    {
        kfree_skb(skb);
    }
    if (!(p_bt->dr_state & BT_DRV_STATE_WAIT_RECOVERY))
    {
        amlbt_drv_state_set(BT_DRV_STATE_RECOVERY);
        //amlbt_drv_state_clr(BT_DRV_STATE_SENDING);
    }
    return ;
}

static int amlbt_tx_enqueue(unsigned int type, unsigned char *buff, unsigned int size, struct sk_buff_head *skb_queue)
{
    struct sk_buff *skb = NULL;
    unsigned char *ptr = NULL;
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    unsigned char type_byte;
    int ret = 0;

    BTP("%s size %d\n", __func__, size);

    // use size + 1Bit type alloc skb
    /* coverity[var_assign:SUPPRESS] */
    /* coverity[alloc_fn:SUPPRESS] */
    skb = alloc_skb(size+1, GFP_KERNEL);
    if (!skb)
    {
        BTF("Failed to allocate skb for cmd \n");
        goto out;
    }

    /* coverity[noescape:SUPPRESS] */
    if (skb_tailroom(skb) < size + 1) {
        BTE("%s skb_tailroom(skb) failed!\n", __func__);
        ret = -ENOSPC;
        goto free_skb;
    }

    // copy type to skb buf
    type_byte = (unsigned char)type;
    /* coverity[noescape:SUPPRESS] */
    ptr = skb_put_data(skb, &type_byte, sizeof(unsigned char));
    if (!ptr)
    {
        BTE("%s:%d Failed to copy data to skb\n", __func__, __LINE__);
        ret = -EFAULT;
        goto free_skb;
    }
    // copy data to skb buf use size
    ptr = skb_put_data(skb, buff, size);
    if (!ptr)
    {
        BTE("%s:%d Failed to copy data to skb\n", __func__, __LINE__);
        ret = -EFAULT;
        goto free_skb;
    }
    // skb_queue_tail() takes ownership
    // add skb to queue
    spin_lock(&p_bt->dr_tx_skb_queue_lock);
    /*
     * Describe the reason for the coverity ignore.
    */
    /* coverity[leaked_storage:SUPPRESS] */
    __skb_queue_tail(skb_queue, skb);
    spin_unlock(&p_bt->dr_tx_skb_queue_lock);

    return 0;
free_skb:
    /* coverity[noescape:SUPPRESS] */
    kfree_skb(skb);
out:
    /* coverity[leaked_storage:SUPPRESS] */
    return ret;
}

static ssize_t amlbt_write(struct file *file_p,
                                     const char __user *buf_p,
                                     size_t count,
                                     loff_t *pos_p)
{
    //int ret = 0;
    int i = 0;
    static unsigned int w_type = 0;
    w2_usb_bt_new_t *p_bt = (w2_usb_bt_new_t *)file_p->private_data;
    static unsigned char hci_buf[HCI_MAX_FRAME_SIZE] = {0};

    BTA("%s, count:%ld\n", __func__, count);

    if (count > HCI_MAX_FRAME_SIZE)
    {
        BTE("%s:%d count > HCI_MAX_FRAME_SIZE %d, %d!\n", __func__, __LINE__, count, HCI_MAX_FRAME_SIZE);
        return -EINVAL;
    }

    if (count == 1) //host write hci type
    {
        get_user(w_type, buf_p);
        return count;
    }

    if (!p_bt->firmware_start)
    {
        BTE("%s:%d p_bt->firmware_start == 0!\n", __func__, __LINE__);
        return -EINVAL;
    }

    if (copy_from_user(hci_buf, buf_p, count))
    {
        BTE("%s: Failed to get data from user space\n", __func__);
        return -EFAULT;
    }

    if (count > 1 && w_type == HCI_COMMAND_PKT)
    {
        BTP("hci cmd:[%#x,%#x,%#x,%#x]",
            hci_buf[0],hci_buf[1],hci_buf[2],hci_buf[3]);
    }

    if (w_type == HCI_COMMAND_PKT)
    {
        if (count == 0x0f && hci_buf[0] == 0x27 && hci_buf[1] == 0xfc)   //close
        {
            BTP("close cmd:[%#x,%#x,%#x,%#x,%#x,%#x,%#x,%#x]",
                hci_buf[0],hci_buf[1],hci_buf[2],hci_buf[3],
                hci_buf[4],hci_buf[5],hci_buf[6],hci_buf[7]);
            BTW("bluetooth close!\n");
            return count;
        }
        if (hci_buf[0] == 0x05 && hci_buf[1] == 0x14)    // read rssi
        {
            BTW("rs %d\n", p_bt->credit);
            BTW("fw_type_fifo->w:%#x fw_type_fifo->r:%#x", p_bt->fw_type_fifo->w, p_bt->fw_type_fifo->r);
            BTW("fw_evt_fifo->w:%#x fw_evt_fifo->r:%#x", p_bt->fw_evt_fifo->w, p_bt->fw_evt_fifo->r);
            BTW("fw_data_fifo->w:%#x fw_data_fifo->r:%#x", p_bt->fw_data_fifo->w, p_bt->fw_data_fifo->r);
        }
        if (hci_buf[0] == 0x1a && hci_buf[1] == 0xfc)
        {
            for (; i < sizeof(p_bt->mac_addr); i++)
            {
                p_bt->mac_addr[i] = hci_buf[i+3];
            }
        }
    }
    else if (w_type == HCI_ACLDATA_PKT || w_type == HCI_ISO_PKT)
    {
        mutex_lock(&p_bt->bt_credit_mutex);
        p_bt->credit--;
        BTP("SN:%d\n", p_bt->credit);
        BTA("D:%d,[%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x]\n", p_bt->credit, hci_buf[0], hci_buf[1],
                       hci_buf[2], hci_buf[3],hci_buf[4], hci_buf[5],
                       hci_buf[6], hci_buf[7], hci_buf[8], hci_buf[9],
                       hci_buf[10], hci_buf[11]);
        mutex_unlock(&p_bt->bt_credit_mutex);
    }

    amlbt_tx_enqueue(w_type , hci_buf, count, &p_bt->dr_tx_skb_queue);
    if (p_bt->dr_state == 0)
    {
        //amlbt_drv_state_set(BT_DRV_STATE_SENDING);
        amlbt_intf_queue_work(p_bt->write_work_wq, &p_bt->write_work);
    }

    return count;
}

static ssize_t amlbt_read(struct file *file_p,
                                   char __user *buf_p,
                                   size_t count,
                                   loff_t *pos_p)
{
    w2_usb_bt_new_t *p_bt = (w2_usb_bt_new_t *)file_p->private_data;
    struct sk_buff *skb = NULL;
    unsigned int length = 0;
    unsigned char *p;
    unsigned int i;
    unsigned int number_handles = 0;
    struct sk_buff *hw_err_skb = NULL;

    if (!p_bt->firmware_start)
    {
        BTE("%s:%d bt_start == 0\n",
            __func__, __LINE__);
        return 0;
    }

    if (p_bt->dr_state & BT_DRV_STATE_RECOVERY)
    {
        skb = p_bt->hw_error_skb;

        BTE("%s:%d BT_DRV_STATE_RECOVERY, count %d, hw_err_skb [%#x,%#x]\n",
            __func__, __LINE__, count, skb->data[0], skb->data[1]);

        if (p_bt->current_skb)
        {
            kfree_skb(p_bt->current_skb);
            p_bt->current_skb = NULL;
        }
        if (skb == NULL)
        {
            BTE("%s:%d hw_err_skb == 0!\n", __func__, __LINE__);
            return 0;
        }
    }
    else
    {
        skb = p_bt->current_skb;
    }

    if (skb == NULL)
    {
        BTW("%s:%d skb == 0!\n", __func__, __LINE__);
        if ((skb_queue_len(&p_bt->bt_rx_queue) > 0) ||
            (skb_queue_len(&p_bt->fwlog_rx_queue) > 0))
        {
            if ((skb_queue_len(&p_bt->bt_rx_queue) > 0))
                p_bt->current_skb = skb_dequeue(&p_bt->bt_rx_queue);
            else if ((skb_queue_len(&p_bt->fwlog_rx_queue) > 0))
                p_bt->current_skb = skb_dequeue(&p_bt->bt_rx_queue);
            p_bt->flush_skb = 1;
            skb = p_bt->current_skb;
        }
        else
        {
            BTE("%s:%d rx_queue_len == 0 \n", __func__, __LINE__);
            return 0;
        }
    }

    if (skb == NULL)
    {
        BTE("%s:%d current_skb == NULL \n", __func__, __LINE__);
        return 0;
    }

    if (p_bt->flush_skb)
    {
        p_bt->flush_skb = 0;
        p = skb->data;

        if (p[0] == HCI_EVENT_PKT)
        {
            if (0 == amlbt_debug_filter_event(p))
            {
                amlbt_intf_diag_add(p_bt, HCI_EVENT_PKT, (unsigned int)(unsigned long)p_bt->tx_cmd_fifo->w,
                    (unsigned int)(unsigned long)p_bt->tx_cmd_fifo->r, skb, p_bt->diag_res.fw_log_cnt, 0);
                p_bt->diag_res.fw_log_cnt = 0;
            }
            else if (p[1] == HCI_FWLOG_PKT)  //fw log
            {
                p_bt->diag_res.fw_log_cnt++;
            }

            if (p[1] == 0x13)
            {
                number_handles = p[3];
                mutex_lock(&p_bt->bt_credit_mutex);
                for (i = 0; i < number_handles; i++)
                {
                    p_bt->credit += ((p[7+i*4] << 8) | p[6+i*4]);
                    BTP("N:%d,%d,%d\n", number_handles, p_bt->credit, ((p[7+i*4] << 8) | p[6+i*4]));
                }
                //if (number_handles > 1 || amlbt_dev.credit > 6)
                {
                    BTP("E:%d,[%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x|%#x]\n", p_bt->credit,
                         p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10], p[11]);
                }
                mutex_unlock(&p_bt->bt_credit_mutex);
            }
        }
        else if (p[0] == HCI_ACLDATA_PKT)
        {
            amlbt_intf_diag_add(p_bt, HCI_ACLDATA_PKT, 0, 0, skb, p_bt->diag_res.fw_log_cnt, 0);
        }
    }

    if (count > skb->len)
    {
        length = skb->len;
    }
    else
    {
        length = count;
    }

    if (copy_to_user(buf_p, skb->data, length))
    {
        BTE("%s, copy_to_user error \n", __func__);
        return -EFAULT;
    }
    skb_pull(skb, length);

    if (skb->len == 0)
    {
        if (skb == p_bt->current_skb)
        {
            kfree_skb(p_bt->current_skb);
            p_bt->current_skb = NULL;
        }
        else if (skb == p_bt->hw_error_skb)
        {
            kfree_skb(p_bt->hw_error_skb);
            p_bt->hw_error_skb = NULL;
        }
    }

    return length;
}

static long amlbt_ioctl(struct file* filp, unsigned int cmd, unsigned long arg)
{
    unsigned long max_diag = QUEUE_SIZE;
    struct sk_buff *skb;
    struct amlbt_diag_entry remain_entry;
    struct amlbt_diag_remain_buf __user *rbuf;
    struct amlbt_diag_remain_buf r_hdr;
    unsigned char *p;
    unsigned int copied = 0;
    unsigned int cid_invalid = 0;
    unsigned int reg_value = 0;
    w2_usb_bt_new_t *p_bt = (w2_usb_bt_new_t *)filp->private_data;

    switch (cmd)
    {
        case IOCTL_GET_BT_RECOVERY:
        {
            if (copy_to_user((unsigned int __user *)arg, &amlbt_dev.recovery_value, sizeof(unsigned int)) != 0)
            {
                BTE("IOCTL_GET_BT_RECOVERY copy error\n");
                return -EFAULT;
            }
            BTI("IOCTL_GET_BT_RECOVERY %#x\n", amlbt_dev.recovery_value);
        }
        break;
        case IOCTL_SET_BT_SHUTDOWN:
        {
            if (copy_from_user(&amlbt_dev.shutdown_value, (unsigned int __user *)arg, sizeof(unsigned int)) != 0)
            {
                BTE("IOCTL_SET_BT_SHUTDOWN copy error\n");
                return -EFAULT;
            }
            BTI("IOCTL_SET_BT_SHUTDOWN %#x\n", amlbt_dev.shutdown_value);
        }
        break;
        case IOCTL_GET_DIAG_COUNT:
        {
            max_diag = skb_queue_len(&p_bt->diag_res.diag_queue);
            if (copy_to_user((unsigned char __user *)arg,
                             &max_diag,
                             sizeof(unsigned long)) != 0)
            {
                BTE("IOCTL_GET_DIAG_COUNT copy error\n");
                return -EFAULT;
            }
            BTI("IOCTL_GET_DIAG_COUNT: %d\n", max_diag);
        }
        break;
        case IOCTL_GET_DIAG_BUFF:
        {
            struct amlbt_diag_buf __user *ubuf = (struct amlbt_diag_buf __user *)arg;
            struct {
                unsigned int count;
                unsigned int max;
            } hdr;
            unsigned int copied = 0;
            struct sk_buff *skb;
            struct amlbt_diag_entry *entry;

            BTI("IOCTL_GET_DIAG_BUFF offsetof(entries) = %d\n",
                offsetof(struct amlbt_diag_buf, entries));

            if (copy_from_user(&hdr, ubuf, sizeof(hdr))) {
                BTE("IOCTL_GET_DIAG_BUFF: copy_from_user(hdr) failed\n");
                return -EFAULT;
            }
            BTI("IOCTL_GET_DIAG_BUFF hdr.max:%d, skb_queue_len:%d\n",
                hdr.max, skb_queue_len(&p_bt->diag_res.diag_queue));

            if (hdr.max == 0 || hdr.max > QUEUE_SIZE + 1) {
                BTE("IOCTL_GET_DIAG_BUFF: hdr.max invalid: %u\n", hdr.max);
                return -EINVAL;
            }
            /* coverity[var_deref_op:SUPPRESS] */
            skb_queue_walk(&p_bt->diag_res.diag_queue, skb) {
                //BTI("copied:%d\n", copied);
                if (copied >= hdr.max)
                    break;
                if (unlikely(!skb))
                {
                    BTE("IOCTL_GET_DIAG_BUFF: unexpected NULL skb in queue\n");
                    continue;
                }
                if (unlikely(skb->len < sizeof(struct amlbt_diag_entry)))
                {
                    BTE("IOCTL_GET_DIAG_BUFF: invalid skb length: %u\n", skb->len);
                    continue;
                }
                entry = (struct amlbt_diag_entry *)skb->data;

                if (copy_to_user(&ubuf->entries[copied], entry, sizeof(*entry))) {
                    BTE("IOCTL_GET_DIAG_BUFF: copy_to_user(entry) failed at idx %u\n", copied);
                    return -EFAULT;
                }
                copied++;
            }
            BTI("copied finished:%d\n", copied);
            if (put_user(copied, &ubuf->count)) {
                BTE("IOCTL_GET_DIAG_BUFF: put_user(count) failed\n");
                return -EFAULT;
            }

            BTI("IOCTL_GET_DIAG_BUFF: returned %u entries\n", copied);
        }
        break;

        case IOCTL_GET_DIAG_REMAIN_COUNT:
        {
            max_diag = skb_queue_len(&p_bt->bt_rx_queue);
            if (copy_to_user((unsigned char __user *)arg,
                             &max_diag,
                             sizeof(unsigned long)) != 0)
            {
                BTE("IOCTL_GET_DIAG_REMAIN_COUNT copy error\n");
                return -EFAULT;
            }
            BTI("IOCTL_GET_DIAG_REMAIN_COUNT: %#x\n", max_diag);
        }
        break;

        case IOCTL_GET_DIAG_REMAIN_BUFF:
        {
            rbuf = (void __user *)arg;
            if (copy_from_user(&r_hdr, rbuf, sizeof(r_hdr))) {
                BTE("IOCTL_GET_DIAG_REMAIN_BUFF: copy_from_user(r_hdr) failed\n");
                return -EFAULT;
            }

            if (r_hdr.max == 0 || r_hdr.max > QUEUE_SIZE + 1) {
                BTE("IOCTL_GET_DIAG_REMAIN_BUFF: r_hdr.max invalid: %u\n",
                    (unsigned int)r_hdr.max);
                return -EINVAL;
            }
            copied = 0;
            /* coverity[var_deref_op:SUPPRESS] */
            skb_queue_walk(&p_bt->bt_rx_queue, skb) {
                if (copied >= r_hdr.max)
                    break;
                if (unlikely(!skb))
                {
                    BTE("IOCTL_GET_DIAG_BUFF: unexpected NULL skb in queue\n");
                    continue;
                }
                if (unlikely(skb->len < 1 + sizeof(remain_entry.info)))
                {
                    BTE("IOCTL_GET_DIAG_BUFF: invalid skb length: %u\n", skb->len);
                    continue;
                }
                p = skb->data;
                memset(&remain_entry, 0, sizeof(remain_entry));
                remain_entry.opcode = p[0];
                remain_entry.info[0] = p[0];
                memcpy(&remain_entry.info[1], &p[1], sizeof(remain_entry.info)-1);
                if (copy_to_user(&rbuf->entries[copied], &remain_entry, sizeof(remain_entry))) {
                    BTE("IOCTL_GET_DIAG_REMAIN_BUFF: copy_to_user(entry) failed at idx %u\n", copied);
                    return -EFAULT;
                }
                copied++;
            }
            if (put_user(copied, &rbuf->count)) {
                BTE("IOCTL_GET_DIAG_REMAIN_BUFF: put_user(count) failed\n");
                return -EFAULT;
            }
            BTI("IOCTL_GET_DIAG_REMAIN_BUFF: returned %u entries\n", copied);
        }
        break;
    }
    return 0;
}

#ifdef CONFIG_COMPAT
static long amlbt_compat_ioctl(struct file* filp, unsigned int cmd, unsigned long arg)
{
    long ret = 0;

    ret = amlbt_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
    return ret;
}
#endif

/**
 * @brief Print remaining RX queue statistics
 *
 * This function displays statistics about packets remaining in the
 * RX queue, categorized by packet type.
 *
 * @param p_bt Pointer to the amlbt driver context structure
 */
static void amlbt_intf_diag_rx_remain_print(w2_usb_bt_new_t *p_bt)
{
    struct sk_buff *skb;
    unsigned char *p;
    unsigned int fwlog_cnt = 0;
    unsigned int advind_cnt = 0;

    BTI("%s: cnt: %d\n", __func__, skb_queue_len(&p_bt->bt_rx_queue));

    while ((skb = skb_dequeue(&p_bt->bt_rx_queue))) {
        p = skb->data;
        if (p[0] == HCI_EVENT_PKT && p[1] == HCI_FWLOG_PKT)
        {
            fwlog_cnt++;
        }
        else if (p[0] == HCI_EVENT_PKT && p[1] == HCI_ADVIND_PKT)
        {
            advind_cnt++;
        }
        else
        {
            BTI("%s: info:[%02x,%02x,%02x,%02x,%02x,%02x,%02x,%02x]\n",
                __func__,
                (unsigned int)p[0],
                (unsigned int)p[1],
                (unsigned int)p[2],
                (unsigned int)p[3],
                (unsigned int)p[4],
                (unsigned int)p[5],
                (unsigned int)p[6],
                (unsigned int)p[7]);
        }
        kfree_skb(skb);
    }
    BTI("%s: rx_remain fwlog_cnt %d advind_cnt %d\n", __func__, fwlog_cnt, advind_cnt);
    BTI("%s: fw_interrupt_cnt %d\n", __func__, p_bt->diag_res.fw_interrupt_cnt);
}

static void amlbt_fwlog_add_queue(struct sk_buff *skb, w2_usb_bt_new_t *p_bt)
{
    struct sk_buff *old_skb = NULL;

    spin_lock(&p_bt->fwlog_queue_lock);
    if (skb_queue_len(&p_bt->fwlog_rx_queue) > QUEUE_SIZE)
    {
        old_skb = skb_dequeue(&p_bt->fwlog_rx_queue);
        if (old_skb)
            kfree_skb(old_skb);
        BTW("%s fwlog queue exceeded limit \n", __func__);
    }
    skb_queue_tail(&p_bt->fwlog_rx_queue, skb);
    spin_unlock(&p_bt->fwlog_queue_lock);
}

static void amlbt_event_arbitration_to_host(w2_usb_bt_new_t *p_bt)
{
    if (p_bt->event_cnt == 0)
    {
        if (skb_queue_len(&p_bt->bt_rx_queue) > 0)
        {
            p_bt->current_skb = skb_dequeue(&p_bt->bt_rx_queue);
            p_bt->event_cnt = 1;
        }
        else if (skb_queue_len(&p_bt->fwlog_rx_queue) > 0)
        {
            spin_lock(&p_bt->fwlog_queue_lock);
            p_bt->current_skb = skb_dequeue(&p_bt->fwlog_rx_queue);
            spin_unlock(&p_bt->fwlog_queue_lock);
        }
    }
    else
    {
        if (skb_queue_len(&p_bt->fwlog_rx_queue) > 0)
        {
            spin_lock(&p_bt->fwlog_queue_lock);
            p_bt->current_skb = skb_dequeue(&p_bt->fwlog_rx_queue);
            spin_unlock(&p_bt->fwlog_queue_lock);
            p_bt->event_cnt++;
            if (p_bt->event_cnt >= (p_bt->loop_cnt))
                p_bt->event_cnt = 0;
        }
        else
        {
            if (skb_queue_len(&p_bt->bt_rx_queue) > 0)
            {
                p_bt->current_skb = skb_dequeue(&p_bt->bt_rx_queue);
                p_bt->event_cnt = 1;
            }
            else
            {
                p_bt->event_cnt = 0;
            }
        }
    }
}

/**
 * @brief Attach timestamp to skb control buffer
 *
 * This function retrieves the current system time and stores it in the
 * skb->cb (control buffer) area for later diagnostic logging.
 * The timestamp is stored as struct amlbt_diag_time format.
 *
 * @param skb Pointer to sk_buff structure
 *
 * @warning skb->cb is only 48 bytes, ensure struct amlbt_diag_time fits
 *          (currently ~10 bytes, safe to use)
 */
static void amlbt_intf_skb_time(struct sk_buff *skb, unsigned int len)
{
    w2_usb_bt_new_t *p_bt = &amlbt_dev;
    struct amlbt_diag_time *diag_time = NULL;
    struct timespec64 ts = {0};
    struct tm tm = {0};
    u32 ms;
    unsigned int r;

    diag_time = (struct amlbt_diag_time *)skb->cb;
    ktime_get_real_ts64(&ts);
    ms = ts.tv_nsec / 1000000;
    time64_to_tm(ts.tv_sec, 0, &tm);

    diag_time->mon = tm.tm_mon + 1;
    diag_time->day = tm.tm_mday;
    diag_time->hour = tm.tm_hour;
    diag_time->min = tm.tm_min;
    diag_time->sec = tm.tm_sec;
    diag_time->ms = ms;

    if (skb->data[0] == HCI_EVENT_PKT)
    {
        r = (unsigned int)(unsigned long)p_bt->fw_evt_fifo->r;
        diag_time->evt_w = (unsigned int)(unsigned long)p_bt->fw_evt_fifo->w;
        diag_time->evt_r = (r + len >= 2048) ? (r + len - 2048) : (r + len);
    }
    else if (skb->data[0] == HCI_ACLDATA_PKT)
    {
        r = (unsigned int)(unsigned long)p_bt->fw_data_fifo->r;
        diag_time->evt_w = (unsigned int)(unsigned long)p_bt->fw_data_fifo->w;
        diag_time->evt_r = (r + len >= 2048) ? (r + len - 2048) : (r + len);
    }
}

/**
 * @brief Add diagnostic entry to log
 *
 * This function creates a diagnostic entry with timestamp and event data
 * for debugging purposes.
 *
 * @param p_bt Pointer to the amlbt driver context structure
 * @param type Event type
 * @param w FIFO write pointer (USB only)
 * @param r FIFO read pointer (USB only)
 * @param data Event data
 * @param fw_log_cnt Firmware log counter
 * @param data_cnt Data counter
 */
static void amlbt_intf_diag_add(w2_usb_bt_new_t *p_bt, u8 type, u32 cmd_w, u32 cmd_r,
                                struct sk_buff *skb_tmp, u32 fw_log_cnt, u32 data_cnt)
{
    struct sk_buff *skb = NULL, *old_skb = NULL;
    struct amlbt_diag_time *diag_time = NULL;
    struct timespec64 ts = {0};
    struct tm tm = {0};
    struct amlbt_diag_entry entry;
    u32 ms;

    skb = alloc_skb(sizeof(entry), GFP_KERNEL);
    if (!skb) {
        BTE("%s:%d alloc_skb Failed\n", __func__, __LINE__);
        return;
    }

    memset(&entry, 0, sizeof(entry));

    entry.type = type;
    entry.cmd_w = cmd_w;
    entry.cmd_r = cmd_r;

    /* coverity[uninit_use_in_call:SUPPRESS] */
    /* coverity[uninit_use:SUPPRESS] */
    ktime_get_real_ts64(&ts);
    time64_to_tm(ts.tv_sec, 0, &tm);
    entry.mon  = tm.tm_mon + 1;
    entry.day  = tm.tm_mday;
    entry.hour = tm.tm_hour;
    entry.min  = tm.tm_min;
    entry.sec  = tm.tm_sec;

    ms = ts.tv_nsec / 1000000;
    entry.ms = (u16)ms;

    entry.opcode = type;
    if (type == HCI_COMMAND_PKT)
    {
        entry.info[0] = type;
        memcpy(&entry.info[1], skb_tmp->data, sizeof(entry.info)-1);
    }
    else
    {
        memcpy(entry.info, skb_tmp->data, sizeof(entry.info));
    }

    diag_time = (struct amlbt_diag_time *)skb_tmp->cb;
    entry.rev_mon   = diag_time->mon;
    entry.rev_day   = diag_time->day;
    entry.rev_hour  = diag_time->hour;
    entry.rev_min   = diag_time->min;
    entry.rev_sec   = diag_time->sec;
    entry.rev_ms    = diag_time->ms;
    entry.evt_w = diag_time->evt_w;
    entry.evt_r = diag_time->evt_r;

    entry.rx_queue_len = skb_queue_len(&p_bt->bt_rx_queue);
    entry.fw_log_cnt = fw_log_cnt;
    entry.hci_cmd_cnt = data_cnt;
    entry.fw_interrupt_cnt = p_bt->diag_res.fw_interrupt_cnt;
    entry.work_cnt = p_bt->diag_res.work_cnt;
    entry.event_cnt = p_bt->diag_res.event_cnt;

    /* coverity[noescape:SUPPRESS] */
    if (!skb_put_data(skb, &entry, sizeof(entry))) {
        BTE("%s: skb_put_data failed\n", __func__);
        kfree_skb(skb);
        return;
    }
    spin_lock(&p_bt->diag_res.diag_queue_lock);
    if (skb_queue_len(&p_bt->diag_res.diag_queue) >= QUEUE_SIZE) {
        old_skb = skb_dequeue(&p_bt->diag_res.diag_queue);
        if (old_skb)
            kfree_skb(old_skb);
    }
    /* coverity[leaked_storage:SUPPRESS] */
    skb_queue_tail(&p_bt->diag_res.diag_queue, skb);
    spin_unlock(&p_bt->diag_res.diag_queue_lock);
}

static unsigned int amlbt_poll(struct file *file, poll_table *wait)
{
    int mask = 0;

    w2_usb_bt_new_t *p_bt = (w2_usb_bt_new_t *)file->private_data;

    if (!p_bt->firmware_start)
    {
        goto exit;
    }

    poll_wait(file, &p_bt->rd_wait_queue, wait);

    if (p_bt->dr_state & BT_DRV_STATE_RECOVERY)
    {
        if (p_bt->hw_error_skb)
        {
            mask |= POLLIN | POLLRDNORM;
        }
        goto exit;
    }

    if ((g_udev == NULL) ||
        bus_state_detect.bus_err ||
        bus_state_detect.bus_reset_ongoing)
    {
        BTF("%s:%d usb error!, %#x,%#x\n",
            __func__, __LINE__, bus_state_detect.bus_err, bus_state_detect.bus_reset_ongoing);
        goto exit;
    }

    if (p_bt->current_skb)
    {
        mask |= POLLIN | POLLRDNORM;
    }
    else if (skb_queue_len(&p_bt->bt_rx_queue) > 0 ||
             skb_queue_len(&p_bt->fwlog_rx_queue) > 0)
    {
        amlbt_event_arbitration_to_host(p_bt);
        mask |= POLLIN | POLLRDNORM;
        p_bt->flush_skb = 1;
    }

exit:
    return mask;
}

int amlbt_w2u_new_init(void)
{
    int ret = 0;
    struct platform_device *p_device = &amlbt_device;
    struct platform_driver *p_driver = &amlbt_driver;

    BTI("%s, version:%s", __func__, AML_W2U_VERSION);

    ret = platform_device_register(p_device);
    if (ret)
    {
        dev_err(&p_device->dev, "platform_device_register failed!\n");
        return ret;
    }

    ret = platform_driver_register(p_driver);
    if (ret)
    {
        dev_err(&p_device->dev, "platform_driver_register failed!\n");
        return ret;
    }

    return ret;
}

void amlbt_w2u_new_exit(void)
{
    struct platform_device *p_device = &amlbt_device;
    struct platform_driver *p_driver = &amlbt_driver;

    BTI("%s, log level:%d \n", __func__, g_dbg_level);

    platform_device_unregister(p_device);
    platform_driver_unregister(p_driver);
}

