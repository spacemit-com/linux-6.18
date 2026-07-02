// SPDX-License-Identifier: GPL-2.0-only
/*
 * SpacemiT K3 eSPI controller driver
 *
 * This driver owns controller-level initialization and recovery so child
 * devices such as cros_ec_espi can treat the peripheral shared memory window
 * as a transport and ask the parent controller to recover the link when the
 * EC reboots underneath Linux.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/acpi.h>
#include <linux/property.h>
#include <linux/logic_pio.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spacemit-k3-espi.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wordpart.h>
#include <linux/workqueue.h>

#define ESPI_DN_TXHDR			0x00
#define ESPI_DN_TXDATA_PORT		0x0c
#define ESPI_UP_RXHDR			0x10
#define ESPI_UP_RXDATA_PORT		0x18
#define ESPI_MASTER_CAP			0x2c
#define ESPI_GLOBAL_CONTROL_0		0x30
#define ESPI_GLOBAL_CONTROL_1		0x34
#define ESPI_PR_BASE_ADDR_MEM0		0x38
#define ESPI_PR_BASE_ADDR_MEM1		0x3c
#define ESPI_SLAVE0_CONFIG		0x68
#define ESPI_SLAVE0_INT_EN		0x6c
#define ESPI_SLAVE0_INT_STS		0x70
#define ESPI_SLAVE0_RXVW_STS		0x98
#define ESPI_SLAVE0_RXVW		0x9c
#define ESPI_SLAVE0_RXVW_DATA		0xa0
#define ESPI_SLAVE0_RXVW_INDEX		0xa4
#define ESPI_SLAVE0_VW_CTL		0xa8
#define ESPI_SLAVE0_VW_POLARITY	0xac
#define ESPI_SLAVE0_M2S_STS		0xb0
#define ESPI_SLAVE0_M2S_MASK		0xb4
#define ESPI_SLAVE0_S2M_MASK		0xb8

#define ESPI_DNCMD_TYPE_MASK		GENMASK(2, 0)
#define ESPI_DNCMD_EN			BIT(3)
#define ESPI_DNCMD_SLAVE_SEL_MASK	GENMASK(5, 4)

#define ESPI_DNCMD_SET_CONFIGURATION	0x00
#define ESPI_DNCMD_GET_CONFIGURATION	0x01
#define ESPI_DNCMD_IN_BAND_RESET	0x02
#define ESPI_DNCMD_PUT_VW		0x05
#define ESPI_DNCMD_PUT_OOB		0x06
#define ESPI_DNCMD_PUT_FLASH_C		0x07

#define ESPI_UPCMD_TYPE_MASK		GENMASK(2, 0)
#define ESPI_UPCMD_FLASH_CHANNEL	0x00
#define ESPI_UPCMD_OOB_CHANNEL		0x01
#define ESPI_UP_CMD_STATUS		BIT(3)

#define ESPI_FLASH_REQ_INT		BIT(31)
#define ESPI_RXOOB_INT			BIT(30)
#define ESPI_RXMSG_INT			BIT(29)
#define ESPI_DNCMD_INT			BIT(28)
#define ESPI_RXVW_GRP3_INT		BIT(27)
#define ESPI_RXVW_GRP2_INT		BIT(26)
#define ESPI_RXVW_GRP1_INT		BIT(25)
#define ESPI_RXVW_GRP0_INT		BIT(24)
#define ESPI_RXVW_GRP_INT_MASK		(ESPI_RXVW_GRP3_INT | \
					 ESPI_RXVW_GRP2_INT | \
					 ESPI_RXVW_GRP1_INT | \
					 ESPI_RXVW_GRP0_INT)
#define ESPI_PROTOCOL_ERR_INT		BIT(15)
#define ESPI_RXFLASH_OFLOW_INT		BIT(14)
#define ESPI_RXMSG_OFLOW_INT		BIT(13)
#define ESPI_RXOOB_OFLOW_INT		BIT(12)
#define ESPI_ILLEGAL_LEN_INT		BIT(11)
#define ESPI_ILLEGAL_TAG_INT		BIT(10)
#define ESPI_UNSUCSS_CPL_INT		BIT(9)
#define ESPI_INVALID_CT_RSP_INT		BIT(8)
#define ESPI_UNKNOWN_RSP_INT		BIT(7)
#define ESPI_NON_FATAL_INT		BIT(6)
#define ESPI_FATAL_ERR_INT		BIT(5)
#define ESPI_NO_RSP_INT			BIT(4)
#define ESPI_CRC_ERR_INT		BIT(2)
#define ESPI_WAIT_TIMEOUT_INT		BIT(1)
#define ESPI_BUS_ERR_INT		BIT(0)

#define ESPI_CALLBACK_INT		(ESPI_FLASH_REQ_INT | \
					 ESPI_RXOOB_INT | \
					 ESPI_RXMSG_INT | \
					 ESPI_DNCMD_INT | \
					 ESPI_RXVW_GRP3_INT | \
					 ESPI_RXVW_GRP2_INT | \
					 ESPI_RXVW_GRP1_INT | \
					 ESPI_RXVW_GRP0_INT)
#define ESPI_PROTOCOL_INT		(ESPI_PROTOCOL_ERR_INT | \
					 ESPI_RXFLASH_OFLOW_INT | \
					 ESPI_RXMSG_OFLOW_INT | \
					 ESPI_RXOOB_OFLOW_INT | \
					 ESPI_ILLEGAL_LEN_INT | \
					 ESPI_ILLEGAL_TAG_INT | \
					 ESPI_UNSUCSS_CPL_INT | \
					 ESPI_INVALID_CT_RSP_INT | \
					 ESPI_UNKNOWN_RSP_INT | \
					 ESPI_CRC_ERR_INT | \
					 ESPI_WAIT_TIMEOUT_INT | \
					 ESPI_BUS_ERR_INT)
#define ESPI_RESPONSE_INT		(ESPI_NON_FATAL_INT | \
					 ESPI_FATAL_ERR_INT | \
					 ESPI_NO_RSP_INT)
#define ESPI_ALL_INT			(ESPI_CALLBACK_INT | \
					 ESPI_PROTOCOL_INT | \
					 ESPI_RESPONSE_INT)
#define ESPI_VW_RX_INT			(ESPI_RXMSG_INT | \
					 ESPI_RXVW_GRP_INT_MASK)

#define ESPI_MST_STOP_EN		BIT(3)
#define ESPI_CONTROL_WATCHDOG_EN	BIT(0)
#define ESPI_CONTROL_WATCHDOG_CNT_MASK	GENMASK(23, 8)

#define ESPI_CRC_CHECK_EN		BIT(31)
#define ESPI_ALERT_MODE_SEL		BIT(30)
#define ESPI_IO_MODE_SEL_MASK		GENMASK(29, 28)
#define ESPI_CLK_FREQ_SEL_MASK		GENMASK(27, 25)
#define ESPI_PR_CHANNEL_ENABLE		BIT(3)
#define ESPI_VW_CHANNEL_ENABLE		BIT(2)
#define ESPI_OOB_CHANNEL_ENABLE		BIT(1)
#define ESPI_FLASH_CHANNEL_ENABLE	BIT(0)

#define ESPI_ESPI_RSTN			BIT(5)
#define ESPI_SW_RST			BIT(0)

#define ESPI_SLAVE_GEN_CFG		0x08
#define ESPI_SLAVE_PERI_CFG		0x10
#define ESPI_SLAVE_VWIRE_CFG		0x20
#define ESPI_SLAVE_OOB_CFG		0x30
#define ESPI_SLAVE_FLASH_CFG		0x40

#define ESPI_RXVW_SYS_EVT_STS		BIT(29)
#define ESPI_RXVW_IRQ_STS_MASK		GENMASK(23, 0)
/* Bit 16 of RXVW = s2m system group offset for SCI (group 6 wire 0, active-low) */
#define ESPI_RXVW_SCI_BIT		BIT(16)

#define ESPI_VW_CTL_IRQ_MASK(n)	BIT((n) + 8)

#define ESPI_M2S_SYS_STS		BIT(31)

#define ESPI_VWIRE_SYSTEM_VALID(n)	BIT((n) + 4)
#define ESPI_VWIRE_SYSTEM_LEVEL(n)	BIT(n)
#define ESPI_VWIRE_GPIO_VALID(n)	BIT((n) + 4)
#define ESPI_VWIRE_GPIO_LEVEL(n)	BIT(n)
#define ESPI_VWIRE_IRQ_LEVEL_HIGH	BIT(7)
#define ESPI_VWIRE_IRQ_LINE_MASK	GENMASK(6, 0)

#define ESPI_VWIRE_SYS_GROUP_MIN	2
#define ESPI_VWIRE_SYS_GROUP_MAX	0x7f
#define ESPI_VWIRE_GPIO_GROUP_MIN	128
#define ESPI_VWIRE_GPIO_GROUP_MAX	131
#define ESPI_VWIRE_IRQ_COUNT		24
#define ESPI_VWIRE_RX_GROUP_COUNT	4
#define ESPI_VWIRE_GPIO_PER_GROUP	4

#define ESPI_OOB_MESSAGE_HDR_LEN		3
#define ESPI_OOB_MESSAGE_FULL_HDR_LEN		6
#define ESPI_OOB_MAX_SIZE			128
#define ESPI_OOB_PING_DEFAULT_TIMEOUT_US	50000
#define ESPI_OOB_PING_DEFAULT_SEED		0xa0
#define ESPI_FLASH_ACCESS_REQUEST_HDR_LEN	7
#define ESPI_FLASH_ACCESS_COMPLETION_HDR_LEN	3
#define ESPI_FLASH_MAX_SIZE			128
#define ESPI_FLASH_AUTO_DEFAULT_TIMEOUT_US	50000
#define ESPI_FLASH_AUTO_FIRST_TIMEOUT_US	5000000
#define ESPI_VW_BATCH_DEFAULT_HOLD_US		50000
#define ESPI_VW_BATCH_SETTLE_US			20000
#define ESPI_VW_BATCH_BASELINE_SETTLE_US	250000
#define ESPI_S2M_SYS_POLL_WINDOW_MS		5000
#define ESPI_S2M_SYS_POLL_INTERVAL_US		1000
#define ESPI_S2M_SYS_EVENT_MASK		GENMASK(27, 0)
#define ESPI_S2M_SYS_PCH_TO_EC0_INDEX		0x45
#define ESPI_S2M_SYS_PCH_TO_EC1_INDEX		0x46

#define ESPI_TAG_MASK			GENMASK(7, 4)
#define ESPI_LEN_HIGH_MASK		GENMASK(3, 0)
#define ESPI_CYCLE_SUCCESS		0x06
#define ESPI_CYCLE_SUCCESS_DATA(p)	(0x09 | ((p) << 1))
#define ESPI_CYCLE_UNSUCCESS(p)		(0x08 | ((p) << 1))
#define ESPI_CYCLE_OOB			0x21
#define ESPI_CYCLE_FLASH_READ		0x00
#define ESPI_CYCLE_FLASH_WRITE		0x01
#define ESPI_CYCLE_FLASH_ERASE		0x02

#define ESPI_GEN_CRC_ENABLE		BIT(31)
#define ESPI_GEN_ALERT_MODE_PIN		BIT(28)
#define ESPI_GEN_IO_MODE_SUP_MASK	GENMASK(25, 24)
#define ESPI_GEN_OPEN_DRAIN_ALERT_SEL	BIT(23)
#define ESPI_GEN_OPEN_DRAIN_ALERT_SUP	BIT(19)
#define ESPI_GEN_OP_FREQ_SUP_MASK	GENMASK(18, 16)
#define ESPI_GEN_OP_FREQ_SEL_MASK	GENMASK(22, 20)
#define ESPI_GEN_IO_MODE_SEL_MASK	GENMASK(27, 26)
#define ESPI_GEN_FLASH_CHAN_SUP		BIT(3)
#define ESPI_GEN_OOB_CHAN_SUP		BIT(2)
#define ESPI_GEN_VWIRE_CHAN_SUP		BIT(1)
#define ESPI_GEN_PERI_CHAN_SUP		BIT(0)

#define ESPI_GEN_IO_MODE_SINGLE		0x0
#define ESPI_GEN_IO_MODE_DUAL		0x1
#define ESPI_GEN_IO_MODE_QUAD		0x2

#define ESPI_GEN_OP_FREQ_20MHZ		0x0
#define ESPI_GEN_OP_FREQ_25MHZ		0x1
#define ESPI_GEN_OP_FREQ_33MHZ		0x2
#define ESPI_GEN_OP_FREQ_50MHZ		0x3
#define ESPI_GEN_OP_FREQ_66MHZ		0x4

#define ESPI_ENABLE_PR_CHANNEL		0x1115
#define ESPI_ENABLE_VW_CHANNEL		0x70701
#define ESPI_ENABLE_OOB_CHANNEL		0x111
#define ESPI_ENABLE_FLASH_CHANNEL	0x11125

#define ESPI_CFG_TIMEOUT_US		50000
#define ESPI_TX_IDLE_TIMEOUT_US		1000

#define SPACEMIT_ESPI_DEFAULT_FREQ_MHZ	20
#define SPACEMIT_ESPI_DEFAULT_WDT	0xffff
#define SPACEMIT_ESPI_IO_ACPI_DATA_PORT_DEFAULT	0x62
#define SPACEMIT_ESPI_IO_ACPI_CMD_PORT_DEFAULT	0x66
#define SPACEMIT_ESPI_IO_KBC_DATA_PORT_DEFAULT	0x60
#define SPACEMIT_ESPI_IO_KBC_CMD_PORT_DEFAULT	0x64
#define SPACEMIT_ESPI_IO_DP80_PORT_BASE		0x80
#define SPACEMIT_ESPI_IO_HOST2EC_PORT_BASE	0x200
#define SPACEMIT_ESPI_IO_ACPI_TIMEOUT_US	100000
#define SPACEMIT_ESPI_IO_READ_MAX_COUNT		256

#define SPACEMIT_ESPI_ACPI_STS_OBF		BIT(0)
#define SPACEMIT_ESPI_ACPI_STS_IBF		BIT(1)
#define SPACEMIT_ESPI_ACPI_STS_OBE		BIT(2)
#define SPACEMIT_ESPI_ACPI_STS_CMD		BIT(3)
#define SPACEMIT_ESPI_ACPI_STS_BURST		BIT(4)
#define SPACEMIT_ESPI_ACPI_STS_SCI_EVT		BIT(5)
#define SPACEMIT_ESPI_ACPI_STS_SMI_EVT		BIT(6)

#define SPACEMIT_ESPI_KBC_STS_OBF		BIT(0)
#define SPACEMIT_ESPI_KBC_STS_IBF		BIT(1)
#define SPACEMIT_ESPI_KBC_STS_OBE		BIT(2)
#define SPACEMIT_ESPI_KBC_STS_CMD		BIT(3)

#define SPACEMIT_ESPI_ACPI_CMD_READ		0x80
#define SPACEMIT_ESPI_ACPI_CMD_WRITE		0x81
#define SPACEMIT_ESPI_ACPI_CMD_BURST_ENABLE	0x82
#define SPACEMIT_ESPI_ACPI_CMD_BURST_DISABLE	0x83
#define SPACEMIT_ESPI_ACPI_CMD_QUERY_EVENT	0x84

enum spacemit_espi_vw_view {
	SPACEMIT_ESPI_VW_VIEW_ALL,
	SPACEMIT_ESPI_VW_VIEW_REGS,
	SPACEMIT_ESPI_VW_VIEW_IRQ,
	SPACEMIT_ESPI_VW_VIEW_SYS,
	SPACEMIT_ESPI_VW_VIEW_GPIO,
	SPACEMIT_ESPI_VW_VIEW_RAW_RX_VW,
};

struct spacemit_espi {
	struct device *dev;
	struct clk_bulk_data *clks;
	int num_clks;
	struct clk *sclk;
	struct reset_control *resets;
	bool clocks_enabled;
	void __iomem *regs;
	void __iomem *shm_base;
	resource_size_t shm_phys;
	resource_size_t shm_size;
	void __iomem *io_base;
	resource_size_t io_phys;
	resource_size_t io_size;
	struct logic_pio_hwaddr *io_range;
	unsigned long io_pio_start;
	int irq;
	int vw_irq;
	struct irq_domain *vw_irq_domain;
	raw_spinlock_t vw_irq_lock; /* protects VW_CTL register */
	struct raw_notifier_head sci_notifier; /* called when SCI VW asserts */
	u16 io_acpi_data_port;
	u16 io_acpi_cmd_port;
	u16 io_kbc_data_port;
	u16 io_kbc_cmd_port;
	u32 op_freq_mhz;
	u32 watchdog_timeout;
	u32 io_mode;
	bool alert_pin_mode;
	bool alert_open_drain;
	bool crc_enable;
	bool enable_peri;
	bool enable_vwire;
	bool enable_oob;
	bool enable_flash;
	bool auto_gating;
	bool initialized;
	bool slave_ready;
	u32 m2s_sys_shadow;
	u8 m2s_sys_level[ESPI_VWIRE_SYS_GROUP_MAX + 1];
	u8 m2s_sys_valid[ESPI_VWIRE_SYS_GROUP_MAX + 1];
	u32 s2m_sys_shadow;
	bool s2m_sys_shadow_valid;
	u8 s2m_sys_group_level[ESPI_VWIRE_SYS_GROUP_MAX + 1];
	u8 s2m_sys_group_valid[ESPI_VWIRE_SYS_GROUP_MAX + 1];
	spinlock_t s2m_sys_lock;
	struct delayed_work s2m_sys_poll_work;
	unsigned long s2m_sys_poll_until;
	u16 m2s_gpio_level_shadow;
	u16 m2s_gpio_valid_shadow;
	enum spacemit_espi_vw_view vw_status_view;
	u8 oob_rx_hdr[ESPI_OOB_MESSAGE_FULL_HDR_LEN];
	u8 oob_rx[ESPI_OOB_MAX_SIZE];
	u16 oob_rx_len;
	bool oob_rx_valid;
	u8 flash_rx_hdr[ESPI_FLASH_ACCESS_REQUEST_HDR_LEN];
	u8 flash_rx[ESPI_FLASH_MAX_SIZE];
	u16 flash_rx_len;
	bool flash_rx_valid;
	struct dentry *debugfs_dir;
	struct mutex lock;
};

struct spacemit_espi_vw_event {
	const char *name;
	u8 group;
	u8 wire;
	u32 reg_bit;
	bool active_low;
	bool has_hw_status;
};

struct spacemit_espi_vw_snapshot {
	u32 int_sts;
	u32 rxvw_sts;
	u32 rxvw;
	u32 rxvw_data;
	u32 rxvw_index;
	u32 vw_ctl;
	u32 vw_polarity;
	u32 m2s_sts;
	u32 m2s_mask;
	u32 s2m_mask;
};

struct spacemit_espi_named_bit {
	const char *name;
	u32 bit;
};

static const struct spacemit_espi_named_bit spacemit_espi_int_bits[] = {
	{ "FLASH_REQ", ESPI_FLASH_REQ_INT },
	{ "RXOOB", ESPI_RXOOB_INT },
	{ "RXMSG", ESPI_RXMSG_INT },
	{ "DNCMD_DONE", ESPI_DNCMD_INT },
	{ "RXVW_GRP3", ESPI_RXVW_GRP3_INT },
	{ "RXVW_GRP2", ESPI_RXVW_GRP2_INT },
	{ "RXVW_GRP1", ESPI_RXVW_GRP1_INT },
	{ "RXVW_GRP0", ESPI_RXVW_GRP0_INT },
	{ "PROTOCOL_ERR", ESPI_PROTOCOL_ERR_INT },
	{ "RXFLASH_OFLOW", ESPI_RXFLASH_OFLOW_INT },
	{ "RXMSG_OFLOW", ESPI_RXMSG_OFLOW_INT },
	{ "RXOOB_OFLOW", ESPI_RXOOB_OFLOW_INT },
	{ "ILLEGAL_LEN", ESPI_ILLEGAL_LEN_INT },
	{ "ILLEGAL_TAG", ESPI_ILLEGAL_TAG_INT },
	{ "UNSUCCESSFUL_CPL", ESPI_UNSUCSS_CPL_INT },
	{ "INVALID_CT_RSP", ESPI_INVALID_CT_RSP_INT },
	{ "UNKNOWN_RSP", ESPI_UNKNOWN_RSP_INT },
	{ "NON_FATAL", ESPI_NON_FATAL_INT },
	{ "FATAL", ESPI_FATAL_ERR_INT },
	{ "NO_RSP", ESPI_NO_RSP_INT },
	{ "CRC_ERR", ESPI_CRC_ERR_INT },
	{ "WAIT_TIMEOUT", ESPI_WAIT_TIMEOUT_INT },
	{ "BUS_ERR", ESPI_BUS_ERR_INT },
};

static const struct spacemit_espi_vw_event spacemit_espi_m2s_sys_events[] = {
	{ "SLP_S3", 2, 0, BIT(0), true, true },
	{ "SLP_S4", 2, 1, BIT(1), true, true },
	{ "SLP_S5", 2, 2, BIT(2), true, true },
	{ "SUS_STAT", 3, 0, BIT(3), true, true },
	{ "PLTRST", 3, 1, BIT(4), true, true },
	{ "OOB_RST_WARN", 3, 2, 0, false, false },
	{ "HOST_RST_WARN", 7, 0, 0, false, false },
	{ "SMIOUT", 7, 1, BIT(5), true, true },
	{ "NMIOUT", 7, 2, BIT(6), true, true },
	{ "SUS_WARN", 0x41, 0, 0, false, false },
	{ "SUS_PWRDN_ACK", 0x41, 1, 0, false, false },
	{ "SLP_A", 0x41, 3, 0, false, false },
	{ "SLP_LAN", 0x42, 0, 0, false, false },
	{ "SLP_WLAN", 0x42, 1, 0, false, false },
	{ "PCH_TO_EC_0", 0x43, 0, 0, false, false },
	{ "PCH_TO_EC_1", 0x43, 1, 0, false, false },
	{ "PCH_TO_EC_2", 0x43, 2, 0, false, false },
	{ "PCH_TO_EC_3", 0x43, 3, 0, false, false },
	{ "PCH_TO_EC_4", 0x44, 0, 0, false, false },
	{ "PCH_TO_EC_5", 0x44, 1, 0, false, false },
	{ "PCH_TO_EC_6", 0x44, 2, 0, false, false },
	{ "PCH_TO_EC_7", 0x44, 3, 0, false, false },
	{ "HOST_C10", 0x47, 0, 0, false, false },
};

static const struct spacemit_espi_vw_event spacemit_espi_s2m_sys_events[] = {
	{ "SUS_ACK", 0x40, 0, BIT(0), true, true },
	{ "DNX_ACK", 0x40, 1, BIT(1), false, true },
	{ "OOB_RST_ACK", 4, 0, BIT(8), false, true },
	{ "WAKE", 4, 2, BIT(10), true, true },
	{ "PME", 4, 3, BIT(11), true, true },
	{ "SLV_BOOT_LOAD_DONE", 5, 0, BIT(12), false, true },
	{ "ERROR_FATAL", 5, 1, BIT(13), false, true },
	{ "ERROR_NONFATAL", 5, 2, BIT(14), false, true },
	{ "SLV_BOOT_LOAD_STATUS", 5, 3, BIT(15), false, true },
	{ "SCI", 6, 0, BIT(16), true, true },
	{ "SMI", 6, 1, BIT(17), true, true },
	{ "RCIN", 6, 2, BIT(18), true, true },
	{ "HOST_RST_ACK", 6, 3, BIT(19), false, true },
	{ "PCH_TO_EC_0", 0x45, 0, BIT(20), false, true },
	{ "PCH_TO_EC_1", 0x45, 1, BIT(21), false, true },
	{ "PCH_TO_EC_2", 0x45, 2, BIT(22), false, true },
	{ "PCH_TO_EC_3", 0x45, 3, BIT(23), false, true },
	{ "PCH_TO_EC_4", 0x46, 0, BIT(24), false, true },
	{ "PCH_TO_EC_5", 0x46, 1, BIT(25), false, true },
	{ "PCH_TO_EC_6", 0x46, 2, BIT(26), false, true },
	{ "PCH_TO_EC_7", 0x46, 3, BIT(27), false, true },
};

static const char * const spacemit_espi_m2s_gpio_names[] = {
	"GPIO0", "GPIO1", "GPIO2", "GPIO3",
	"GPIO4", "GPIO5", "GPIO6", "GPIO7",
	"GPIO8", "GPIO9", "GPIO10", "GPIO11",
	"GPIO12", "GPIO13", "GPIO14", "GPIO15",
};

static const char * const spacemit_espi_s2m_gpio_names[] = {
	"GPIO0", "GPIO1", "GPIO2", "GPIO3",
	"GPIO4", "GPIO5", "GPIO6", "GPIO7",
	"GPIO8", "GPIO9", "GPIO10", "GPIO11",
	"GPIO12", "GPIO13", "GPIO14", "GPIO15",
};

static int spacemit_espi_init_locked(struct spacemit_espi *espi);

static bool spacemit_espi_property_enabled(struct device *dev,
					   const char *name, bool default_value)
{
	if (device_property_present(dev, name))
		return device_property_read_bool(dev, name);

	return default_value;
}

static u32 spacemit_espi_txhdr_reg(unsigned int index)
{
	return ESPI_DN_TXHDR + ((index + 1) & ~0x3);
}

static u32 spacemit_espi_txhdr_shift(unsigned int index)
{
	return ((index + 1) & 0x3) * 8;
}

static void spacemit_espi_write_hdr(struct spacemit_espi *espi, unsigned int index,
				    u8 value)
{
	u32 reg = spacemit_espi_txhdr_reg(index);
	u32 shift = spacemit_espi_txhdr_shift(index);
	u32 data;

	data = readl(espi->regs + reg);
	data &= ~(GENMASK(7, 0) << shift);
	data |= (u32)value << shift;
	writel(data, espi->regs + reg);
}

static u8 spacemit_espi_read_hdr(struct spacemit_espi *espi, unsigned int index)
{
	u32 reg = spacemit_espi_txhdr_reg(index);
	u32 shift = spacemit_espi_txhdr_shift(index);

	return (readl(espi->regs + reg) >> shift) & 0xff;
}

static u32 spacemit_espi_rxhdr_reg(unsigned int index)
{
	return ESPI_UP_RXHDR + ((index + 1) & ~0x3);
}

static u8 spacemit_espi_read_rxhdr(struct spacemit_espi *espi,
				   unsigned int index)
{
	u32 reg = spacemit_espi_rxhdr_reg(index);
	u32 shift = spacemit_espi_txhdr_shift(index);

	return (readl(espi->regs + reg) >> shift) & 0xff;
}

static u16 spacemit_espi_hdr_len(const u8 *hdr)
{
	return ((u16)(hdr[1] & ESPI_LEN_HIGH_MASK) << 8) | hdr[2];
}

static __maybe_unused u8 spacemit_espi_hdr_tag(const u8 *hdr)
{
	return FIELD_GET(ESPI_TAG_MASK, hdr[1]);
}

static void spacemit_espi_write_fifo(struct spacemit_espi *espi,
				     const u8 *buf, u16 len)
{
	u16 i;

	for (i = 0; i < len; i += 4) {
		u32 data = buf[i];

		if (i + 1 < len)
			data |= (u32)buf[i + 1] << 8;
		if (i + 2 < len)
			data |= (u32)buf[i + 2] << 16;
		if (i + 3 < len)
			data |= (u32)buf[i + 3] << 24;

		writel(data, espi->regs + ESPI_DN_TXDATA_PORT);
	}
}

static void spacemit_espi_read_fifo(struct spacemit_espi *espi, u8 *buf, u16 len)
{
	u16 i;

	for (i = 0; i < len; i += 4) {
		u32 data = readl(espi->regs + ESPI_UP_RXDATA_PORT);

		buf[i] = data & 0xff;
		if (i + 1 < len)
			buf[i + 1] = (data >> 8) & 0xff;
		if (i + 2 < len)
			buf[i + 2] = (data >> 16) & 0xff;
		if (i + 3 < len)
			buf[i + 3] = (data >> 24) & 0xff;
	}
}

static void spacemit_espi_clear_up_cmd_status(struct spacemit_espi *espi)
{
	if (readl(espi->regs + ESPI_UP_RXHDR) & ESPI_UP_CMD_STATUS)
		writel(ESPI_UP_CMD_STATUS, espi->regs + ESPI_UP_RXHDR);
}

static void spacemit_espi_trigger_cmd(struct spacemit_espi *espi, u32 cmd_type)
{
	u32 val;

	val = readl(espi->regs + ESPI_DN_TXHDR);
	val &= ~(ESPI_DNCMD_TYPE_MASK | ESPI_DNCMD_EN |
		 ESPI_DNCMD_SLAVE_SEL_MASK);
	val |= FIELD_PREP(ESPI_DNCMD_TYPE_MASK, cmd_type);
	val |= ESPI_DNCMD_EN;
	writel(val, espi->regs + ESPI_DN_TXHDR);
}

static int spacemit_espi_wait_tx_idle(struct spacemit_espi *espi)
{
	unsigned int timeout = ESPI_TX_IDLE_TIMEOUT_US;

	do {
		if (!(readl(espi->regs + ESPI_DN_TXHDR) & ESPI_DNCMD_EN))
			return 0;
		udelay(1);
	} while (--timeout);

	return -EBUSY;
}

static int spacemit_espi_poll_status(struct spacemit_espi *espi, u32 expected)
{
	unsigned int timeout = ESPI_CFG_TIMEOUT_US / 10;
	u32 status;

	writel(expected, espi->regs + ESPI_SLAVE0_INT_STS);

	do {
		status = readl(espi->regs + ESPI_SLAVE0_INT_STS);
		if (!status) {
			udelay(10);
			continue;
		}

		writel(status, espi->regs + ESPI_SLAVE0_INT_STS);

		if (status & expected)
			return 0;

		if (status & (ESPI_PROTOCOL_INT | ESPI_RESPONSE_INT))
			return -EIO;

		udelay(10);
	} while (--timeout);

	return -ETIMEDOUT;
}

static int spacemit_espi_cmd_get_config(struct spacemit_espi *espi, u16 addr, u32 *value)
{
	int ret;

	spacemit_espi_write_hdr(espi, 0, 0);
	spacemit_espi_write_hdr(espi, 1, addr >> 8);
	spacemit_espi_write_hdr(espi, 2, addr);
	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_GET_CONFIGURATION);

	ret = spacemit_espi_poll_status(espi, ESPI_DNCMD_INT);
	if (ret)
		return ret;

	*value = spacemit_espi_read_hdr(espi, 3);
	*value |= (u32)spacemit_espi_read_hdr(espi, 4) << 8;
	*value |= (u32)spacemit_espi_read_hdr(espi, 5) << 16;
	*value |= (u32)spacemit_espi_read_hdr(espi, 6) << 24;

	return 0;
}

static int spacemit_espi_cmd_set_config(struct spacemit_espi *espi, u16 addr, u32 value)
{
	spacemit_espi_write_hdr(espi, 0, 0);
	spacemit_espi_write_hdr(espi, 1, addr >> 8);
	spacemit_espi_write_hdr(espi, 2, addr);
	spacemit_espi_write_hdr(espi, 3, value);
	spacemit_espi_write_hdr(espi, 4, value >> 8);
	spacemit_espi_write_hdr(espi, 5, value >> 16);
	spacemit_espi_write_hdr(espi, 6, value >> 24);
	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_SET_CONFIGURATION);

	return spacemit_espi_poll_status(espi, ESPI_DNCMD_INT);
}

static u32 spacemit_espi_vw_shadow_bit(u8 group, u8 wire)
{
	return BIT(group * 4 + wire);
}

static __maybe_unused const struct spacemit_espi_vw_event *
spacemit_espi_vw_find_m2s_sys_event(const char *name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(spacemit_espi_m2s_sys_events); i++) {
		if (!strcasecmp(name, spacemit_espi_m2s_sys_events[i].name))
			return &spacemit_espi_m2s_sys_events[i];
	}

	return NULL;
}

static __maybe_unused const struct spacemit_espi_vw_event *
spacemit_espi_vw_find_s2m_sys_event_by_wire(u8 index, u8 wire)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(spacemit_espi_s2m_sys_events); i++) {
		const struct spacemit_espi_vw_event *event =
			&spacemit_espi_s2m_sys_events[i];

		if (event->group == index && event->wire == wire)
			return event;
	}

	return NULL;
}

static bool spacemit_espi_vw_s2m_sys_uses_group_data(u8 index)
{
	return index == ESPI_S2M_SYS_PCH_TO_EC0_INDEX ||
	       index == ESPI_S2M_SYS_PCH_TO_EC1_INDEX;
}

static void spacemit_espi_vw_clear_s2m_sys_group_cache(struct spacemit_espi *espi,
						       u8 index)
{
	unsigned long flags;

	if (!spacemit_espi_vw_s2m_sys_uses_group_data(index))
		return;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	espi->s2m_sys_group_level[index] = 0;
	espi->s2m_sys_group_valid[index] = 0;
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);
}

static bool
spacemit_espi_vw_s2m_sys_group_snapshot(const struct spacemit_espi_vw_snapshot *st,
					u8 index, u8 wire, bool *level)
{
	int group;

	for (group = 0; group < ESPI_VWIRE_RX_GROUP_COUNT; group++) {
		u8 group_index = (st->rxvw_index >> (group * 8)) & 0xff;
		u8 data = (st->rxvw_data >> (group * 8)) & 0xff;

		if (group_index != index || !(st->vw_ctl & BIT(group)) ||
		    !(data & ESPI_VWIRE_SYSTEM_VALID(wire)))
			continue;

		*level = !!(data & ESPI_VWIRE_SYSTEM_LEVEL(wire));
		return true;
	}

	return false;
}

static int spacemit_espi_vw_put_locked(struct spacemit_espi *espi, u8 index, u8 data)
{
	int ret;

	ret = spacemit_espi_wait_tx_idle(espi);
	if (ret)
		return ret;

	spacemit_espi_write_hdr(espi, 0, 0);
	writel(index | ((u32)data << 8), espi->regs + ESPI_DN_TXDATA_PORT);
	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_PUT_VW);

	return spacemit_espi_poll_status(espi, ESPI_DNCMD_INT);
}

static __maybe_unused int spacemit_espi_vw_put_irq_locked(struct spacemit_espi *espi,
					   u8 irq, bool level)
{
	if (irq >= ESPI_VWIRE_IRQ_COUNT)
		return -EINVAL;

	dev_warn_once(espi->dev,
		 "[eSPI][VW][IRQ] IRQ%u: Host->EC IRQ virtual wires are S2M (EC->Host) only\n",
		 irq);
	return -EOPNOTSUPP;
}

static __maybe_unused int spacemit_espi_vw_put_sys_locked(struct spacemit_espi *espi,
					   u8 group, u8 wire, bool level)
{
	int ret;
	u8 data;

	if (group < ESPI_VWIRE_SYS_GROUP_MIN ||
	    group > ESPI_VWIRE_SYS_GROUP_MAX || wire > 3)
		return -EINVAL;

	data = ESPI_VWIRE_SYSTEM_VALID(wire);
	if (level)
		data |= ESPI_VWIRE_SYSTEM_LEVEL(wire);

	ret = spacemit_espi_vw_put_locked(espi, group, data);
	if (ret)
		return ret;

	if (group * 4 + wire < 32) {
		if (level)
			espi->m2s_sys_shadow |=
				spacemit_espi_vw_shadow_bit(group, wire);
		else
			espi->m2s_sys_shadow &=
				~spacemit_espi_vw_shadow_bit(group, wire);
	}
	espi->m2s_sys_valid[group] |= BIT(wire);
	if (level)
		espi->m2s_sys_level[group] |= BIT(wire);
	else
		espi->m2s_sys_level[group] &= ~BIT(wire);

	dev_info(espi->dev,
		 "[eSPI][VW][M2S Host->EC][SYS] index=0x%02x wire=%u state=%s\n",
		 group, wire, level ? "high" : "low");
	return 0;
}

static __maybe_unused int spacemit_espi_vw_put_gpio_locked(struct spacemit_espi *espi,
					    u8 group, u8 wire, bool level)
{
	int ret;
	u8 data;
	u16 bit;

	if (group < ESPI_VWIRE_GPIO_GROUP_MIN ||
	    group > ESPI_VWIRE_GPIO_GROUP_MAX || wire > 3)
		return -EINVAL;

	data = ESPI_VWIRE_GPIO_VALID(wire);
	if (level)
		data |= ESPI_VWIRE_GPIO_LEVEL(wire);

	ret = spacemit_espi_vw_put_locked(espi, group, data);
	if (ret)
		return ret;

	bit = BIT((group - ESPI_VWIRE_GPIO_GROUP_MIN) * 4 + wire);
	espi->m2s_gpio_valid_shadow |= bit;
	if (level)
		espi->m2s_gpio_level_shadow |= bit;
	else
		espi->m2s_gpio_level_shadow &= ~bit;

	dev_info(espi->dev,
		 "[eSPI][VW][M2S Host->EC][GPIO] index=0x%02x wire=%u state=%s\n",
		 group, wire, level ? "high" : "low");
	return 0;
}

static const char *spacemit_espi_vw_level_str(bool high)
{
	return high ? "high" : "low";
}

static __maybe_unused const char *spacemit_espi_yes_no(bool value)
{
	return value ? "yes" : "no";
}

static const char *spacemit_espi_vw_asserted_str(bool level, bool active_low)
{
	return (active_low ? !level : level) ? "yes" : "no";
}

static __maybe_unused void spacemit_espi_vw_read_snapshot(struct spacemit_espi *espi,
					   struct spacemit_espi_vw_snapshot *st)
{
	st->int_sts = readl(espi->regs + ESPI_SLAVE0_INT_STS);
	st->rxvw_sts = readl(espi->regs + ESPI_SLAVE0_RXVW_STS);
	st->rxvw = readl(espi->regs + ESPI_SLAVE0_RXVW);
	st->rxvw_data = readl(espi->regs + ESPI_SLAVE0_RXVW_DATA);
	st->rxvw_index = readl(espi->regs + ESPI_SLAVE0_RXVW_INDEX);
	st->vw_ctl = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	st->vw_polarity = readl(espi->regs + ESPI_SLAVE0_VW_POLARITY);
	st->m2s_sts = readl(espi->regs + ESPI_SLAVE0_M2S_STS);
	st->m2s_mask = readl(espi->regs + ESPI_SLAVE0_M2S_MASK);
	st->s2m_mask = readl(espi->regs + ESPI_SLAVE0_S2M_MASK);
}

static __maybe_unused bool spacemit_espi_vw_s2m_sys_current_level(struct spacemit_espi *espi,
						   const struct spacemit_espi_vw_snapshot *st,
						   const struct spacemit_espi_vw_event *event)
{
	bool level;

	if (spacemit_espi_vw_s2m_sys_uses_group_data(event->group)) {
		if (spacemit_espi_vw_s2m_sys_group_snapshot(st, event->group,
							    event->wire,
							    &level))
			return level;

		return !!(espi->s2m_sys_group_level[event->group] &
			  BIT(event->wire));
	}

	return !!(st->rxvw & event->reg_bit);
}

static __maybe_unused bool spacemit_espi_vw_s2m_sys_current_valid(struct spacemit_espi *espi,
						   const struct spacemit_espi_vw_snapshot *st,
						   const struct spacemit_espi_vw_event *event)
{
	bool level;

	if (!spacemit_espi_vw_s2m_sys_uses_group_data(event->group))
		return true;

	if (spacemit_espi_vw_s2m_sys_group_snapshot(st, event->group,
						    event->wire, &level))
		return true;

	return !!(espi->s2m_sys_group_valid[event->group] &
		  BIT(event->wire));
}

static void spacemit_espi_vw_seed_s2m_sys_shadow(struct spacemit_espi *espi)
{
	unsigned long flags;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	espi->s2m_sys_shadow = readl(espi->regs + ESPI_SLAVE0_RXVW);
	espi->s2m_sys_shadow_valid = true;
	memset(espi->s2m_sys_group_level, 0,
	       sizeof(espi->s2m_sys_group_level));
	memset(espi->s2m_sys_group_valid, 0,
	       sizeof(espi->s2m_sys_group_valid));
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);
}

static void spacemit_espi_vw_stop_s2m_sys_poll(struct spacemit_espi *espi)
{
	unsigned long flags;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	espi->s2m_sys_poll_until = 0;
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);

	cancel_delayed_work_sync(&espi->s2m_sys_poll_work);
}

static __maybe_unused void spacemit_espi_vw_stop_s2m_sys_poll_locked(struct spacemit_espi *espi)
{
	lockdep_assert_held(&espi->s2m_sys_lock);
	espi->s2m_sys_poll_until = 0;
	cancel_delayed_work(&espi->s2m_sys_poll_work);
}

static void spacemit_espi_vw_map_rx_group(struct spacemit_espi *espi,
					  u8 group, u8 index)
{
	u32 val;
	u8 old_index;

	val = readl(espi->regs + ESPI_SLAVE0_RXVW_INDEX);
	old_index = (val >> (group * 8)) & 0xff;
	val &= ~(0xff << (group * 8));
	val |= (u32)index << (group * 8);
	writel(val, espi->regs + ESPI_SLAVE0_RXVW_INDEX);

	val = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	val |= BIT(group);
	writel(val, espi->regs + ESPI_SLAVE0_VW_CTL);

	if (old_index != index)
		spacemit_espi_vw_clear_s2m_sys_group_cache(espi, old_index);
	spacemit_espi_vw_clear_s2m_sys_group_cache(espi, index);
}

static void spacemit_espi_vw_map_s2m_sys_pch(struct spacemit_espi *espi)
{
	spacemit_espi_vw_map_rx_group(espi, 0,
				      ESPI_S2M_SYS_PCH_TO_EC0_INDEX);
	spacemit_espi_vw_map_rx_group(espi, 1,
				      ESPI_S2M_SYS_PCH_TO_EC1_INDEX);
}

static __maybe_unused int spacemit_espi_oob_put_locked(struct spacemit_espi *espi,
					u8 cycle, u8 tag,
					const u8 *buf, u16 len)
{
	int ret;

	if (len < 3 || len > ESPI_OOB_MAX_SIZE || tag > 0xf)
		return -EINVAL;

	ret = spacemit_espi_wait_tx_idle(espi);
	if (ret)
		return ret;

	spacemit_espi_write_hdr(espi, 0, cycle);
	spacemit_espi_write_hdr(espi, 1, FIELD_PREP(ESPI_TAG_MASK, tag) |
				((len >> 8) & ESPI_LEN_HIGH_MASK));
	spacemit_espi_write_hdr(espi, 2, len);
	spacemit_espi_write_hdr(espi, 3, buf[0]);
	spacemit_espi_write_hdr(espi, 4, buf[1]);
	spacemit_espi_write_hdr(espi, 5, buf[2]);
	spacemit_espi_write_fifo(espi, buf + 3, len - 3);

	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_PUT_OOB);
	return spacemit_espi_poll_status(espi, ESPI_DNCMD_INT);
}

static __maybe_unused void spacemit_espi_oob_clear_locked(struct spacemit_espi *espi)
{
	spacemit_espi_clear_up_cmd_status(espi);
	writel(ESPI_RXOOB_INT | ESPI_RXOOB_OFLOW_INT,
	       espi->regs + ESPI_SLAVE0_INT_STS);
	espi->oob_rx_valid = false;
	espi->oob_rx_len = 0;
}

static __maybe_unused int spacemit_espi_oob_recv_locked(struct spacemit_espi *espi)
{
	u32 up_hdr = readl(espi->regs + ESPI_UP_RXHDR);
	u32 int_sts = readl(espi->regs + ESPI_SLAVE0_INT_STS);
	u16 len;
	int i;

	if (!(up_hdr & ESPI_UP_CMD_STATUS))
		return -ENODATA;

	if (FIELD_GET(ESPI_UPCMD_TYPE_MASK, up_hdr) != ESPI_UPCMD_OOB_CHANNEL)
		return -EBUSY;

	for (i = 0; i < ESPI_OOB_MESSAGE_FULL_HDR_LEN; i++)
		espi->oob_rx_hdr[i] = spacemit_espi_read_rxhdr(espi, i);

	len = spacemit_espi_hdr_len(espi->oob_rx_hdr);
	if (len < 3 || len > ESPI_OOB_MAX_SIZE) {
		spacemit_espi_oob_clear_locked(espi);
		return -EMSGSIZE;
	}

	espi->oob_rx[0] = espi->oob_rx_hdr[3];
	espi->oob_rx[1] = espi->oob_rx_hdr[4];
	espi->oob_rx[2] = espi->oob_rx_hdr[5];
	spacemit_espi_read_fifo(espi, espi->oob_rx + 3, len - 3);
	espi->oob_rx_len = len;
	espi->oob_rx_valid = true;

	spacemit_espi_clear_up_cmd_status(espi);
	if (int_sts & ESPI_RXOOB_INT)
		writel(ESPI_RXOOB_INT, espi->regs + ESPI_SLAVE0_INT_STS);

	return 0;
}

static __maybe_unused int spacemit_espi_flash_put_completion_locked(struct spacemit_espi *espi,
						    bool success, u8 code,
						    u8 tag, const u8 *buf,
						    u16 len)
{
	u8 cycle;
	int ret;

	if (len > ESPI_FLASH_MAX_SIZE || tag > 0xf)
		return -EINVAL;
	if (!success && len)
		return -EINVAL;

	ret = spacemit_espi_wait_tx_idle(espi);
	if (ret)
		return ret;

	code &= 0x3;
	if (!success)
		cycle = ESPI_CYCLE_UNSUCCESS(code);
	else if (len)
		cycle = ESPI_CYCLE_SUCCESS_DATA(code);
	else
		cycle = ESPI_CYCLE_SUCCESS;

	spacemit_espi_write_hdr(espi, 0, cycle);
	spacemit_espi_write_hdr(espi, 1, FIELD_PREP(ESPI_TAG_MASK, tag) |
				((len >> 8) & ESPI_LEN_HIGH_MASK));
	spacemit_espi_write_hdr(espi, 2, len);
	spacemit_espi_write_fifo(espi, buf, len);

	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_PUT_FLASH_C);
	return spacemit_espi_poll_status(espi, ESPI_DNCMD_INT);
}

static __maybe_unused int spacemit_espi_flash_recv_locked(struct spacemit_espi *espi)
{
	u32 up_hdr = readl(espi->regs + ESPI_UP_RXHDR);
	u32 int_sts = readl(espi->regs + ESPI_SLAVE0_INT_STS);
	u16 len;
	u16 payload_len = 0;
	u8 cycle;
	int i;

	if (!(up_hdr & ESPI_UP_CMD_STATUS))
		return -ENODATA;

	if (FIELD_GET(ESPI_UPCMD_TYPE_MASK, up_hdr) != ESPI_UPCMD_FLASH_CHANNEL)
		return -EBUSY;

	for (i = 0; i < ESPI_FLASH_ACCESS_REQUEST_HDR_LEN; i++)
		espi->flash_rx_hdr[i] = spacemit_espi_read_rxhdr(espi, i);

	cycle = espi->flash_rx_hdr[0];
	len = spacemit_espi_hdr_len(espi->flash_rx_hdr);
	if (len > ESPI_FLASH_MAX_SIZE) {
		spacemit_espi_clear_up_cmd_status(espi);
		writel(ESPI_FLASH_REQ_INT, espi->regs + ESPI_SLAVE0_INT_STS);
		return -EMSGSIZE;
	}

	if (cycle != ESPI_CYCLE_FLASH_READ &&
	    cycle != ESPI_CYCLE_FLASH_WRITE &&
	    cycle != ESPI_CYCLE_FLASH_ERASE) {
		spacemit_espi_clear_up_cmd_status(espi);
		writel(ESPI_FLASH_REQ_INT, espi->regs + ESPI_SLAVE0_INT_STS);
		return -EPROTO;
	}

	if (cycle == ESPI_CYCLE_FLASH_WRITE)
		payload_len = len;

	spacemit_espi_read_fifo(espi, espi->flash_rx, payload_len);
	espi->flash_rx_len = len;
	espi->flash_rx_valid = true;

	spacemit_espi_clear_up_cmd_status(espi);
	if (int_sts & ESPI_FLASH_REQ_INT)
		writel(ESPI_FLASH_REQ_INT, espi->regs + ESPI_SLAVE0_INT_STS);

	return 0;
}

/*
 * VW IRQ domain — bridges eSPI SERIRQ lines (0-23) to Linux IRQs.
 * The hardware ack (RXVW_STS clear) is done in the parent ISR before
 * generic_handle_domain_irq() is called, so the irq_chip ack is a no-op.
 */
static void spacemit_espi_vw_irq_mask(struct irq_data *d)
{
	struct spacemit_espi *espi = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&espi->vw_irq_lock, flags);
	val = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	val |= ESPI_VW_CTL_IRQ_MASK(d->hwirq);
	writel(val, espi->regs + ESPI_SLAVE0_VW_CTL);
	raw_spin_unlock_irqrestore(&espi->vw_irq_lock, flags);
}

static void spacemit_espi_vw_irq_unmask(struct irq_data *d)
{
	struct spacemit_espi *espi = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&espi->vw_irq_lock, flags);
	val = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	val &= ~ESPI_VW_CTL_IRQ_MASK(d->hwirq);
	writel(val, espi->regs + ESPI_SLAVE0_VW_CTL);
	raw_spin_unlock_irqrestore(&espi->vw_irq_lock, flags);
}

static struct irq_chip spacemit_espi_vw_irq_chip = {
	.name		= "eSPI-VW",
	.irq_mask	= spacemit_espi_vw_irq_mask,
	.irq_unmask	= spacemit_espi_vw_irq_unmask,
	.flags		= IRQCHIP_SKIP_SET_WAKE,
};

static int spacemit_espi_vw_domain_map(struct irq_domain *d,
				       unsigned int virq,
				       irq_hw_number_t hw)
{
	irq_set_chip_and_handler(virq, &spacemit_espi_vw_irq_chip,
				 handle_simple_irq);
	irq_set_chip_data(virq, d->host_data);
	irq_set_noprobe(virq);
	return 0;
}

static const struct irq_domain_ops spacemit_espi_vw_domain_ops = {
	.map	= spacemit_espi_vw_domain_map,
	.xlate	= irq_domain_xlate_onecell,
};

/* Forward declarations: VW runtime helpers used by the IRQ handler and
 * controller init path below, defined in the Virtual Wire core section. */
static const char *spacemit_espi_vw_asserted_str(bool level, bool active_low);
static const struct spacemit_espi_vw_event * spacemit_espi_vw_find_s2m_sys_event_by_wire(u8 index, u8 wire);
static const char *spacemit_espi_vw_level_str(bool high);
static void spacemit_espi_vw_map_s2m_sys_pch(struct spacemit_espi *espi);
static bool spacemit_espi_vw_s2m_sys_uses_group_data(u8 index);
static void spacemit_espi_vw_seed_s2m_sys_shadow(struct spacemit_espi *espi);
static void spacemit_espi_vw_stop_s2m_sys_poll(struct spacemit_espi *espi);

static void spacemit_espi_irq_log_errors(struct spacemit_espi *espi, u32 status)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(spacemit_espi_int_bits); i++) {
		u32 bit = spacemit_espi_int_bits[i].bit;

		if (!(status & bit) ||
		    !(bit & (ESPI_PROTOCOL_INT | ESPI_RESPONSE_INT)))
			continue;

		dev_err(espi->dev,
			"[eSPI][Host][INTR][ERR] %s INT_STS=0x%08x\n",
			spacemit_espi_int_bits[i].name, status);
	}
}

static bool spacemit_espi_vw_log_s2m_sys_changes(struct spacemit_espi *espi,
						  u32 rxvw, const char *source,
						  int linux_irq)
{
	u32 s2m_mask = readl(espi->regs + ESPI_SLAVE0_S2M_MASK);
	bool logged = false;
	unsigned long flags;
	u32 changed;
	int i;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	changed = espi->s2m_sys_shadow_valid ?
		  (rxvw ^ espi->s2m_sys_shadow) :
		  ESPI_S2M_SYS_EVENT_MASK;
	espi->s2m_sys_shadow = rxvw;
	espi->s2m_sys_shadow_valid = true;

	/* Fire SCI notifier under s2m_sys_lock to serialise against
	 * register/unregister which also hold this lock. */
	if ((changed & ESPI_RXVW_SCI_BIT) && !(rxvw & ESPI_RXVW_SCI_BIT))
		raw_notifier_call_chain(&espi->sci_notifier, 0, NULL);

	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);

	changed &= ESPI_S2M_SYS_EVENT_MASK;

	for (i = 0; i < ARRAY_SIZE(spacemit_espi_s2m_sys_events); i++) {
		const struct spacemit_espi_vw_event *event =
			&spacemit_espi_s2m_sys_events[i];
		bool level = !!(rxvw & event->reg_bit);

		if (spacemit_espi_vw_s2m_sys_uses_group_data(event->group))
			continue;

		if (!(changed & event->reg_bit))
			continue;

		dev_dbg(espi->dev,
			 "[eSPI][Host][INTR][VW][SYS][%s] name=%s index=0x%02x wire=%u level=%s asserted=%s mask=%d linux_irq=%d\n",
			 source, event->name, event->group, event->wire,
			 spacemit_espi_vw_level_str(level),
			 spacemit_espi_vw_asserted_str(level,
						      event->active_low),
			 !!(s2m_mask & event->reg_bit), linux_irq);
		logged = true;
	}

	return logged;
}

static bool spacemit_espi_vw_log_s2m_sys_group(struct spacemit_espi *espi,
					       u8 rx_group, u8 index, u8 data,
					       const char *source, int linux_irq)
{
	u32 s2m_mask = readl(espi->regs + ESPI_SLAVE0_S2M_MASK);
	bool logged = false;
	unsigned long flags;
	u8 level_bits = data & GENMASK(3, 0);
	u8 valid_bits = (data >> 4) & GENMASK(3, 0);
	u8 changed;
	int wire;

	if (!spacemit_espi_vw_s2m_sys_uses_group_data(index))
		return false;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	changed = (level_bits ^ espi->s2m_sys_group_level[index]) |
		  (valid_bits & ~espi->s2m_sys_group_valid[index]);
	espi->s2m_sys_group_level[index] = level_bits;
	espi->s2m_sys_group_valid[index] |= valid_bits;
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);

	for (wire = 0; wire < ESPI_VWIRE_GPIO_PER_GROUP; wire++) {
		const struct spacemit_espi_vw_event *event;
		bool level;

		if (!(data & ESPI_VWIRE_SYSTEM_VALID(wire)) ||
		    !(changed & ESPI_VWIRE_SYSTEM_LEVEL(wire)))
			continue;

		event = spacemit_espi_vw_find_s2m_sys_event_by_wire(index,
								    wire);
		if (!event)
			continue;

		level = !!(data & ESPI_VWIRE_SYSTEM_LEVEL(wire));
		dev_dbg(espi->dev,
			 "[eSPI][Host][INTR][VW][SYS][%s] name=%s index=0x%02x wire=%u level=%s asserted=%s mask=%d rx_group=%u linux_irq=%d\n",
			 source, event->name, event->group, event->wire,
			 spacemit_espi_vw_level_str(level),
			 spacemit_espi_vw_asserted_str(level,
						      event->active_low),
			 !!(s2m_mask & event->reg_bit), rx_group, linux_irq);
		logged = true;
	}

	return logged;
}

static void spacemit_espi_vw_poll_s2m_sys_groups(struct spacemit_espi *espi,
						 const char *source,
						 int linux_irq)
{
	u32 rxvw_data = readl(espi->regs + ESPI_SLAVE0_RXVW_DATA);
	u32 rxvw_index = readl(espi->regs + ESPI_SLAVE0_RXVW_INDEX);
	u32 vw_ctl = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	int group;

	for (group = 0; group < ESPI_VWIRE_RX_GROUP_COUNT; group++) {
		u8 index;
		u8 data;

		if (!(vw_ctl & BIT(group)))
			continue;

		index = (rxvw_index >> (group * 8)) & 0xff;
		if (!spacemit_espi_vw_s2m_sys_uses_group_data(index))
			continue;

		data = (rxvw_data >> (group * 8)) & 0xff;
		spacemit_espi_vw_log_s2m_sys_group(espi, group, index, data,
						   source, linux_irq);
	}
}

static void spacemit_espi_vw_arm_s2m_sys_poll(struct spacemit_espi *espi)
{
	unsigned long flags;

	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	espi->s2m_sys_poll_until =
		jiffies + msecs_to_jiffies(ESPI_S2M_SYS_POLL_WINDOW_MS);
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);

	mod_delayed_work(system_wq, &espi->s2m_sys_poll_work, 0);
}

static void spacemit_espi_s2m_sys_poll_work(struct work_struct *work)
{
	struct spacemit_espi *espi =
		container_of(to_delayed_work(work), struct spacemit_espi,
			     s2m_sys_poll_work);
	unsigned long flags;
	bool again;
	u32 rxvw;

	rxvw = readl(espi->regs + ESPI_SLAVE0_RXVW);
	spacemit_espi_vw_log_s2m_sys_changes(espi, rxvw, "poll", -1);
	spacemit_espi_vw_poll_s2m_sys_groups(espi, "poll", -1);
	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	again = espi->s2m_sys_poll_until &&
		time_before(jiffies, espi->s2m_sys_poll_until);
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);

	if (again)
		queue_delayed_work(system_wq, &espi->s2m_sys_poll_work,
				   usecs_to_jiffies(ESPI_S2M_SYS_POLL_INTERVAL_US));
}

static u32 spacemit_espi_irq_log_vw(struct spacemit_espi *espi,
				    int linux_irq, u32 int_sts,
				    u32 rxvw_sts)
{
	u32 rxvw = readl(espi->regs + ESPI_SLAVE0_RXVW);
	u32 rxvw_data = readl(espi->regs + ESPI_SLAVE0_RXVW_DATA);
	u32 rxvw_index = readl(espi->regs + ESPI_SLAVE0_RXVW_INDEX);
	u32 vw_ctl = readl(espi->regs + ESPI_SLAVE0_VW_CTL);
	u32 vw_polarity = readl(espi->regs + ESPI_SLAVE0_VW_POLARITY);
	u32 int_ack = int_sts & ESPI_VW_RX_INT;
	int group, wire;

	if (rxvw_sts)
		writel(rxvw_sts, espi->regs + ESPI_SLAVE0_RXVW_STS);
	if (int_ack)
		writel(int_ack, espi->regs + ESPI_SLAVE0_INT_STS);

	if (rxvw_sts & ESPI_RXVW_SYS_EVT_STS) {
		spacemit_espi_vw_log_s2m_sys_changes(espi, rxvw, "irq",
						     linux_irq);
		spacemit_espi_vw_arm_s2m_sys_poll(espi);
	}

	{
		u32 irq_sts = rxvw_sts & ESPI_RXVW_IRQ_STS_MASK;

		while (irq_sts) {
			int hw = __ffs(irq_sts);

			irq_sts &= irq_sts - 1;
			dev_dbg(espi->dev,
				"[eSPI][Host][INTR][VW][IRQ] hw_irq=%d polarity=%s mask=%d\n",
				hw, spacemit_espi_vw_level_str(vw_polarity & BIT(hw)),
				!!(vw_ctl & ESPI_VW_CTL_IRQ_MASK(hw)));

			if (espi->vw_irq_domain)
				generic_handle_domain_irq(espi->vw_irq_domain, hw);
		}
	}

	for (group = 0; group < 4; group++) {
		u32 grp_int = ESPI_RXVW_GRP0_INT << group;
		u8 index, data, gpio_base;

		if (!(int_sts & grp_int))
			continue;

		index = (rxvw_index >> (group * 8)) & 0xff;
		data = (rxvw_data >> (group * 8)) & 0xff;
		if (spacemit_espi_vw_log_s2m_sys_group(espi, group, index,
							data, "grp", linux_irq)) {
			spacemit_espi_vw_arm_s2m_sys_poll(espi);
			continue;
		}

		if (index >= ESPI_VWIRE_GPIO_GROUP_MIN &&
		    index <= ESPI_VWIRE_GPIO_GROUP_MAX)
			gpio_base = (index - ESPI_VWIRE_GPIO_GROUP_MIN) *
				    ESPI_VWIRE_GPIO_PER_GROUP;
		else
			continue;

		for (wire = 0; wire < ESPI_VWIRE_GPIO_PER_GROUP; wire++) {
			u8 gpio = gpio_base == 0xff ? 0xff : gpio_base + wire;
			const char *name = gpio < ARRAY_SIZE(spacemit_espi_s2m_gpio_names) ?
					   spacemit_espi_s2m_gpio_names[gpio] :
					   "N/A";

			dev_dbg(espi->dev,
				 "[eSPI][Host][INTR][VW][GPIO] group=%d index=0x%02x name=%s wire=%d level=%s valid=%d linux_irq=%d\n",
				 group, index, name, wire,
				 spacemit_espi_vw_level_str(data & BIT(wire)),
				 !!(data & ESPI_VWIRE_GPIO_VALID(wire)),
				 linux_irq);
		}
	}

	return int_ack;
}

static irqreturn_t spacemit_espi_irq(int irq, void *dev_id)
{
	struct spacemit_espi *espi = dev_id;
	u32 status = readl(espi->regs + ESPI_SLAVE0_INT_STS);
	u32 ack = status & (ESPI_ALL_INT & ~ESPI_DNCMD_INT);
	u32 rxvw_sts = readl(espi->regs + ESPI_SLAVE0_RXVW_STS);
	u32 vw_ack = 0;
	bool vw_line = irq == espi->vw_irq;
	bool log_vw = (status & ESPI_VW_RX_INT) || (vw_line && rxvw_sts);

	if (!status && !log_vw)
		return IRQ_NONE;

	if (status & ESPI_RXMSG_INT)
		dev_dbg(espi->dev,
			 "[eSPI][Host][INTR][VW][MSG] RXMSG_INT RXVW_STS=0x%08x RXVW=0x%08x linux_irq=%d\n",
			 readl(espi->regs + ESPI_SLAVE0_RXVW_STS),
			 readl(espi->regs + ESPI_SLAVE0_RXVW), irq);

	if (log_vw)
		vw_ack = spacemit_espi_irq_log_vw(espi, irq, status,
						  rxvw_sts);

	if (status & ESPI_RXOOB_INT)
		dev_dbg(espi->dev,
			 "[eSPI][Host][INTR][OOB] RXOOB_INT UP_RXHDR0=0x%08x linux_irq=%d\n",
			 readl(espi->regs + ESPI_UP_RXHDR), irq);

	if (status & ESPI_FLASH_REQ_INT)
		dev_dbg(espi->dev,
			 "[eSPI][Host][INTR][FLASH] FLASH_REQ_INT UP_RXHDR0=0x%08x linux_irq=%d\n",
			 readl(espi->regs + ESPI_UP_RXHDR), irq);

	spacemit_espi_irq_log_errors(espi, status);

	ack &= ~vw_ack;
	if (ack)
		writel(ack, espi->regs + ESPI_SLAVE0_INT_STS);

	return IRQ_HANDLED;
}

static void spacemit_espi_enable_irqs(struct spacemit_espi *espi)
{
	writel(ESPI_ALL_INT & ~ESPI_DNCMD_INT, espi->regs + ESPI_SLAVE0_INT_EN);
}

static void spacemit_espi_reset_controller(struct spacemit_espi *espi)
{
	u32 val;

	val = readl(espi->regs + ESPI_GLOBAL_CONTROL_1);
	val &= ~ESPI_ESPI_RSTN;
	writel(val, espi->regs + ESPI_GLOBAL_CONTROL_1);

	val = readl(espi->regs + ESPI_GLOBAL_CONTROL_1);
	val |= ESPI_ESPI_RSTN | ESPI_SW_RST;
	writel(val, espi->regs + ESPI_GLOBAL_CONTROL_1);
}

static void spacemit_espi_send_inband_reset(struct spacemit_espi *espi)
{
	spacemit_espi_trigger_cmd(espi, ESPI_DNCMD_IN_BAND_RESET);
	spacemit_espi_wait_tx_idle(espi);
	udelay(1000);
}

static u32 spacemit_espi_freq_to_sel(u32 mhz)
{
	switch (mhz) {
	case 66:
		return ESPI_GEN_OP_FREQ_66MHZ;
	case 50:
		return ESPI_GEN_OP_FREQ_50MHZ;
	case 33:
		return ESPI_GEN_OP_FREQ_33MHZ;
	case 25:
		return ESPI_GEN_OP_FREQ_25MHZ;
	case 20:
	default:
		return ESPI_GEN_OP_FREQ_20MHZ;
	}
}

static u32 spacemit_espi_build_master_only_config(struct spacemit_espi *espi)
{
	u32 cfg = 0;

	if (espi->crc_enable)
		cfg |= ESPI_GEN_CRC_ENABLE;

	if (espi->alert_pin_mode) {
		cfg |= ESPI_GEN_ALERT_MODE_PIN;
		if (espi->alert_open_drain)
			cfg |= ESPI_GEN_OPEN_DRAIN_ALERT_SEL;
	}

	cfg |= FIELD_PREP(ESPI_GEN_IO_MODE_SEL_MASK, espi->io_mode);
	cfg |= FIELD_PREP(ESPI_GEN_OP_FREQ_SEL_MASK,
			  spacemit_espi_freq_to_sel(espi->op_freq_mhz));

	if (espi->enable_peri)
		cfg |= ESPI_GEN_PERI_CHAN_SUP;
	if (espi->enable_vwire)
		cfg |= ESPI_GEN_VWIRE_CHAN_SUP;
	if (espi->enable_oob)
		cfg |= ESPI_GEN_OOB_CHAN_SUP;
	if (espi->enable_flash)
		cfg |= ESPI_GEN_FLASH_CHAN_SUP;

	return cfg;
}

static u32 spacemit_espi_build_negotiated_config(struct spacemit_espi *espi,
						 u32 slave_caps)
{
	u32 cfg = 0;
	u32 io_mode;
	u32 freq;

	if (espi->crc_enable)
		cfg |= ESPI_GEN_CRC_ENABLE;

	if (espi->alert_pin_mode) {
		cfg |= ESPI_GEN_ALERT_MODE_PIN;
		if (espi->alert_open_drain &&
		    (slave_caps & ESPI_GEN_OPEN_DRAIN_ALERT_SUP))
			cfg |= ESPI_GEN_OPEN_DRAIN_ALERT_SEL;
	}

	io_mode = min_t(u32, espi->io_mode,
			FIELD_GET(ESPI_GEN_IO_MODE_SUP_MASK, slave_caps));
	freq = min_t(u32, spacemit_espi_freq_to_sel(espi->op_freq_mhz),
		     FIELD_GET(ESPI_GEN_OP_FREQ_SUP_MASK, slave_caps));
	cfg |= FIELD_PREP(ESPI_GEN_IO_MODE_SEL_MASK, io_mode);
	cfg |= FIELD_PREP(ESPI_GEN_OP_FREQ_SEL_MASK, freq);

	if (espi->enable_peri && (slave_caps & ESPI_GEN_PERI_CHAN_SUP))
		cfg |= ESPI_GEN_PERI_CHAN_SUP;
	if (espi->enable_vwire && (slave_caps & ESPI_GEN_VWIRE_CHAN_SUP))
		cfg |= ESPI_GEN_VWIRE_CHAN_SUP;
	if (espi->enable_oob && (slave_caps & ESPI_GEN_OOB_CHAN_SUP))
		cfg |= ESPI_GEN_OOB_CHAN_SUP;
	if (espi->enable_flash && (slave_caps & ESPI_GEN_FLASH_CHAN_SUP))
		cfg |= ESPI_GEN_FLASH_CHAN_SUP;

	return cfg;
}

static int spacemit_espi_configure_channels(struct spacemit_espi *espi, u32 cfg)
{
	int ret;

	if (cfg & ESPI_GEN_PERI_CHAN_SUP) {
		ret = spacemit_espi_cmd_set_config(espi, ESPI_SLAVE_PERI_CFG,
						   ESPI_ENABLE_PR_CHANNEL);
		if (ret)
			return ret;
	}

	if (cfg & ESPI_GEN_VWIRE_CHAN_SUP) {
		ret = spacemit_espi_cmd_set_config(espi, ESPI_SLAVE_VWIRE_CFG,
						   ESPI_ENABLE_VW_CHANNEL);
		if (ret)
			return ret;
	}

	if (cfg & ESPI_GEN_OOB_CHAN_SUP) {
		ret = spacemit_espi_cmd_set_config(espi, ESPI_SLAVE_OOB_CFG,
						   ESPI_ENABLE_OOB_CHANNEL);
		if (ret)
			return ret;
	}

	if (cfg & ESPI_GEN_FLASH_CHAN_SUP) {
		ret = spacemit_espi_cmd_set_config(espi, ESPI_SLAVE_FLASH_CFG,
						   ESPI_ENABLE_FLASH_CHANNEL);
		if (ret)
			return ret;
	}

	return 0;
}

static void spacemit_espi_apply_controller_config(struct spacemit_espi *espi, u32 cfg)
{
	u32 val;
	u32 mask = ESPI_CRC_CHECK_EN | ESPI_ALERT_MODE_SEL |
		   ESPI_IO_MODE_SEL_MASK | ESPI_CLK_FREQ_SEL_MASK |
		   ESPI_PR_CHANNEL_ENABLE | ESPI_VW_CHANNEL_ENABLE |
		   ESPI_OOB_CHANNEL_ENABLE | ESPI_FLASH_CHANNEL_ENABLE;

	val = readl(espi->regs + ESPI_SLAVE0_CONFIG);
	val &= ~mask;

	if (cfg & ESPI_GEN_CRC_ENABLE)
		val |= ESPI_CRC_CHECK_EN;
	if (cfg & ESPI_GEN_ALERT_MODE_PIN)
		val |= ESPI_ALERT_MODE_SEL;

	val |= FIELD_PREP(ESPI_IO_MODE_SEL_MASK,
			  FIELD_GET(ESPI_GEN_IO_MODE_SEL_MASK, cfg));
	val |= FIELD_PREP(ESPI_CLK_FREQ_SEL_MASK,
			  FIELD_GET(ESPI_GEN_OP_FREQ_SEL_MASK, cfg));

	if (cfg & ESPI_GEN_PERI_CHAN_SUP)
		val |= ESPI_PR_CHANNEL_ENABLE;
	if (cfg & ESPI_GEN_VWIRE_CHAN_SUP)
		val |= ESPI_VW_CHANNEL_ENABLE;
	if (cfg & ESPI_GEN_OOB_CHAN_SUP)
		val |= ESPI_OOB_CHANNEL_ENABLE;
	if (cfg & ESPI_GEN_FLASH_CHAN_SUP)
		val |= ESPI_FLASH_CHANNEL_ENABLE;

	writel(val, espi->regs + ESPI_SLAVE0_CONFIG);
}

static void spacemit_espi_program_window(struct spacemit_espi *espi)
{
	u32 val;

	val = readl(espi->regs + ESPI_GLOBAL_CONTROL_0);
	val &= ~(ESPI_CONTROL_WATCHDOG_CNT_MASK | ESPI_MST_STOP_EN);
	val |= ESPI_CONTROL_WATCHDOG_EN;
	val |= FIELD_PREP(ESPI_CONTROL_WATCHDOG_CNT_MASK,
			  espi->watchdog_timeout);
	if (espi->auto_gating)
		val |= ESPI_MST_STOP_EN;
	writel(val, espi->regs + ESPI_GLOBAL_CONTROL_0);

	writel(lower_32_bits(espi->shm_phys),
	       espi->regs + ESPI_PR_BASE_ADDR_MEM0);
	writel(lower_32_bits(espi->io_phys),
	       espi->regs + ESPI_PR_BASE_ADDR_MEM1);
}

static int spacemit_espi_parse_properties(struct platform_device *pdev,
				  struct spacemit_espi *espi)
{
	struct device *dev = &pdev->dev;
	const char *str;
	u32 value;
	int ret;

	espi->op_freq_mhz = SPACEMIT_ESPI_DEFAULT_FREQ_MHZ;
	device_property_read_u32(dev, "operating-frequency", &espi->op_freq_mhz);

	espi->watchdog_timeout = SPACEMIT_ESPI_DEFAULT_WDT;
	device_property_read_u32(dev, "watchdog-timeout", &espi->watchdog_timeout);

	ret = device_property_read_u32(dev, "pr-mem-base-shm", &value);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing eSPI SHM PR base\n");
	espi->shm_phys = value;

	ret = device_property_read_u32(dev, "pr-mem-size-shm", &value);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing eSPI SHM PR size\n");
	espi->shm_size = value;

	ret = device_property_read_u32(dev, "pr-mem-base-io", &value);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing eSPI IO PR base\n");
	espi->io_phys = value;

	ret = device_property_read_u32(dev, "pr-mem-size-io", &value);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing eSPI IO PR size\n");
	espi->io_size = value;

	if (!espi->shm_size || !espi->io_size)
		return dev_err_probe(dev, -EINVAL,
				     "invalid eSPI PR window size\n");

	if (!device_property_read_string(dev, "io-mode", &str)) {
		if (!strcmp(str, "quad"))
			espi->io_mode = ESPI_GEN_IO_MODE_QUAD;
		else if (!strcmp(str, "dual"))
			espi->io_mode = ESPI_GEN_IO_MODE_DUAL;
		else
			espi->io_mode = ESPI_GEN_IO_MODE_SINGLE;
	} else {
		espi->io_mode = ESPI_GEN_IO_MODE_SINGLE;
	}

	if (!device_property_read_string(dev, "alert-mode", &str))
		espi->alert_pin_mode = !strcmp(str, "pin");
	else
		espi->alert_pin_mode = false;

	if (!device_property_read_string(dev, "alert-type", &str))
		espi->alert_open_drain = !strcmp(str, "open-drain");
	else
		espi->alert_open_drain = true;

	espi->crc_enable = spacemit_espi_property_enabled(dev, "crc-enable", true);
	espi->enable_peri = spacemit_espi_property_enabled(dev,
						"peripheral-channel-enable",
						true);
	espi->enable_vwire = spacemit_espi_property_enabled(dev,
						"vwire-channel-enable",
						true);
	espi->enable_oob = spacemit_espi_property_enabled(dev,
						"oob-channel-enable",
						true);
	espi->enable_flash = spacemit_espi_property_enabled(dev,
						"flash-channel-enable",
						true);
	espi->auto_gating = spacemit_espi_property_enabled(dev,
						"auto-gating-enable",
						true);

	return 0;
}

static int spacemit_espi_enable_clks(struct device *dev, struct spacemit_espi *espi)
{
	int ret;

	if (!espi->num_clks || espi->clocks_enabled)
		return 0;

	ret = clk_bulk_prepare_enable(espi->num_clks, espi->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}

	espi->clocks_enabled = true;
	return 0;
}

static void spacemit_espi_disable_clks(struct spacemit_espi *espi)
{
	if (!espi->num_clks || !espi->clocks_enabled)
		return;

	clk_bulk_disable_unprepare(espi->num_clks, espi->clks);
	espi->clocks_enabled = false;
}

static int spacemit_espi_init_locked(struct spacemit_espi *espi)
{
	u32 slave_caps = 0;
	u32 cfg;
	int ret;

	/*
	 * Clear the cached link state before starting a new recovery cycle so
	 * callers never observe a stale "ready" state after an early failure.
	 */
	espi->initialized = false;
	espi->slave_ready = false;
	espi->oob_rx_valid = false;
	espi->oob_rx_len = 0;
	espi->flash_rx_valid = false;
	espi->flash_rx_len = 0;

	if (has_acpi_companion(espi->dev)) {
		/*
		 * ACPI / UEFI handoff path.
		 *
		 * UEFI has already completed the full eSPI bring-up: pin-mux,
		 * clock/reset ungating, in-band reset, capability negotiation
		 * with the EC slave, and IO/SHM window programming.
		 * Re-doing any of that would send a second in-band reset to an
		 * already-running EC, disrupting VW state and ACPI OpRegion
		 * operation.
		 *
		 * Limit Linux-side init to what is genuinely required:
		 *   - re-arm the interrupt mask (UEFI may have left it in an
		 *     arbitrary state after ExitBootServices)
		 *   - clear any stale pending interrupts
		 *   - re-program the host-side window registers so the kernel's
		 *     parsed addresses are reflected in the controller
		 *   - set up VW mappings for the Linux VW state machine
		 *
		 * Trust the slave as ready; capability negotiation is not
		 * repeated.
		 */
		spacemit_espi_enable_irqs(espi);
		writel(ESPI_ALL_INT, espi->regs + ESPI_SLAVE0_INT_STS);
		spacemit_espi_program_window(espi);
		espi->slave_ready = true;
		espi->initialized = true;
		spacemit_espi_vw_map_s2m_sys_pch(espi);
		spacemit_espi_vw_seed_s2m_sys_shadow(espi);
		dev_dbg(espi->dev,
			"controller resumed from firmware, slave_ready=1\n");
		return 0;
	}

	/*
	 * OF / DT path: full hardware initialisation.
	 */
	ret = spacemit_espi_enable_clks(espi->dev, espi);
	if (ret)
		return ret;

	ret = reset_control_deassert(espi->resets);
	if (ret)
		return ret;

	if (espi->sclk && !IS_ERR(espi->sclk) && espi->op_freq_mhz) {
		ret = clk_set_rate(espi->sclk, espi->op_freq_mhz * 1000000UL);
		if (ret)
			dev_dbg(espi->dev, "failed to set sclk rate: %d\n", ret);
	}

	spacemit_espi_enable_irqs(espi);
	writel(ESPI_ALL_INT, espi->regs + ESPI_SLAVE0_INT_STS);

	spacemit_espi_reset_controller(espi);
	spacemit_espi_send_inband_reset(espi);

	ret = spacemit_espi_cmd_get_config(espi, ESPI_SLAVE_GEN_CFG, &slave_caps);
	if (ret) {
		cfg = spacemit_espi_build_master_only_config(espi);
		espi->slave_ready = false;
		dev_warn(espi->dev, "slave capability negotiation failed: %d\n", ret);
	} else {
		cfg = spacemit_espi_build_negotiated_config(espi, slave_caps);
		ret = spacemit_espi_configure_channels(espi, cfg);
		if (ret) {
			dev_warn(espi->dev, "channel configuration failed: %d\n", ret);
			cfg = spacemit_espi_build_master_only_config(espi);
			espi->slave_ready = false;
		} else {
			ret = spacemit_espi_cmd_set_config(espi, ESPI_SLAVE_GEN_CFG, cfg);
			if (ret) {
				dev_warn(espi->dev, "general configuration failed: %d\n", ret);
				cfg = spacemit_espi_build_master_only_config(espi);
				espi->slave_ready = false;
			} else {
				espi->slave_ready = true;
			}
		}
	}

	spacemit_espi_apply_controller_config(espi, cfg);
	spacemit_espi_program_window(espi);
	espi->initialized = true;
	spacemit_espi_vw_map_s2m_sys_pch(espi);
	spacemit_espi_vw_seed_s2m_sys_shadow(espi);

	dev_dbg(espi->dev, "controller ready, slave_ready=%d master_cap=0x%08x\n",
		espi->slave_ready,
		readl(espi->regs + ESPI_MASTER_CAP));

	return 0;
}

int spacemit_k3_espi_recover(struct device *dev)
{
	struct spacemit_espi *espi;
	int ret;

	if (!dev)
		return -EINVAL;

	espi = dev_get_drvdata(dev);
	if (!espi)
		return -ENODEV;

	spacemit_espi_vw_stop_s2m_sys_poll(espi);

	mutex_lock(&espi->lock);
	ret = spacemit_espi_init_locked(espi);
	mutex_unlock(&espi->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_k3_espi_recover);

static int spacemit_espi_request_irq(struct platform_device *pdev,
				     struct spacemit_espi *espi,
				     unsigned int index, const char *name,
				     int *irq_store)
{
	struct device *dev = &pdev->dev;
	int irq;
	int ret;

	irq = platform_get_irq_optional(pdev, index);
	*irq_store = irq;

	if (irq >= 0) {
		ret = devm_request_irq(dev, irq, spacemit_espi_irq, 0,
				       dev_name(dev), espi);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request %s irq\n",
					     name);

		dev_info(dev,
			 "[eSPI][Host][INTR] registered %s linux_irq=%d\n",
			 name, irq);
		return 0;
	}

	if (irq == -ENXIO || irq == -ENODEV || irq == -EINVAL) {
		if (!strcmp(name, "main"))
			dev_warn(dev,
				 "[eSPI][Host][INTR] no %s irq resource\n",
				 name);
		else
			dev_info(dev,
				 "[eSPI][Host][INTR] no %s irq resource\n",
				 name);
		return 0;
	}

	return dev_err_probe(dev, irq, "failed to get %s irq\n", name);
}

/*
 * logic_pio callbacks — dispatch inb()/outb() from the ACPI EC driver
 * (and other consumers) into the eSPI IO window aperture.
 */
static u32 spacemit_espi_pio_in(void *hostdata, unsigned long port,
				size_t dwidth)
{
	struct spacemit_espi *espi = hostdata;
	unsigned long off = port - espi->io_pio_start;

	if (WARN_ON_ONCE(off >= espi->io_size))
		return (u32)~0;

	switch (dwidth) {
	case 1: return ioread8(espi->io_base + off);
	case 2: return ioread16(espi->io_base + off);
	default: return ioread32(espi->io_base + off);
	}
}

static void spacemit_espi_pio_out(void *hostdata, unsigned long port,
				  u32 value, size_t dwidth)
{
	struct spacemit_espi *espi = hostdata;
	unsigned long off = port - espi->io_pio_start;

	if (WARN_ON_ONCE(off >= espi->io_size))
		return;

	switch (dwidth) {
	case 1: iowrite8(value,  espi->io_base + off); break;
	case 2: iowrite16(value, espi->io_base + off); break;
	default: iowrite32(value, espi->io_base + off); break;
	}
}

static const struct logic_pio_host_ops spacemit_espi_pio_ops = {
	.in  = spacemit_espi_pio_in,
	.out = spacemit_espi_pio_out,
};

/*
 * Register the eSPI host IO window as a logic_pio INDIRECT range so that
 * inb()/outb() calls (e.g. from the ACPI EC driver for ports 0x62/0x66)
 * are dispatched into the eSPI IO aperture.
 */
static int spacemit_espi_register_pio(struct spacemit_espi *espi)
{
	struct logic_pio_hwaddr *range;
	int ret;

	range = devm_kzalloc(espi->dev, sizeof(*range), GFP_KERNEL);
	if (!range)
		return -ENOMEM;

	range->fwnode  = dev_fwnode(espi->dev);
	range->flags   = LOGIC_PIO_INDIRECT;
	range->size    = PIO_INDIRECT_SIZE;
	range->hw_start = 0;
	range->hostdata = espi;
	range->ops     = &spacemit_espi_pio_ops;

	ret = logic_pio_register_range(range);
	if (ret == -EEXIST) {
		/* A range covering this fwnode already exists (e.g. reprobe).
		 * Use the existing entry so io_start is valid. */
		range = find_io_range_by_fwnode(dev_fwnode(espi->dev));
		if (!range)
			return -ENODEV;
	} else if (ret) {
		return ret;
	}

	espi->io_range    = range;
	espi->io_pio_start = range->io_start;
	return 0;
}

#ifdef CONFIG_ACPI
static int spacemit_espi_acpi_add_child(struct acpi_device *child, void *data)
{
	struct device *hostdev = data;
	struct logic_pio_hwaddr *range;
	LIST_HEAD(resource_list);
	struct resource *resources;
	struct platform_device *pdev;
	struct resource_entry *rentry;
	int count, i, ret;

	/*
	 * Skip PNP0C09 (ACPI EC): the ACPI EC driver enumerates and claims
	 * this device directly via acpi_bus_scan(); registering a duplicate
	 * platform_device would cause a probe conflict.
	 */
	if (!strcmp(acpi_device_hid(child), "PNP0C09"))
		return 0;

	dev_info(hostdev, "enumerating ACPI child %s\n",
		 acpi_device_hid(child));

	range = find_io_range_by_fwnode(acpi_fwnode_handle(ACPI_COMPANION(hostdev)));
	if (!range)
		return -ENODEV;

	count = acpi_dev_get_resources(child, &resource_list, NULL, NULL);
	if (count <= 0)
		return count ? count : -EIO;

	resources = devm_kcalloc(hostdev, count, sizeof(*resources), GFP_KERNEL);
	if (!resources) {
		acpi_dev_free_resource_list(&resource_list);
		return -ENOMEM;
	}

	count = 0;
	list_for_each_entry(rentry, &resource_list, node)
		resources[count++] = *rentry->res;
	acpi_dev_free_resource_list(&resource_list);

	/* Translate IO ports from hw addresses to logic_pio logical addresses. */
	for (i = 0; i < count; i++) {
		unsigned long sys_port;
		resource_size_t len;

		if (!(resources[i].flags & IORESOURCE_IO))
			continue;

		len = resource_size(&resources[i]);
		sys_port = logic_pio_trans_hwaddr(
				acpi_fwnode_handle(ACPI_COMPANION(hostdev)),
				resources[i].start, len);
		if (sys_port == ~0UL) {
			dev_err(hostdev, "IO xlat failed for %pR\n",
				&resources[i]);
			return -EFAULT;
		}
		resources[i].start = sys_port;
		resources[i].end   = sys_port + len - 1;
	}

	/*
	 * Set the ACPI companion BEFORE platform_device_add(): device_add()
	 * immediately triggers bus matching, and without a companion the
	 * ACPI HID is not visible to the bus, so the child driver never probes.
	 */
	pdev = platform_device_alloc(acpi_device_hid(child), PLATFORM_DEVID_AUTO);
	if (!pdev)
		return -ENOMEM;

	pdev->dev.parent = hostdev;

	ret = platform_device_add_resources(pdev, resources, count);
	if (ret) {
		dev_err(hostdev, "failed to add resources for %s: %d\n",
			acpi_device_hid(child), ret);
		platform_device_put(pdev);
		return ret;
	}

	ACPI_COMPANION_SET(&pdev->dev, child);

	ret = platform_device_add(pdev);
	if (ret) {
		dev_err(hostdev, "failed to register child %s: %d\n",
			acpi_device_hid(child), ret);
		platform_device_put(pdev);
		return ret;
	}

	acpi_device_set_enumerated(child);
	return 0;
}

static int spacemit_espi_acpi_probe(struct device *dev)
{
	return acpi_dev_for_each_child(ACPI_COMPANION(dev),
				       spacemit_espi_acpi_add_child, dev);
}
#else
static inline int spacemit_espi_acpi_probe(struct device *dev) { return 0; }
#endif

static int spacemit_espi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spacemit_espi *espi;
	struct resource *res;
	int ret;

	espi = devm_kzalloc(dev, sizeof(*espi), GFP_KERNEL);
	if (!espi)
		return -ENOMEM;

	espi->dev = dev;
	espi->irq = -ENXIO;
	espi->vw_irq = -ENXIO;
	espi->vw_status_view = SPACEMIT_ESPI_VW_VIEW_ALL;
	espi->io_acpi_data_port = SPACEMIT_ESPI_IO_ACPI_DATA_PORT_DEFAULT;
	espi->io_acpi_cmd_port = SPACEMIT_ESPI_IO_ACPI_CMD_PORT_DEFAULT;
	espi->io_kbc_data_port = SPACEMIT_ESPI_IO_KBC_DATA_PORT_DEFAULT;
	espi->io_kbc_cmd_port = SPACEMIT_ESPI_IO_KBC_CMD_PORT_DEFAULT;
	mutex_init(&espi->lock);
	spin_lock_init(&espi->s2m_sys_lock);
	raw_spin_lock_init(&espi->vw_irq_lock);
	RAW_INIT_NOTIFIER_HEAD(&espi->sci_notifier);
	INIT_DELAYED_WORK(&espi->s2m_sys_poll_work,
			  spacemit_espi_s2m_sys_poll_work);

	espi->num_clks = devm_clk_bulk_get_all(dev, &espi->clks);
	if (espi->num_clks < 0)
		return dev_err_probe(dev, espi->num_clks,
				     "failed to get clocks\n");

	espi->sclk = devm_clk_get_optional(dev, "sclk");
	if (IS_ERR(espi->sclk))
		return dev_err_probe(dev, PTR_ERR(espi->sclk),
				     "failed to get sclk\n");

	espi->resets = devm_reset_control_array_get_optional_exclusive(dev);
	if (IS_ERR(espi->resets))
		return dev_err_probe(dev, PTR_ERR(espi->resets),
				     "failed to get resets\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	espi->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(espi->regs))
		return PTR_ERR(espi->regs);

	ret = spacemit_espi_parse_properties(pdev, espi);
	if (ret)
		return ret;

	espi->shm_base = devm_ioremap(dev, espi->shm_phys, espi->shm_size);
	if (!espi->shm_base)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to map eSPI SHM window %pa size=0x%zx\n",
				     &espi->shm_phys, (size_t)espi->shm_size);

	espi->io_base = devm_ioremap(dev, espi->io_phys, espi->io_size);
	if (!espi->io_base)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to map eSPI IO window %pa size=0x%zx\n",
				     &espi->io_phys, (size_t)espi->io_size);

	if (has_acpi_companion(dev)) {
		ret = spacemit_espi_register_pio(espi);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register logic PIO range\n");
	}

	espi->vw_irq_domain = irq_domain_create_linear(dev_fwnode(dev),
						       ESPI_VWIRE_IRQ_COUNT,
						       &spacemit_espi_vw_domain_ops,
						       espi);
	if (!espi->vw_irq_domain)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to create VW IRQ domain\n");

	platform_set_drvdata(pdev, espi);

	if (!has_acpi_companion(dev)) {
		/*
		 * OF / DT path: clocks and resets are managed by the framework.
		 * Enable them here before calling recover() which performs the
		 * full hardware initialisation sequence.
		 */
		ret = spacemit_espi_enable_clks(dev, espi);
		if (ret)
			goto err_remove_domain;

		ret = reset_control_deassert(espi->resets);
		if (ret) {
			dev_err_probe(dev, ret, "failed to deassert resets\n");
			goto err_disable_clks;
		}
	}

	/*
	 * On the ACPI path this calls the lightweight UEFI-handoff init;
	 * on the OF path this performs full reset + capability negotiation.
	 */
	ret = spacemit_k3_espi_recover(dev);
	if (ret)
		dev_warn(dev, "controller init failed, keeping bootloader state: %d\n",
			 ret);

	ret = spacemit_espi_request_irq(pdev, espi, 0, "main", &espi->irq);
	if (ret)
		goto err_assert_resets;

	ret = spacemit_espi_request_irq(pdev, espi, 1, "vw", &espi->vw_irq);
	if (ret)
		goto err_assert_resets;

	if (dev->of_node) {
		ret = devm_of_platform_populate(dev);
		if (ret) {
			dev_err_probe(dev, ret, "failed to populate child devices\n");
			goto err_assert_resets;
		}
	}

	if (has_acpi_companion(dev)) {
		ret = spacemit_espi_acpi_probe(dev);
		if (ret) {
			dev_err_probe(dev, ret, "failed to probe ACPI children\n");
			goto err_assert_resets;
		}
	}

	return 0;

err_assert_resets:
	reset_control_assert(espi->resets);
err_disable_clks:
	spacemit_espi_disable_clks(espi);
err_remove_domain:
	if (espi->vw_irq_domain) {
		irq_domain_remove(espi->vw_irq_domain);
		espi->vw_irq_domain = NULL;
	}
	return ret;
}

static void spacemit_espi_remove(struct platform_device *pdev)
{
	struct spacemit_espi *espi = platform_get_drvdata(pdev);
	int i;

	spacemit_espi_vw_stop_s2m_sys_poll(espi);
	if (espi->io_range)
		logic_pio_unregister_range(espi->io_range);
	if (espi->vw_irq_domain) {
		for (i = 0; i < ESPI_VWIRE_IRQ_COUNT; i++) {
			unsigned int virq = irq_find_mapping(espi->vw_irq_domain, i);

			if (virq)
				irq_dispose_mapping(virq);
		}
		irq_domain_remove(espi->vw_irq_domain);
		espi->vw_irq_domain = NULL;
	}
	reset_control_assert(espi->resets);
	spacemit_espi_disable_clks(espi);
}

/**
 * spacemit_k3_espi_get_vw_irq - Map a VW SERIRQ hardware line to a Linux IRQ.
 * @espi_dev: The eSPI host platform_device's &struct device.
 * @hw_irq:   VW IRQ hardware number (SERIRQ 0-23; 1 = KBC OBF, 12 = AUX).
 *
 * Returns a valid Linux IRQ number (>= 1) or a negative error code.
 * The mapping is created on first call and cached; idempotent thereafter.
 */
int spacemit_k3_espi_get_vw_irq(struct device *espi_dev, unsigned int hw_irq)
{
	struct spacemit_espi *espi = dev_get_drvdata(espi_dev);
	int virq;

	if (!espi)
		return -ENODEV;
	if (!espi->vw_irq_domain)
		return -EPROBE_DEFER;
	if (hw_irq >= ESPI_VWIRE_IRQ_COUNT)
		return -EINVAL;

	virq = irq_create_mapping(espi->vw_irq_domain, hw_irq);
	return virq > 0 ? virq : -ENXIO;
}
EXPORT_SYMBOL_GPL(spacemit_k3_espi_get_vw_irq);

/**
 * spacemit_k3_espi_register_sci_notifier - Register a callback for EC SCI events.
 * @espi_dev: The eSPI host platform_device's &struct device.
 * @nb:       Notifier block. May be called in either hardirq context (from the
 *            VW ISR) or process context (from the s2m poll work). Callbacks
 *            must not sleep and must be safe to invoke from either context.
 *
 * The notifier is called whenever the EC SCI virtual wire transitions to
 * asserted (active-low: ESPI_RXVW_SCI_BIT goes 0 in RXVW register).
 */
int spacemit_k3_espi_register_sci_notifier(struct device *espi_dev,
					   struct notifier_block *nb)
{
	struct spacemit_espi *espi = dev_get_drvdata(espi_dev);
	unsigned long flags;
	int ret;

	if (!espi)
		return -ENODEV;
	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	ret = raw_notifier_chain_register(&espi->sci_notifier, nb);
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_k3_espi_register_sci_notifier);

/**
 * spacemit_k3_espi_unregister_sci_notifier - Remove a previously registered SCI notifier.
 */
int spacemit_k3_espi_unregister_sci_notifier(struct device *espi_dev,
					     struct notifier_block *nb)
{
	struct spacemit_espi *espi = dev_get_drvdata(espi_dev);
	unsigned long flags;
	int ret;

	if (!espi)
		return -ENODEV;
	spin_lock_irqsave(&espi->s2m_sys_lock, flags);
	ret = raw_notifier_chain_unregister(&espi->sci_notifier, nb);
	spin_unlock_irqrestore(&espi->s2m_sys_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_k3_espi_unregister_sci_notifier);

#ifdef CONFIG_PM_SLEEP
static int spacemit_espi_suspend_noirq(struct device *dev)
{
	struct spacemit_espi *espi = dev_get_drvdata(dev);

	spacemit_espi_vw_stop_s2m_sys_poll(espi);
	spacemit_espi_disable_clks(espi);
	return 0;
}

static int spacemit_espi_resume_noirq(struct device *dev)
{
	return spacemit_k3_espi_recover(dev);
}
#endif

static const struct dev_pm_ops spacemit_espi_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(spacemit_espi_suspend_noirq,
				      spacemit_espi_resume_noirq)
};

static const struct of_device_id spacemit_espi_of_match[] = {
	{ .compatible = "spacemit,k3-espi" },
	{}
};
MODULE_DEVICE_TABLE(of, spacemit_espi_of_match);

#ifdef CONFIG_ACPI
static const struct acpi_device_id spacemit_espi_acpi_match[] = {
	{ "SPMT0010" },
	{}
};
MODULE_DEVICE_TABLE(acpi, spacemit_espi_acpi_match);
#endif

static struct platform_driver spacemit_espi_driver = {
	.probe  = spacemit_espi_probe,
	.remove = spacemit_espi_remove,
	.driver = {
		.name             = "spacemit-k3-espi",
		.of_match_table   = spacemit_espi_of_match,
		.acpi_match_table = ACPI_PTR(spacemit_espi_acpi_match),
		.pm               = pm_ptr(&spacemit_espi_pm_ops),
	},
};
module_platform_driver(spacemit_espi_driver);

MODULE_DESCRIPTION("SpacemiT K3 eSPI controller driver");
MODULE_LICENSE("GPL");
