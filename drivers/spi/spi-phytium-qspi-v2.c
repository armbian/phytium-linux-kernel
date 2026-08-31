// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium Quad SPI controller driver.
 *
 * Copyright (c) 2022-2023, Phytium Technology Co., Ltd.
 */

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pm_runtime.h>

#include <linux/spi/spi-mem.h>
#include <linux/mtd/spi-nor.h>

#define DRIVER_VERSION	"1.0.0"

#define  QSPI_FLASH_CAP_NUM_SHIFT	3
#define  QSPI_FLASH_CAP_NUM_MASK	(0x3 << QSPI_FLASH_CAP_NUM_SHIFT)
#define  QSPI_FLASH_CAP_CAP_SHIFT	0
#define  QSPI_FLASH_CAP_CAP_MASK	(0x7 << QSPI_FLASH_CAP_CAP_SHIFT)

#define  QSPI_RD_CFG_RD_CMD_SHIFT	24
#define  QSPI_RD_CFG_RD_CMD_MASK	(0xff << QSPI_RD_CFG_RD_CMD_SHIFT)
#define  QSPI_RD_CFG_RD_THROUGH_SHIFT	23
#define  QSPI_RD_CFG_RD_THROUGH_MASK	(0x1 << QSPI_RD_CFG_RD_THROUGH_SHIFT)
#define  QSPI_RD_CFG_RD_TRANSFER_SHIFT	20
#define  QSPI_RD_CFG_RD_TRANSFER_MASK	(0x7 << QSPI_RD_CFG_RD_TRANSFER_SHIFT)
#define  QSPI_RD_CFG_RD_ADDR_SEL_SHIFT	19
#define  QSPI_RD_CFG_RD_ADDR_SEL_MASK	(0x1 << QSPI_RD_CFG_RD_ADDR_SEL_SHIFT)
#define  QSPI_RD_CFG_RD_LATENCY_SHIFT	18
#define  QSPI_RD_CFG_RD_LATENCY_MASK	(0x1 << QSPI_RD_CFG_RD_LATENCY_SHIFT)
#define  QSPI_RD_CFG_MODE_BYTE_SHIFT	17
#define  QSPI_RD_CFG_MODE_BYTE_MASK	(0x1 << QSPI_RD_CFG_MODE_BYTE_SHIFT)
#define  QSPI_RD_CFG_CMD_SIGN_SHIFT	9
#define  QSPI_RD_CFG_CMD_SIGN_MASK	(0xff << QSPI_RD_CFG_CMD_SIGN_SHIFT)
#define  QSPI_RD_CFG_DUMMY_SHIFT	4
#define  QSPI_RD_CFG_DUMMY_MASK		(0x1f << QSPI_RD_CFG_DUMMY_SHIFT)
#define  QSPI_RD_CFG_D_BUFFER_SHIFT	3
#define  QSPI_RD_CFG_D_BUFFER_MASK	(0x1 << QSPI_RD_CFG_D_BUFFER_SHIFT)
#define  QSPI_RD_CFG_RD_SCK_SEL_SHIFT	0
#define  QSPI_RD_CFG_RD_SCK_SEL_MASK	(0x7 << QSPI_RD_CFG_RD_SCK_SEL_SHIFT)

#define  QSPI_WR_CFG_WR_CMD_SHIFT	24
#define  QSPI_WR_CFG_WR_CMD_MASK	(0xff << QSPI_WR_CFG_WR_CMD_SHIFT)
#define  QSPI_WR_CFG_WR_WAIT_SHIFT	9
#define  QSPI_WR_CFG_WR_WAIT_MASK	(0x01 << QSPI_WR_CFG_WR_WAIT_SHIFT)
#define  QSPI_WR_CFG_WR_THROUGH_SHIFT	8
#define  QSPI_WR_CFG_WR_THROUGH_MASK	(0x01 << QSPI_WR_CFG_WR_THROUGH_SHIFT)
#define  QSPI_WR_CFG_WR_TRANSFER_SHIFT	5
#define  QSPI_WR_CFG_WR_TRANSFER_MASK	(0X7 << QSPI_WR_CFG_WR_TRANSFER_SHIFT)
#define  QSPI_WR_CFG_WR_ADDR_SEL_SHIFT	4
#define  QSPI_WR_CFG_WR_ADDR_SEL_MASK	(0x1 << QSPI_WR_CFG_WR_ADDR_SEL_SHIFT)
#define  QSPI_WR_CFG_WR_MODE_SHIFT	3
#define  QSPI_WR_CFG_WR_MODE_MASK	(0x1 << QSPI_WR_CFG_WR_MODE_SHIFT)
#define  QSPI_WR_CFG_WR_SCK_SEL_SHIFT	0
#define  QSPI_WR_CFG_WR_SCK_SEL_MASK	(0x7 << QSPI_WR_CFG_WR_SCK_SEL_SHIFT)

#define  QSPI_FLUSH_EN			(0x1 << 0)

#define  QSPI_CMD_PORT_CMD_SHIFT	24
#define  QSPI_CMD_PORT_CMD_MASK		(0xff << QSPI_CMD_PORT_CMD_SHIFT)
#define  QSPI_CMD_PORT_REG_CONSTANT	23
#define  QSPI_CMD_PORT_WAIT_SHIFT	22
#define  QSPI_CMD_PORT_WAIT_MASK	(0x1 << QSPI_CMD_PORT_WAIT_SHIFT)
#define  QSPI_CMD_PORT_THROUGH_SHIFT	21
#define  QSPI_CMD_PORT_THROUGH_MASK	(0x1 << QSPI_CMD_PORT_THROUGH_SHIFT)
#define  QSPI_CMD_PORT_CS_SHIFT		19
#define  QSPI_CMD_PORT_CS_MASK		(0x3 << QSPI_CMD_PORT_CS_SHIFT)
#define  QSPI_CMD_PORT_TRANSFER_SHIFT	16
#define  QSPI_CMD_PORT_TRANSFER_MASK	(0x7 << QSPI_CMD_PORT_TRANSFER_SHIFT)
#define  QSPI_CMD_PORT_CMD_ADDR_SHIFT	15
#define  QSPI_CMD_PORT_CMD_ADDR_MASK	(0x1 << QSPI_CMD_PORT_CMD_ADDR_SHIFT)
#define  QSPI_CMD_PORT_LATENCY_SHIFT	14
#define  QSPI_CMD_PORT_LATENCY_MASK	(0x1 << QSPI_CMD_PORT_LATENCY_SHIFT)
#define  QSPI_CMD_PORT_DATA_XFER_SHIFT	13
#define  QSPI_CMD_PORT_DATA_XFER_MASK	(0x1 << QSPI_CMD_PORT_DATA_XFER_SHIFT)
#define  QSPI_CMD_PORT_ADDR_SEL_SHIFT	12
#define  QSPI_CMD_PORT_ADDR_SEL_MASK	(0x1 << QSPI_CMD_PORT_ADDR_SEL_SHIFT)
#define  QSPI_CMD_PORT_DUMMY_SHIFT	7
#define  QSPI_CMD_PORT_DUMMY_MASK	(0x1f << QSPI_CMD_PORT_DUMMY_SHIFT)
#define  QSPI_CMD_PORT_P_BUFFER_SHIFT	6
#define  QSPI_CMD_PORT_P_BUFFER_MASK	(0x1 << QSPI_CMD_PORT_P_BUFFER_SHIFT)
#define  QSPI_CMD_PORT_RW_NUM_SHIFT	3
#define  QSPI_CMD_PORT_RW_NUM_MASK	(0x7 << QSPI_CMD_PORT_RW_NUM_SHIFT)
#define  QSPI_CMD_PORT_SCK_SEL_SHIFT	0
#define  QSPI_CMD_PORT_SCK_SEL_MASK	(0x7 << QSPI_CMD_PORT_SCK_SEL_SHIFT)

#define  QSPI_FUN_SET_HOLD_SHIFT	24
#define  QSPI_FUN_SET_HOLD_MASK		(0xff << QSPI_FUN_SET_HOLD_SHIFT)
#define  QSPI_FUN_SET_SETUP_SHIFT	16
#define  QSPI_FUN_SET_SETUP_MASK	(0xff << QSPI_FUN_SET_SETUP_SHIFT)
#define  QSPI_FUN_SET_DELAY_SHIFT	0
#define  QSPI_FUN_SET_DELAY_MASK	(0xffff << QSPI_FUN_SET_DELAY_SHIFT)

#define  QSPI_WIP_W_CMD_SHIFT		24
#define  QSPI_WIP_W_CMD_MASK		(0xff << QSPI_WIP_W_CMD_SHIFT)
#define  QSPI_WIP_W_TRANSFER_SHIFT	3
#define  QSPI_WIP_W_TRANSFER_MASK	(0x3 << QSPI_WIP_W_TRANSFER_SHIFT)
#define  QSPI_WIP_W_SCK_SEL_SHIFT	0
#define  QSPI_WIP_W_SCK_SEL_MASK	(0x7 << QSPI_WIP_W_SCK_SEL_SHIFT)

#define  QSPI_WP_EN_SHIFT		17
#define  QSPI_WP_EN_MASK		(0x1 << QSPI_WP_EN_SHIFT)
#define  QSPI_WP_IO2_SHIFT		16
#define  QSPI_WP_IO2_MASK		(0x1 << QSPI_WP_IO2_SHIFT)
#define  QSPI_WP_HOLD_SHIFT		8
#define  QSPI_WP_HOLD_MASK		(0xff << QSPI_WP_HOLD_SHIFT)
#define  QSPI_WP_SETUP_SHIFT		0
#define  QSPI_WP_SETUP_MASK		(0xff << QSPI_WP_SETUP_SHIFT)

#define PHYTIUM_QSPI_MAX_NORCHIP	4
#define PHYTIUM_QSPI_MAX_MMAP_SZ	(SZ_256M * PHYTIUM_QSPI_MAX_NORCHIP)
#define PHYTIUM_QSPI_MAX_XFER_SZ	8
#define PHYTIUM_QSPI_DEFAULT_SCK_SEL	5

#define XFER_PROTO_1_1_1		0x0
#define XFER_PROTO_1_1_2		0x1
#define XFER_PROTO_1_1_4		0x2
#define XFER_PROTO_1_2_2		0x3
#define XFER_PROTO_1_4_4		0x4
#define XFER_PROTO_2_2_2		0x5
#define XFER_PROTO_4_4_4		0x6

#define RV_STATUS1_ERR_QSPI_QUEUE 1
#define RV_STATUS1_ERR_QSPI_PARA 2
#define RV_STATUS1_ERR_QSPI_TIMEOUT 3
#define RV_STATUS1_ERR_QSPI_SECURE 4
#define RV_STATUS1_ERR_QSPI_LOCK 5
#define RV_STATUS1_ERR_QSPI_DMATXCHAN 6


#define QSPI_REGFILE_AP2RV_INTR_STATE	(0x24)
#define QSPI_REGFILE_RV2AP_INTR_STATE	(0x2c)
#define QSPI_REGFILE_RV2AP_INT_CLEAN	(0x74)

#define QSPI_DEFAULT_CLK		500000000

#define QSPI_FIFO_SIZE			256
#define QSPI_INDIR_BUFFER_SIZE		256
#define QSPI_DMA_LEN                    256

struct phyt_msg {
	u8 reserved;
	u8 seq;
	u8 cmd_type;
	u8 cmd_subid;
	u16 len;
	u8 status1;
	u8 status0;
	u8 data[56];
};

enum phyt_msg_cmd {
	PHYT_MSG_CMD_DEFAULT = 0,
	PHYT_MSG_CMD_SET,
	PHYT_MSG_CMD_GET,
	PHYT_MSG_CMD_DATA,
	PHYT_MSG_CMD_REPORT,
	PHYT_SYS_PROTOCOL = 0x10,
};

enum phyt_msg_cmd_set_subid {
	PHYT_MSG_CMD_SET_CAPACITY = 0,
	PHYT_MSG_CMD_SET_CMDPORT,
	PHYT_MSG_CMD_SET_WIP,
};

enum phyt_msg_subid {
	PHYT_MSG_CMD_DATA_DIRECT_TX = 0,
	PHYT_MSG_CMD_DATA_INDIRECT_TX,
	PHYT_MSG_CMD_DATA_DIRECT_RX,
	PHYT_MSG_CMD_DATA_INDIRECT_RX,
	PHYT_MSG_CMD_DATA_ERASE,
	PHYT_MSG_CMD_DATA_DMA_TX,
};

struct phytium_qspi_flash {
	u32 cs;
	u32 clk_div;

	void __iomem *base;
	resource_size_t size;
	struct spi_device *spi;
};

struct phytium_qspi {
	struct device *dev;
	struct spi_controller *ctrl;
	char name[16];

	void __iomem *io_base;
	void __iomem *mm_base;
	void __iomem *regfile;
	void __iomem *shmem;
	resource_size_t mm_size;
	resource_size_t used_size;

	int irq;
	struct completion cmd_completion;
	struct phyt_msg *msg;

	struct clk *clk;
	u32 clk_rate;

	struct phytium_qspi_flash flash[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 fnum;
	bool nodirmap;

	u8 read_opcode[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 program_opcode[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 addr_width[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 read_transfer[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 pp_transfer[PHYTIUM_QSPI_MAX_NORCHIP];
	u8 read_dummy[PHYTIUM_QSPI_MAX_NORCHIP];

	u32 wr_cfg_reg[PHYTIUM_QSPI_MAX_NORCHIP];
	u32 rd_cfg_reg[PHYTIUM_QSPI_MAX_NORCHIP];
	u32 flash_cap;
};

void *memcpy_byte(void *_dest, const void *_src, size_t sz)
{
	while (sz >= 8) {
		*(u64 *)_dest = *(u64 *)_src;
		_dest += 8;
		_src += 8;
		sz -= 8;
	}

	while (sz) {
		*(u8 *)_dest = *(u8 *)_src;
		_dest++;
		_src++;
		sz--;
	}

	return _dest;
}

static int phytium_qspi_v2_print_status(struct phytium_qspi *qspi, u8 status0,
		u8 status1)
{
	if (status1 == 0)
		return 0;

	printk(KERN_ERR "ap->rv failed status1 = %d \n", status1);
	return -1;
}

static int phytium_qspi_v2_check_result(struct phytium_qspi *qspi)
{
	int status;
	unsigned long long ms = 3000000;
	struct phyt_msg *msg = (struct phyt_msg *)qspi->shmem;

	do {
		ms = 3000000;
		reinit_completion(&qspi->cmd_completion);

		writel_relaxed(0x10, qspi->regfile + QSPI_REGFILE_AP2RV_INTR_STATE);
		ms = wait_for_completion_interruptible_timeout(&qspi->cmd_completion, msecs_to_jiffies(ms));

		if (ms == 0) {
			dev_err(qspi->dev, "wait rv cmd completion timeout failed.\n");
			return -1;
		}

		status = phytium_qspi_v2_print_status(qspi, msg->status0, msg->status1);
		if((status == 0) || (msg->status1 != RV_STATUS1_ERR_QSPI_LOCK))
			return status;
	}while(1);

	return phytium_qspi_v2_print_status(qspi, msg->status0, msg->status1);
}

static bool phytium_qspi_v2_check_buswidth(u8 width)
{
	switch (width) {
	case 1:
	case 2:
	case 4:
		return 0;
	}

	return -EOPNOTSUPP;
}

static uint phytium_spi_v2_nor_clac_clk_div(int div)
{
	uint clk_div = 0;

	if (div <= 2)
		clk_div = 1;
	else if (div <= 4)
		clk_div = 2;
	else if (div <= 8)
		clk_div = 3;
	else if (div <= 16)
		clk_div = 4;
	else if (div <= 32)
		clk_div = 5;
	else if (div <= 64)
		clk_div = 6;
	else if (div <= 128)
		clk_div = 7;
	else
		clk_div = 65535;

	return clk_div;
}

static int phytium_spi_v2_nor_protocol_encode(const struct spi_mem_op *op, u32 *code)
{
	int ret = 0;

	if (op->cmd.buswidth == 1 &&
	    op->addr.buswidth == 1 &&
	    op->data.buswidth == 1)
		*code = XFER_PROTO_1_1_1;
	else if (op->cmd.buswidth == 1 &&
		 op->addr.buswidth == 1 &&
		 op->data.buswidth == 2)
		*code = XFER_PROTO_1_1_2;
	else if (op->cmd.buswidth == 1 &&
		 op->addr.buswidth == 1 &&
		 op->data.buswidth == 4)
		*code = XFER_PROTO_1_1_4;
	else if (op->cmd.buswidth == 1 &&
		 op->addr.buswidth == 2 &&
		 op->data.buswidth == 2)
		*code = XFER_PROTO_1_2_2;
	else if (op->cmd.buswidth == 1 &&
		 op->addr.buswidth == 4 &&
		 op->data.buswidth == 4)
		*code = XFER_PROTO_1_4_4;
	else if (op->cmd.buswidth == 2 &&
		 op->addr.buswidth == 2 &&
		 op->data.buswidth == 2)
		*code = XFER_PROTO_2_2_2;
	else if (op->cmd.buswidth == 4 &&
		 op->addr.buswidth == 4 &&
		 op->data.buswidth == 4)
		*code = XFER_PROTO_4_4_4;
	else
		*code = XFER_PROTO_1_1_1;

	return ret;
}

static int phytium_qspi_v2_flash_capacity_encode(u32 size, u32 *cap)
{
	int ret = 0;

	switch (size) {
	case SZ_4M:
		*cap = 0x0;
		break;
	case SZ_8M:
		*cap = 0x1;
		break;
	case SZ_16M:
		*cap = 0x2;
		break;
	case SZ_32M:
		*cap = 0x3;
		break;
	case SZ_64M:
		*cap = 0x4;
		break;
	case SZ_128M:
		*cap = 0x5;
		break;
	case SZ_256M:
		*cap = 0x6;
		break;
	case SZ_512M:
		*cap = 0x7;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int phytium_qspi_v2_adjust_op_size(struct spi_mem *mem,
					  struct spi_mem_op *op)
{
	if (op->data.nbytes > PHYTIUM_QSPI_MAX_XFER_SZ)
		op->data.nbytes = PHYTIUM_QSPI_MAX_XFER_SZ;

	return 0;
}

static bool phytium_qspi_v2_supports_op(struct spi_mem *mem,
				     const struct spi_mem_op *op)
{
	int ret;

	ret = phytium_qspi_v2_check_buswidth(op->cmd.buswidth);

	if (op->addr.nbytes)
		ret |= phytium_qspi_v2_check_buswidth(op->addr.buswidth);

	if (op->dummy.nbytes)
		ret |= phytium_qspi_v2_check_buswidth(op->dummy.buswidth);

	if (op->data.nbytes)
		ret |= phytium_qspi_v2_check_buswidth(op->data.buswidth);

	if (ret)
		return false;

	/* Max 32 dummy clock cycles supported */
	if (op->dummy.nbytes &&
	    (op->dummy.nbytes * 8 / op->dummy.buswidth > 32))
		return false;

	return spi_mem_default_supports_op(mem, op);
}

static int phytium_qspi_v2_exec_op(struct spi_mem *mem,
				const struct spi_mem_op *op)
{
	struct phytium_qspi *qspi = spi_controller_get_devdata(mem->spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[mem->spi->chip_select];
	u32 cmd, transfer;
	int ret;
	int *default_sr;
	struct spi_nor *nor = spi_mem_get_drvdata(mem);
	u64 smem_trx = (u64)qspi->msg + sizeof(struct phyt_msg);

	dev_dbg(qspi->dev, "cmd:%#x mode: %d.%d.%d.%d addr:%#llx len:%#x\n",
		op->cmd.opcode, op->cmd.buswidth, op->addr.buswidth,
		op->dummy.buswidth, op->data.buswidth, op->addr.val,
		op->data.nbytes);

	cmd = (u32)op->cmd.opcode << QSPI_CMD_PORT_CMD_SHIFT;
	cmd |= flash->cs << QSPI_CMD_PORT_CS_SHIFT;

	ret = phytium_spi_v2_nor_protocol_encode(op, &transfer);
	if (ret) {
		dev_err(qspi->dev, "Unsupported SPI NOR protocol.\n");
		goto out;
	}
	cmd |= transfer << QSPI_CMD_PORT_TRANSFER_SHIFT;

	if (op->addr.nbytes) {
		cmd |= QSPI_CMD_PORT_CMD_ADDR_MASK;
		if (op->addr.nbytes == 4)
			cmd |= QSPI_CMD_PORT_ADDR_SEL_MASK;
	}

	if (op->dummy.nbytes) {
		cmd |= QSPI_CMD_PORT_LATENCY_MASK;
		cmd |= ((op->dummy.nbytes * 8) / op->dummy.buswidth) <<
			QSPI_CMD_PORT_LATENCY_SHIFT;
	}

	if (op->data.nbytes) {
		cmd |= QSPI_CMD_PORT_DATA_XFER_MASK;
		cmd &= ~QSPI_CMD_PORT_P_BUFFER_MASK;
		cmd |= (op->data.nbytes-1) << QSPI_CMD_PORT_RW_NUM_SHIFT;
	}

	cmd |= flash->clk_div;

	if (op->cmd.opcode == 0x20 || op->cmd.opcode == 0xc7 || op->cmd.opcode == 0x21 || op->cmd.opcode == 0x52 || op->cmd.opcode == 0x5c) {
		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
                qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_ERASE;
		*(u32 *)&qspi->msg->data[0] = (u32)op->addr.val;
		*(u32 *)&qspi->msg->data[4] = cmd;
                if(op->cmd.opcode == 0xc7)
                        *(u32 *)&qspi->msg->data[8] = flash->size;
                else {
			if (nor->info) {
				*(u32 *)&qspi->msg->data[8] = nor->mtd.erasesize;
			}
		}
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
	} else if (op->data.dir == SPI_MEM_DATA_IN) {
		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
		qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_INDIRECT_RX;
		*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
		*(u32 *)&qspi->msg->data[4] = op->data.nbytes;
		if (op->addr.nbytes)
			*(u32 *)&qspi->msg->data[8] = op->addr.val;
		*(u32 *)&qspi->msg->data[12] = cmd;

		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
		memcpy_byte(op->data.buf.in, (void *)smem_trx, op->data.nbytes);
	} else if (op->data.dir == SPI_MEM_DATA_OUT) {
		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
		qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_INDIRECT_TX;
		*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
		*(u32 *)&qspi->msg->data[4] = op->data.nbytes;
		if (op->addr.nbytes)
			*(u32 *)&qspi->msg->data[8] = op->addr.val;
		*(u32 *)&qspi->msg->data[12] = cmd;
		memcpy_byte((void *)smem_trx, op->data.buf.out, op->data.nbytes);

		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
	} else {
		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
		qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_INDIRECT_TX;
		*(u32 *)&qspi->msg->data[4] = op->data.nbytes;
		if (op->addr.nbytes)
			*(u32 *)&qspi->msg->data[8] = op->addr.val;
		*(u32 *)&qspi->msg->data[12] = cmd;
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
	}

out:
	return ret;
}

static int phytium_qspi_v2_dirmap_create(struct spi_mem_dirmap_desc *desc)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
	struct spi_nor *nor = spi_mem_get_drvdata(desc->mem);
	u32 cmd, transfer;
	int ret = 0;

	if ((!flash->base) && ((qspi->rd_cfg_reg[spi->chip_select] == 0) && (qspi->wr_cfg_reg[spi->chip_select] == 0))) {
		flash->base = qspi->used_size;
		qspi->used_size += nor->mtd.size;
	}

	/* Setup RD/WR_CFG register */
	if (desc->info.op_tmpl.data.dir == SPI_MEM_DATA_IN) {
		qspi->read_opcode[spi->chip_select] = desc->info.op_tmpl.cmd.opcode;
		cmd = desc->info.op_tmpl.cmd.opcode << QSPI_RD_CFG_RD_CMD_SHIFT;
		ret = phytium_spi_v2_nor_protocol_encode(&desc->info.op_tmpl, &transfer);
		if (ret) {
			dev_err(qspi->dev, "Unsupported SPI NOR protocol.\n");
			goto out;
		}
		qspi->read_transfer[spi->chip_select] = transfer;
		cmd |= transfer << QSPI_RD_CFG_RD_TRANSFER_SHIFT;

		if (desc->info.op_tmpl.addr.nbytes == 4)
			cmd |= QSPI_RD_CFG_RD_ADDR_SEL_MASK;

		qspi->read_dummy[spi->chip_select] = 0;
		if (nor->read_dummy) {
			qspi->read_dummy[spi->chip_select] = nor->read_dummy;
			cmd |= QSPI_RD_CFG_RD_LATENCY_MASK;
			cmd |= (nor->read_dummy - 1) << QSPI_RD_CFG_DUMMY_SHIFT;
		}

		cmd |= QSPI_RD_CFG_D_BUFFER_MASK;
		cmd |= flash->clk_div & QSPI_RD_CFG_RD_SCK_SEL_MASK;

		qspi->rd_cfg_reg[spi->chip_select] = cmd;

		dev_dbg(qspi->dev, "Create read dirmap and setup RD_CFG_REG [%#x].\n", cmd);
	} else if (desc->info.op_tmpl.data.dir == SPI_MEM_DATA_OUT) {
		qspi->program_opcode[spi->chip_select] = desc->info.op_tmpl.cmd.opcode;
		cmd = desc->info.op_tmpl.cmd.opcode << QSPI_WR_CFG_WR_CMD_SHIFT;
		cmd |= BIT(QSPI_WR_CFG_WR_WAIT_SHIFT);
		ret = phytium_spi_v2_nor_protocol_encode(&desc->info.op_tmpl, &transfer);
		if (ret) {
			dev_err(qspi->dev, "Unsupported SPI NOR protocol.\n");
			goto out;
		}
		qspi->pp_transfer[spi->chip_select] = transfer;
		cmd |= transfer << QSPI_WR_CFG_WR_TRANSFER_SHIFT;

		qspi->addr_width[spi->chip_select] = desc->info.op_tmpl.addr.nbytes;
		if (desc->info.op_tmpl.addr.nbytes == 4)
			cmd |= QSPI_WR_CFG_WR_ADDR_SEL_MASK;

		cmd |= QSPI_WR_CFG_WR_MODE_MASK;
		cmd |= flash->clk_div & QSPI_WR_CFG_WR_SCK_SEL_MASK;
		qspi->wr_cfg_reg[spi->chip_select] = cmd;
	} else {
		ret = -EINVAL;
	}

out:
	return ret;
}

static ssize_t phytium_qspi_v2_dirmap_read(struct spi_mem_dirmap_desc *desc,
					u64 offs, size_t len, void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
	u64 smem_rx;
	u32 r_len, length = len;
	int ret;

	smem_rx = (u64)qspi->msg + sizeof(struct phyt_msg);
	do {
		r_len = min_t(u32, (u32)len, QSPI_FIFO_SIZE);
		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
		qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_DIRECT_RX;
		*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
		*(u32 *)&qspi->msg->data[4] = r_len;
		*(u32 *)&qspi->msg->data[8] = (u32)offs;
		*(u32 *)&qspi->msg->data[12] = (u32)spi->chip_select;
		*(u32 *)&qspi->msg->data[16] = qspi->rd_cfg_reg[spi->chip_select];
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
		memcpy(buf, (void *)smem_rx, r_len);
		offs += r_len;
		buf = (void *)(buf + r_len);
		len -= r_len;
	} while (len > 0);
	return length;
}

static ssize_t phytium_qspi_v2_dma_write(struct spi_mem_dirmap_desc *desc,
                                         u64 offs, size_t len, const void *buf)
{
        struct spi_device *spi = desc->mem->spi;
        struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
        struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
        u64 smem_tx;
        int ret;
        u32 cmd = 0;

        smem_tx = (u64)qspi->msg + sizeof(struct phyt_msg);
        qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;


        cmd |= SPINOR_OP_WREN << QSPI_CMD_PORT_CMD_SHIFT;
        cmd |= flash->clk_div & QSPI_CMD_PORT_SCK_SEL_MASK;
	cmd |= spi->chip_select << QSPI_CMD_PORT_CS_SHIFT;

        if(len == QSPI_DMA_LEN) {
                smem_tx = (u64)__virt_to_phys((u64)buf);
                qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_DMA_TX;      //qspi dma tx mode to iop
                *(u64 *)&qspi->msg->data[0] = smem_tx;
                *(u32 *)&qspi->msg->data[8] = len;
                *(u32 *)&qspi->msg->data[12] = (u32)offs;
                *(u32 *)&qspi->msg->data[16] = cmd;
                *(u32 *)&qspi->msg->data[20] = qspi->wr_cfg_reg[spi->chip_select];
        } else {
                memcpy((void *)smem_tx, buf, len);
                qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_DIRECT_TX; //qspi no dma tx mode to iop
                *(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
                *(u32 *)&qspi->msg->data[4] = len;
                *(u32 *)&qspi->msg->data[8] = (u32)offs;
                *(u32 *)&qspi->msg->data[12] = (u32)spi->chip_select;
                *(u32 *)&qspi->msg->data[16] = qspi->wr_cfg_reg[spi->chip_select];
        }

        ret = phytium_qspi_v2_check_result(qspi);
        if (ret) {
                printk(KERN_ERR "AP <-> RV failed\n");
                return ret;
        }
        return len;
}



static ssize_t phytium_qspi_v2_dirmap_write(struct spi_mem_dirmap_desc *desc,
					 u64 offs, size_t len, const void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
	u64 smem_tx;
	int ret;
	u32 cmd = 0;

	smem_tx = (u64)qspi->msg + sizeof(struct phyt_msg);
	memcpy((void *)smem_tx, buf, len);
	qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;

	qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_DIRECT_TX; //qspi no dma tx mode to iop
	*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
	*(u32 *)&qspi->msg->data[4] = len;
	*(u32 *)&qspi->msg->data[8] = (u32)offs;
	*(u32 *)&qspi->msg->data[12] = (u32)spi->chip_select;
	*(u32 *)&qspi->msg->data[16] = qspi->wr_cfg_reg[spi->chip_select];

	ret = phytium_qspi_v2_check_result(qspi);
	if (ret) {
		printk(KERN_ERR "AP <-> RV failed\n");
		return ret;
	}
	return len;
}

static ssize_t phytium_qspi_v2_indir_read(struct spi_mem_dirmap_desc *desc,
					u64 offs, size_t len, void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
	u64 smem_rx;
	u32 r_len, cmd = 0, length = len, addr = (u32)offs;
	int ret, i;
	u8 len_p, len_p256;
	size_t mask_p = 0x07, mask_p256 = 0xff;
	u64 phys = 0, phys2 = __pa(qspi->msg);

	cmd |= qspi->read_opcode[spi->chip_select] << QSPI_CMD_PORT_CMD_SHIFT;
	cmd |= BIT(QSPI_CMD_PORT_REG_CONSTANT);
	cmd |= spi->chip_select << QSPI_CMD_PORT_CS_SHIFT;
	cmd |= qspi->read_transfer[spi->chip_select] << QSPI_CMD_PORT_TRANSFER_SHIFT;
	cmd |= BIT(QSPI_CMD_PORT_CMD_ADDR_SHIFT);
	if (qspi->read_dummy[spi->chip_select]) {
		cmd |= BIT(QSPI_CMD_PORT_LATENCY_SHIFT);
		cmd |= (qspi->read_dummy[spi->chip_select] - 1) << QSPI_CMD_PORT_DUMMY_SHIFT;
	}
	cmd |= BIT(QSPI_CMD_PORT_DATA_XFER_SHIFT);
	switch (qspi->addr_width[spi->chip_select]) {
	case 3:
		cmd &= ~QSPI_CMD_PORT_ADDR_SEL_MASK;
		break;
	case 4:
		cmd |= BIT(QSPI_CMD_PORT_ADDR_SEL_SHIFT);
		break;
	default:
		dev_err(qspi->dev, "Not support addr_width:%#x\n",
				qspi->addr_width[spi->chip_select]);
		return -EINVAL;
	}
	cmd |= flash->clk_div & QSPI_CMD_PORT_SCK_SEL_MASK;
	cmd &= ~(0x07 << QSPI_CMD_PORT_RW_NUM_SHIFT);

	qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
	qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_INDIRECT_RX;
	smem_rx = (u64)qspi->msg + sizeof(struct phyt_msg);
	*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);

	for (i = 0; i < len / QSPI_INDIR_BUFFER_SIZE; i++) {
		*(u32 *)&qspi->msg->data[4] = QSPI_INDIR_BUFFER_SIZE;
		*(u32 *)&qspi->msg->data[8] = addr;
		*(u32 *)&qspi->msg->data[12] = cmd;
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
		memcpy(buf + QSPI_INDIR_BUFFER_SIZE * i, (void *)smem_rx, QSPI_INDIR_BUFFER_SIZE);
		addr += QSPI_INDIR_BUFFER_SIZE;
	}
	len_p256 = (u8)(len & mask_p256);
	if (len_p256) {
		if (len_p256 <= 8) {
			cmd &= ~BIT(QSPI_CMD_PORT_REG_CONSTANT);
			cmd &= ~(0x07 << QSPI_CMD_PORT_RW_NUM_SHIFT);
			cmd |= (len_p256 - 1) << QSPI_CMD_PORT_RW_NUM_SHIFT;
		}

		*(u32 *)&qspi->msg->data[4] = len_p256;
		*(u32 *)&qspi->msg->data[8] = addr;
		*(u32 *)&qspi->msg->data[12] = cmd;
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}

		memcpy(buf + (len / QSPI_INDIR_BUFFER_SIZE) * QSPI_INDIR_BUFFER_SIZE,
				(void *)smem_rx, len_p256);
	}

	return len;
}

static ssize_t phytium_qspi_v2_indir_write(struct spi_mem_dirmap_desc *desc,
		u64 offs, size_t len, const void *buf)
{
	struct spi_device *spi = desc->mem->spi;
	struct phytium_qspi *qspi = spi_controller_get_devdata(spi->master);
	struct phytium_qspi_flash *flash = &qspi->flash[spi->chip_select];
	u64 smem_tx;
	int ret, i;
	u32 cmd = 0, addr = (u32)offs;
	u8 len_p;
	size_t mask_p = 0x07;

	if (offs & 0x03) {
		dev_err(qspi->dev, "Addr not four-byte aligned!\n");
		return -EINVAL;
	}

	cmd |= qspi->program_opcode[spi->chip_select] << QSPI_CMD_PORT_CMD_SHIFT;
	cmd |= spi->chip_select << QSPI_CMD_PORT_CS_SHIFT;
	cmd |= qspi->pp_transfer[spi->chip_select] << QSPI_CMD_PORT_TRANSFER_SHIFT;
	cmd |= BIT(QSPI_CMD_PORT_CMD_ADDR_SHIFT);
	cmd |= BIT(QSPI_CMD_PORT_DATA_XFER_SHIFT);
	switch (qspi->addr_width[spi->chip_select]) {
	case 3:
		cmd &= ~QSPI_CMD_PORT_ADDR_SEL_MASK;
		break;
	case 4:
		cmd |= BIT(QSPI_CMD_PORT_ADDR_SEL_SHIFT);
		break;
	default:
		dev_err(qspi->dev, "Not support addr_width:%#x\n",
				qspi->addr_width[spi->chip_select]);
		return -EINVAL;
	}
	cmd |= flash->clk_div & QSPI_CMD_PORT_SCK_SEL_MASK;
	cmd |= 0x07 << QSPI_CMD_PORT_RW_NUM_SHIFT;

	qspi->msg->cmd_type = PHYT_MSG_CMD_DATA;
	qspi->msg->cmd_subid = PHYT_MSG_CMD_DATA_INDIRECT_TX;
	smem_tx = (u64)qspi->msg + sizeof(struct phyt_msg);
	*(u32 *)&qspi->msg->data[0] = sizeof(struct phyt_msg);
	*(u32 *)&qspi->msg->data[4] = 8;
	for (i = 0; i < len / 8; i++) {
		memcpy((void *)smem_tx, buf + 8 * i, 8);
		*(u32 *)&qspi->msg->data[8] = addr;
		*(u32 *)&qspi->msg->data[12] = cmd;
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
		addr += 8;
	}

	len_p = (u8)(len & mask_p);
	if (len_p) {
		cmd &= ~(0x07 << QSPI_CMD_PORT_RW_NUM_SHIFT);
		cmd |= (len_p - 1) << QSPI_CMD_PORT_RW_NUM_SHIFT;
		memcpy((void *)smem_tx, buf + (len / 8) * 8, len_p);
		*(u32 *)&qspi->msg->data[4] = len_p;
		*(u32 *)&qspi->msg->data[8] = addr;
		*(u32 *)&qspi->msg->data[12] = cmd;
		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			printk(KERN_ERR "AP <-> RV failed\n");
			return ret;
		}
	}

	return len;
}

static int phytium_qspi_v2_setup(struct spi_device *spi)
{
	struct spi_controller *ctrl = spi->master;
	struct phytium_qspi *qspi = spi_controller_get_devdata(ctrl);
	struct phytium_qspi_flash *flash;
	uint clk_div;

	if (ctrl->busy)
		return -EBUSY;

	flash = &qspi->flash[spi->chip_select];

	flash->cs = spi->chip_select;
	flash->spi = spi;
	if (flash->cs >= PHYTIUM_QSPI_MAX_NORCHIP) {
		dev_err(qspi->dev, "Flash CS is out of range.\n");
		return -EINVAL;
	}
	qspi->fnum++;


	if (spi->max_speed_hz) {
		printk(KERN_ERR "clk_rate=%lld, speed_hz=%lld\n", qspi->clk_rate, spi->max_speed_hz);
		clk_div = DIV_ROUND_UP(qspi->clk_rate, spi->max_speed_hz);
		flash->clk_div = phytium_spi_v2_nor_clac_clk_div(clk_div);
		if (flash->clk_div == 65535) {
			dev_err(qspi->dev, "qspi maximum frequency setting is error.\n");
			return -EINVAL;
		}
	} else {
		flash->clk_div = PHYTIUM_QSPI_DEFAULT_SCK_SEL;
	}
	printk(KERN_ERR "flash->clk_div=0x%x\n", flash->clk_div);

	return 0;
}

static irqreturn_t phytium_qspi_v2_irq(int irq, void *dev_id)
{
	struct spi_controller *ctrl = dev_id;
	struct phytium_qspi *qspi = spi_controller_get_devdata(ctrl);


	complete(&qspi->cmd_completion);
	writel_relaxed(0, qspi->regfile + QSPI_REGFILE_RV2AP_INTR_STATE);
	writel_relaxed(0x10, qspi->regfile + QSPI_REGFILE_RV2AP_INT_CLEAN);


	return IRQ_HANDLED;
}

static struct spi_controller_mem_ops phytium_qspi_v2_mem_ops = {
	.adjust_op_size = phytium_qspi_v2_adjust_op_size,
	.supports_op	= phytium_qspi_v2_supports_op,
	.exec_op	= phytium_qspi_v2_exec_op,
	.dirmap_create	= phytium_qspi_v2_dirmap_create,
	.dirmap_read	= phytium_qspi_v2_dirmap_read,
	.dirmap_write	= phytium_qspi_v2_dirmap_write,
};

/**
 * Direct mapping is supported only when all flashes under the controller
 * are of the same size and the mapping address is continuous. For those
 * cases which flashes are of different sizes, the driver offered a non-dirmap
 * mem_ops with which read/write ops is executed through command port.
 */
static struct spi_controller_mem_ops phytium_qspi_v2_mem_ops_nodirmap = {
	.adjust_op_size = phytium_qspi_v2_adjust_op_size,
	.supports_op	= phytium_qspi_v2_supports_op,
	.exec_op	= phytium_qspi_v2_exec_op,
	.dirmap_create	= phytium_qspi_v2_dirmap_create,
	.dirmap_read	= phytium_qspi_v2_indir_read,
	.dirmap_write	= phytium_qspi_v2_dma_write,
};

static int phytium_qspi_v2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctrl;
	struct resource *res;
	struct phytium_qspi *qspi;
	int i, j, ret;
	struct spi_mem *mem;
	struct spi_nor *nor;
	const char **reg_name_array;
	struct resource *regfile_mem, *share_mem;
	u32 capacity = 0;
	u32 clk_rate = QSPI_DEFAULT_CLK;

	ctrl = spi_alloc_master(dev, sizeof(*qspi));
	if (!ctrl)
		return -ENOMEM;

	ctrl->mode_bits = SPI_CPOL | SPI_CPHA |
			  SPI_RX_DUAL | SPI_RX_QUAD |
			  SPI_TX_DUAL | SPI_TX_QUAD;
	ctrl->setup = phytium_qspi_v2_setup;
	ctrl->num_chipselect = PHYTIUM_QSPI_MAX_NORCHIP;
	if (IS_ENABLED(CONFIG_OF))
		ctrl->dev.of_node = dev->of_node;
	else if (IS_ENABLED(CONFIG_ACPI) && has_acpi_companion(dev))
		ctrl->dev.fwnode = dev->fwnode;

	qspi = spi_controller_get_devdata(ctrl);
	qspi->ctrl = ctrl;

	regfile_mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!regfile_mem) {
		dev_err(&pdev->dev, "no regfile_mem resource?\n");
		return -EINVAL;
	}

	qspi->regfile = devm_ioremap_resource(&pdev->dev, regfile_mem);
	if (IS_ERR(qspi->regfile)) {
		dev_err(&pdev->dev, "qspi->regfile map failed\n");
		return PTR_ERR(qspi->regfile);
	}

	share_mem = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!share_mem) {
		dev_err(&pdev->dev, "no share_mem resource?\n");
		return -EINVAL;
	}
	qspi->shmem = devm_ioremap_resource(&pdev->dev, share_mem);
	if (IS_ERR(qspi->shmem)) {
		dev_err(&pdev->dev, "qspi->shmem map failed\n");
		return PTR_ERR(qspi->shmem);
	}

	printk(KERN_ERR "phys:regfile_addr:0x%lx, shmem_addr=0x%lx\n", regfile_mem->start, share_mem->start);
	printk(KERN_ERR "virt:regfile_addr:0x%lx, shmem_addr=0x%lx\n", (u64)qspi->regfile, (u64)qspi->shmem);

	qspi->msg = (struct phyt_msg *)qspi->shmem;
	qspi->used_size = 0;

	qspi->irq = platform_get_irq(pdev, 0);
	if (qspi->irq < 0) {
		dev_err(&pdev->dev, "no irq resource?\n");
		return qspi->irq; /* -ENXIO */
	}

	if (dev->of_node) {
		qspi->clk = devm_clk_get(dev, NULL);
		if (IS_ERR(qspi->clk)) {
			ret = PTR_ERR(qspi->clk);
			goto probe_master_put;
		}

		qspi->clk_rate = clk_get_rate(qspi->clk);
		if (!qspi->clk_rate) {
			ret = -EINVAL;
			goto probe_master_put;
		}

		pm_runtime_enable(dev);
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			pm_runtime_put_noidle(dev);
			goto probe_master_put;
		}

		ret = clk_prepare_enable(qspi->clk);
		if (ret) {
			dev_err(dev, "Failed to enable PCLK of the controller.\n");
			goto probe_clk_failed;
		}
	} else if (has_acpi_companion(dev)) {
		fwnode_property_read_u32(dev->fwnode, "spi-clock", &clk_rate);
		qspi->clk_rate = clk_rate;
	}

	snprintf(qspi->name, sizeof(qspi->name), "phytium_qspi%d", pdev->id);
	init_completion(&qspi->cmd_completion);
	ret = request_irq(qspi->irq, phytium_qspi_v2_irq, IRQF_SHARED, qspi->name, ctrl);
	if (ret < 0) {
		dev_err(dev, "can not get IRQ\n");
		goto probe_master_put;
	}

	qspi->nodirmap = device_property_present(dev, "no-direct-mapping");
	ctrl->mem_ops = qspi->nodirmap ?
			&phytium_qspi_v2_mem_ops_nodirmap :
			&phytium_qspi_v2_mem_ops;

	qspi->dev = dev;
	platform_set_drvdata(pdev, qspi);

	ret = devm_spi_register_controller(dev, ctrl);
	if (ret) {
		dev_err(dev, "failed to register SPI controller: %d\n", ret);
		goto probe_setup_failed;
	}

	if (qspi->fnum != 0) {
		/*
		 * The controller supports direct mapping access only if all
		 * flashes are of same size.
		 */

		memset(qspi->msg, 0, sizeof(struct phyt_msg));
		qspi->msg->cmd_type = PHYT_MSG_CMD_SET;
		qspi->msg->cmd_subid = PHYT_MSG_CMD_SET_CAPACITY;
		i = 0;
		for (i = 0; qspi->fnum > i && i < PHYTIUM_QSPI_MAX_NORCHIP; i++) {
			if (qspi->flash[i].spi) {
				mem = spi_get_drvdata(qspi->flash[i].spi);
				if (mem) {
					nor = spi_mem_get_drvdata(mem);
					if (nor)
						qspi->flash[i].size = nor->mtd.size;
				}
				ret = phytium_qspi_v2_flash_capacity_encode(qspi->flash[i].size,
							 &qspi->flash_cap);
				if (ret) {
					dev_err(dev, "Flash size is invalid.\n");
					goto probe_setup_failed;
				}
				j = 4 * i;
				capacity |= qspi->flash_cap << j;
			}
		}
		capacity |= (qspi->fnum - 1) << 16;
		*(u32 *)&qspi->msg->data[0] = capacity;

		ret = phytium_qspi_v2_check_result(qspi);
		if (ret) {
			dev_err(dev, "AP2RV failed.\n");
			goto probe_setup_failed;
		}
	}

	return 0;

probe_setup_failed:
	clk_disable_unprepare(qspi->clk);
	free_irq(qspi->irq, ctrl);
probe_clk_failed:
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
probe_master_put:

	return ret;
}

/**
 * phytium_qspi_remove - Remove method for the QSPI driver
 * @pdev:	Pointer to the platform_device structure
 *
 * This function is called if a device is physically removed from the system
 * or if the driver module is being unloaded. It free all resources allocated
 * to the device.
 *
 * Return:	0 on success and error value on failure
 */
static int phytium_qspi_v2_remove(struct platform_device *pdev)
{
	struct phytium_qspi *qspi = platform_get_drvdata(pdev);

	clk_disable_unprepare(qspi->clk);

	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);

	return 0;
}

static int __maybe_unused phytium_qspi_v2_suspend(struct device *dev)
{
	return pm_runtime_force_suspend(dev);
}

static int __maybe_unused phytium_qspi_v2_resume(struct device *dev)
{
	struct phytium_qspi *qspi = dev_get_drvdata(dev);

	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops phytium_qspi_v2_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(phytium_qspi_v2_suspend,
				phytium_qspi_v2_resume)
};

static const struct of_device_id phytium_qspi_v2_of_match[] = {
	{ .compatible = "phytium,qspi-v2-nor" },
	{ }
};

static const struct acpi_device_id phytium_qspi_v2_acpi_match[] = {
	{ "PHYT0065", 0 },
	{ }
};

MODULE_DEVICE_TABLE(of, phytium_qspi_v2_of_match);
MODULE_DEVICE_TABLE(acpi, phytium_qspi_v2_acpi_match);

static struct platform_driver phytium_qspi_v2_driver = {
	.probe = phytium_qspi_v2_probe,
	.remove = phytium_qspi_v2_remove,
	.driver = {
		.name = "phytium-qspi-v2",
		.of_match_table = of_match_ptr(phytium_qspi_v2_of_match),
		.acpi_match_table = ACPI_PTR(phytium_qspi_v2_acpi_match),
		.pm = &phytium_qspi_v2_pm_ops,
	},
};
module_platform_driver(phytium_qspi_v2_driver);

MODULE_AUTHOR("Peng Min <pengmin1540@phytium.com.cn>");
MODULE_DESCRIPTION("Phytium Quad SPI V2 driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(DRIVER_VERSION);
