// SPDX-License-Identifier: GPL-2.0-only
/*
 * This contains the functions to handle the ACPI firmware configuration for
 * the spacemit glue driver.
 *
 * Copyright (c) 2026, Spacemit Corporation.
 */

#include <linux/acpi.h>
#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/etherdevice.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "stmmac.h"
#include "dwmac-spacemit-acpi.h"

#ifdef CONFIG_ACPI

#define STMMAC_ACPI_AXI_NODE		"snps,axi-config"
#define STMMAC_ACPI_MTL_RX_NODE		"snps,mtl-rx-config"
#define STMMAC_ACPI_MTL_TX_NODE		"snps,mtl-tx-config"

struct stmmac_acpi_clk {
	struct clk *clk;
	bool fixed_rate;
};

/**
 * stmmac_acpi_validate_mcast_bins - validate multicast filter bins
 * @dev: device pointer
 * @mcast_bins: number of multicast filtering bins
 *
 * The Synopsys GMAC supports 64, 128 or 256 multicast filtering bins.
 * An unsupported value disables hash filtering, matching the DT parser.
 *
 * Return: validated number of multicast filtering bins.
 */
static int stmmac_acpi_validate_mcast_bins(struct device *dev, int mcast_bins)
{
	int bins = mcast_bins;

	switch (bins) {
	case HASH_TABLE_SIZE:
	case 128:
	case 256:
		break;
	default:
		bins = 0;
		dev_info(dev, "Hash table entries set to unexpected value %d\n",
			 mcast_bins);
		break;
	}

	return bins;
}

/**
 * stmmac_acpi_validate_ucast_entries - validate unicast filter entries
 * @dev: device pointer
 * @ucast_entries: number of unicast filter entries
 *
 * Return: validated number of unicast filter entries.
 */
static int stmmac_acpi_validate_ucast_entries(struct device *dev,
					      int ucast_entries)
{
	int entries = ucast_entries;

	switch (entries) {
	case 1 ... 32:
	case 64:
	case 128:
		break;
	default:
		entries = 1;
		dev_info(dev,
			 "Unicast table entries set to unexpected value %d\n",
			 ucast_entries);
		break;
	}

	return entries;
}

static bool stmmac_acpi_node_has_axi_properties(const struct fwnode_handle *fwnode)
{
	return fwnode_property_present(fwnode, "snps,lpi_en") ||
	       fwnode_property_present(fwnode, "snps,xit_frm") ||
	       fwnode_property_present(fwnode, "snps,kbbe") ||
	       fwnode_property_present(fwnode, "snps,fb") ||
	       fwnode_property_present(fwnode, "snps,mb") ||
	       fwnode_property_present(fwnode, "snps,rb") ||
	       fwnode_property_present(fwnode, "snps,wr_osr_lmt") ||
	       fwnode_property_present(fwnode, "snps,rd_osr_lmt") ||
	       fwnode_property_present(fwnode, "snps,blen");
}

/**
 * stmmac_acpi_axi_setup - parse AXI configuration from firmware properties
 * @pdev: platform device
 *
 * The preferred representation is a hierarchical _DSD data node named
 * "snps,axi-config". For simple firmware descriptions, the same properties
 * may be placed directly on the MAC device.
 *
 * Return: allocated AXI configuration, NULL when absent, or an error pointer.
 */
static struct stmmac_axi *
stmmac_acpi_axi_setup(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *child;
	const struct fwnode_handle *fwnode;
	struct stmmac_axi *axi;

	child = device_get_named_child_node(dev, STMMAC_ACPI_AXI_NODE);
	fwnode = child ? child : dev_fwnode(dev);

	if (!stmmac_acpi_node_has_axi_properties(fwnode)) {
		fwnode_handle_put(child);
		return NULL;
	}

	axi = devm_kzalloc(dev, sizeof(*axi), GFP_KERNEL);
	if (!axi) {
		fwnode_handle_put(child);
		return ERR_PTR(-ENOMEM);
	}

	axi->axi_lpi_en = fwnode_property_read_bool(fwnode, "snps,lpi_en");
	axi->axi_xit_frm = fwnode_property_read_bool(fwnode, "snps,xit_frm");
	axi->axi_kbbe = fwnode_property_read_bool(fwnode, "snps,kbbe");
	axi->axi_fb = fwnode_property_read_bool(fwnode, "snps,fb");
	axi->axi_mb = fwnode_property_read_bool(fwnode, "snps,mb");
	axi->axi_rb = fwnode_property_read_bool(fwnode, "snps,rb");

	if (fwnode_property_read_u32(fwnode, "snps,wr_osr_lmt", &axi->axi_wr_osr_lmt))
		axi->axi_wr_osr_lmt = 1;
	if (fwnode_property_read_u32(fwnode, "snps,rd_osr_lmt", &axi->axi_rd_osr_lmt))
		axi->axi_rd_osr_lmt = 1;
	fwnode_property_read_u32_array(fwnode, "snps,blen", axi->axi_blen, AXI_BLEN);
	fwnode_handle_put(child);

	return axi;
}

static int stmmac_acpi_get_queue_index(struct fwnode_handle *q_node,
				       unsigned int fallback,
				       unsigned int queues,
				       unsigned int *index)
{
	u32 value;

	if (fwnode_property_read_u32(q_node, "reg", &value))
		value = fallback;

	if (value >= queues)
		return -EINVAL;

	*index = value;
	return 0;
}

static void stmmac_acpi_init_default_queues(struct plat_stmmacenet_data *plat)
{
	unsigned int i;

	plat->rx_queues_to_use = 1;
	plat->tx_queues_to_use = 1;

	plat->rx_sched_algorithm = MTL_RX_ALGORITHM_SP;
	plat->tx_sched_algorithm = MTL_TX_ALGORITHM_SP;

	for (i = 0; i < plat->rx_queues_to_use; i++) {
		plat->rx_queues_cfg[i].mode_to_use = MTL_QUEUE_DCB;
		plat->rx_queues_cfg[i].chan = i;
	}

	for (i = 0; i < plat->tx_queues_to_use; i++)
		plat->tx_queues_cfg[i].mode_to_use = MTL_QUEUE_DCB;
}

static int stmmac_acpi_parse_rx_queues(struct platform_device *pdev,
				       struct plat_stmmacenet_data *plat,
				       struct fwnode_handle *rx_node)
{
	struct fwnode_handle *q_node = NULL;
	unsigned long configured = 0;
	unsigned int fallback = 0;
	unsigned int queue;
	int ret = 0;

	if (fwnode_property_read_u32(rx_node, "snps,rx-queues-to-use",
				     &plat->rx_queues_to_use))
		plat->rx_queues_to_use = 1;

	if (!plat->rx_queues_to_use ||
	    plat->rx_queues_to_use > MTL_MAX_RX_QUEUES)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid RX queue count %u\n",
				     plat->rx_queues_to_use);

	if (fwnode_property_read_bool(rx_node, "snps,rx-sched-sp"))
		plat->rx_sched_algorithm = MTL_RX_ALGORITHM_SP;
	else if (fwnode_property_read_bool(rx_node, "snps,rx-sched-wsp"))
		plat->rx_sched_algorithm = MTL_RX_ALGORITHM_WSP;
	else
		plat->rx_sched_algorithm = MTL_RX_ALGORITHM_SP;

	while ((q_node = fwnode_get_next_child_node(rx_node, q_node))) {
		struct stmmac_rxq_cfg *cfg;

		ret = stmmac_acpi_get_queue_index(q_node, fallback,
						  plat->rx_queues_to_use,
						  &queue);
		if (ret) {
			dev_err(&pdev->dev, "invalid RX queue index\n");
			goto out;
		}

		if (configured & BIT(queue)) {
			ret = -EINVAL;
			dev_err(&pdev->dev, "duplicate RX queue %u\n", queue);
			goto out;
		}
		configured |= BIT(queue);

		cfg = &plat->rx_queues_cfg[queue];

		if (fwnode_property_read_bool(q_node, "snps,dcb-algorithm"))
			cfg->mode_to_use = MTL_QUEUE_DCB;
		else if (fwnode_property_read_bool(q_node,
						   "snps,avb-algorithm"))
			cfg->mode_to_use = MTL_QUEUE_AVB;
		else
			cfg->mode_to_use = MTL_QUEUE_DCB;

		if (fwnode_property_read_u32(q_node, "snps,map-to-dma-channel",
					     &cfg->chan))
			cfg->chan = queue;

		if (fwnode_property_read_u32(q_node, "snps,priority",
					     &cfg->prio)) {
			cfg->prio = 0;
			cfg->use_prio = false;
		} else {
			cfg->use_prio = true;
		}

		if (fwnode_property_read_bool(q_node, "snps,route-avcp"))
			cfg->pkt_route = PACKET_AVCPQ;
		else if (fwnode_property_read_bool(q_node, "snps,route-ptp"))
			cfg->pkt_route = PACKET_PTPQ;
		else if (fwnode_property_read_bool(q_node, "snps,route-dcbcp"))
			cfg->pkt_route = PACKET_DCBCPQ;
		else if (fwnode_property_read_bool(q_node, "snps,route-up"))
			cfg->pkt_route = PACKET_UPQ;
		else if (fwnode_property_read_bool(q_node,
						   "snps,route-multi-broad"))
			cfg->pkt_route = PACKET_MCBCQ;
		else
			cfg->pkt_route = 0;

		fallback++;
	}

	if (hweight_long(configured) != plat->rx_queues_to_use) {
		dev_err(&pdev->dev, "not all RX queues were configured\n");
		ret = -EINVAL;
	}

out:
	fwnode_handle_put(q_node);
	return ret;
}

static int stmmac_acpi_parse_tx_queues(struct platform_device *pdev,
				       struct plat_stmmacenet_data *plat,
				       struct fwnode_handle *tx_node)
{
	struct fwnode_handle *q_node = NULL;
	unsigned long configured = 0;
	unsigned int fallback = 0;
	unsigned int queue;
	int ret = 0;

	if (fwnode_property_read_u32(tx_node, "snps,tx-queues-to-use",
				     &plat->tx_queues_to_use))
		plat->tx_queues_to_use = 1;

	if (!plat->tx_queues_to_use ||
	    plat->tx_queues_to_use > MTL_MAX_TX_QUEUES)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid TX queue count %u\n",
				     plat->tx_queues_to_use);

	if (fwnode_property_read_bool(tx_node, "snps,tx-sched-wrr"))
		plat->tx_sched_algorithm = MTL_TX_ALGORITHM_WRR;
	else if (fwnode_property_read_bool(tx_node, "snps,tx-sched-wfq"))
		plat->tx_sched_algorithm = MTL_TX_ALGORITHM_WFQ;
	else if (fwnode_property_read_bool(tx_node, "snps,tx-sched-dwrr"))
		plat->tx_sched_algorithm = MTL_TX_ALGORITHM_DWRR;
	else
		plat->tx_sched_algorithm = MTL_TX_ALGORITHM_SP;

	while ((q_node = fwnode_get_next_child_node(tx_node, q_node))) {
		struct stmmac_txq_cfg *cfg;

		ret = stmmac_acpi_get_queue_index(q_node, fallback,
						  plat->tx_queues_to_use,
						  &queue);
		if (ret) {
			dev_err(&pdev->dev, "invalid TX queue index\n");
			goto out;
		}

		if (configured & BIT(queue)) {
			ret = -EINVAL;
			dev_err(&pdev->dev, "duplicate TX queue %u\n", queue);
			goto out;
		}
		configured |= BIT(queue);

		cfg = &plat->tx_queues_cfg[queue];

		if (fwnode_property_read_u32(q_node, "snps,weight",
					     &cfg->weight))
			cfg->weight = 0x10 + queue;

		if (fwnode_property_read_bool(q_node, "snps,dcb-algorithm")) {
			cfg->mode_to_use = MTL_QUEUE_DCB;
		} else if (fwnode_property_read_bool(q_node,
						       "snps,avb-algorithm")) {
			cfg->mode_to_use = MTL_QUEUE_AVB;

			fwnode_property_read_u32(q_node, "snps,send_slope",
						 &cfg->send_slope);
			fwnode_property_read_u32(q_node, "snps,idle_slope",
						 &cfg->idle_slope);
			fwnode_property_read_u32(q_node, "snps,high_credit",
						 &cfg->high_credit);
			fwnode_property_read_u32(q_node, "snps,low_credit",
						 &cfg->low_credit);
		} else {
			cfg->mode_to_use = MTL_QUEUE_DCB;
		}

		if (fwnode_property_read_u32(q_node, "snps,priority",
					     &cfg->prio)) {
			cfg->prio = 0;
			cfg->use_prio = false;
		} else {
			cfg->use_prio = true;
		}

		cfg->coe_unsupported = fwnode_property_read_bool(q_node, "snps,coe-unsupported");

		fallback++;
	}

	if (hweight_long(configured) != plat->tx_queues_to_use) {
		dev_err(&pdev->dev, "not all TX queues were configured\n");
		ret = -EINVAL;
	}

out:
	fwnode_handle_put(q_node);
	return ret;
}

/**
 * stmmac_acpi_mtl_setup - parse MTL queue configuration
 * @pdev: platform device
 * @plat: stmmac platform data
 *
 * Full queue configuration is represented by hierarchical _DSD data nodes
 * named "snps,mtl-rx-config" and "snps,mtl-tx-config". If either node is
 * missing, one RX and one TX DCB queue are used, matching the DT parser
 * fallback behavior.
 *
 * Return: 0 on success or a negative error code.
 */
static int stmmac_acpi_mtl_setup(struct platform_device *pdev,
				 struct plat_stmmacenet_data *plat)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *rx_node;
	struct fwnode_handle *tx_node;
	int ret = 0;

	stmmac_acpi_init_default_queues(plat);

	rx_node = device_get_named_child_node(dev, STMMAC_ACPI_MTL_RX_NODE);
	if (!rx_node)
		return 0;

	tx_node = device_get_named_child_node(dev, STMMAC_ACPI_MTL_TX_NODE);
	if (!tx_node) {
		fwnode_handle_put(rx_node);
		return 0;
	}

	ret = stmmac_acpi_parse_rx_queues(pdev, plat, rx_node);
	if (ret)
		goto out;

	ret = stmmac_acpi_parse_tx_queues(pdev, plat, tx_node);

out:
	fwnode_handle_put(rx_node);
	fwnode_handle_put(tx_node);

	return ret;
}

static bool stmmac_acpi_is_fixed_link(struct device *dev)
{
	struct fwnode_handle *fixed_node;

	fixed_node = fwnode_get_named_child_node(dev_fwnode(dev),
						 "fixed-link");
	if (fixed_node) {
		fwnode_handle_put(fixed_node);
		return true;
	}

	return device_property_present(dev, "fixed-link");
}

/**
 * stmmac_acpi_mdio_setup - populate the stmmac MDIO configuration
 * @plat: stmmac platform data
 * @dev: device pointer
 *
 * A phy-handle reference or fixed-link means no legacy internal MDIO bus
 * scan is required. Otherwise, allocate an MDIO bus for legacy PHY
 * discovery, optionally using snps,phy-addr.
 *
 * Return: 0 on success or a negative error code.
 */
static int stmmac_acpi_mdio_setup(struct plat_stmmacenet_data *plat,
				  struct device *dev)
{
	struct fwnode_handle *phy_fwnode;
	bool has_phy_handle = false;
	u32 phy_addr;

	plat->phy_addr = -1;

	phy_fwnode = fwnode_find_reference(dev_fwnode(dev),
					   "phy-handle", 0);
	if (!IS_ERR(phy_fwnode)) {
		has_phy_handle = true;
		fwnode_handle_put(phy_fwnode);
	} else if (PTR_ERR(phy_fwnode) == -EPROBE_DEFER ||
		   PTR_ERR(phy_fwnode) == -ENOTCONN) {
		return PTR_ERR(phy_fwnode);
	}

	if (stmmac_acpi_is_fixed_link(dev))
		return 0;

	plat->mdio_bus_data =
		devm_kzalloc(dev, sizeof(*plat->mdio_bus_data), GFP_KERNEL);
	if (!plat->mdio_bus_data)
		return -ENOMEM;

	plat->mdio_bus_data->needs_reset = false;

	if (has_phy_handle)
		return 0;

	if (device_property_read_u32(dev, "snps,phy-addr", &phy_addr))
		return 0;

	if (phy_addr >= PHY_MAX_ADDR)
		return dev_err_probe(dev, -EINVAL,
				     "invalid snps,phy-addr %u\n",
				     phy_addr);

	plat->phy_addr = phy_addr;

	return 0;
}

static int stmmac_acpi_get_bus_id(struct device *dev, int *bus_id)
{
	struct acpi_device *adev = ACPI_COMPANION(dev);
	u64 uid;
	int ret;

	if (!adev)
		return -ENODEV;

	ret = acpi_dev_uid_to_integer(adev, &uid);
	if (ret)
		return ret;

	if (uid > INT_MAX)
		return -ERANGE;

	*bus_id = uid;
	return 0;
}

static bool stmmac_acpi_core_is(struct device *dev,
				const char *compatible)
{
	const char *core;

	/*
	 * ACPI devices using a vendor _HID are not necessarily exposed through
	 * device_is_compatible(). Keep that path for firmware using PRP0001,
	 * then fall back to the Spacemit _DSD core-version property.
	 */
	if (device_is_compatible(dev, compatible))
		return true;

	if (device_property_read_string(dev, "snps,core-version", &core))
		return false;

	return !strcmp(core, compatible);
}

static bool stmmac_acpi_device_is_gmac4(struct device *dev)
{
	static const char * const gmac4_cores[] = {
		"snps,dwmac-4.00",
		"snps,dwmac-4.10a",
		"snps,dwmac-4.20a",
		"snps,dwmac-5.00a",
		"snps,dwmac-5.10a",
		"snps,dwmac-5.20",
		"snps,dwmac-5.30a",
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gmac4_cores); i++)
		if (stmmac_acpi_core_is(dev, gmac4_cores[i]))
			return true;

	return false;
}

static int stmmac_acpi_core_setup(struct device *dev,
				  struct plat_stmmacenet_data *plat)
{
	if (stmmac_acpi_core_is(dev, "snps,dwmac") ||
	    stmmac_acpi_core_is(dev, "snps,dwmac-3.50a") ||
	    stmmac_acpi_core_is(dev, "snps,dwmac-3.70a") ||
	    stmmac_acpi_core_is(dev, "snps,dwmac-3.72a")) {
		device_property_read_u32(dev, "max-frame-size",
					 &plat->maxmtu);
		device_property_read_u32(dev, "snps,multicast-filter-bins",
					 &plat->multicast_filter_bins);
		device_property_read_u32(dev, "snps,perfect-filter-entries",
					 &plat->unicast_filter_entries);

		plat->unicast_filter_entries =
			stmmac_acpi_validate_ucast_entries(
				dev, plat->unicast_filter_entries);
		plat->multicast_filter_bins =
			stmmac_acpi_validate_mcast_bins(
				dev, plat->multicast_filter_bins);

		plat->core_type = DWMAC_CORE_GMAC;
		plat->pmt = 1;
	} else if (stmmac_acpi_core_is(dev, "snps,dwmac-3.40a")) {
		plat->core_type = DWMAC_CORE_GMAC;
		plat->enh_desc = 1;
		plat->tx_coe = 1;
		plat->bugged_jumbo = 1;
		plat->pmt = 1;
	} else if (stmmac_acpi_device_is_gmac4(dev)) {
		plat->core_type = DWMAC_CORE_GMAC4;
		plat->pmt = 1;
	} else if (stmmac_acpi_core_is(dev, "snps,dwmac-3.610") ||
		   stmmac_acpi_core_is(dev, "snps,dwmac-3.710")) {
		plat->enh_desc = 1;
		plat->bugged_jumbo = 1;
		plat->force_sf_dma_mode = 1;
	} else if (stmmac_acpi_core_is(dev, "snps,dwxgmac")) {
		plat->core_type = DWMAC_CORE_XGMAC;
		plat->pmt = 1;

		device_property_read_u32(dev, "snps,multicast-filter-bins",
					 &plat->multicast_filter_bins);
	} else {
		return dev_err_probe(dev, -EINVAL,
				     "missing supported Synopsys compatible string\n");
	}

	if (dwmac_is_xmac(plat->core_type) &&
	    device_property_read_bool(dev, "snps,tso"))
		plat->flags |= STMMAC_FLAG_TSO_EN;

	return 0;
}

static void stmmac_acpi_clk_release(void *data)
{
	struct stmmac_acpi_clk *aclk = data;

	clk_disable_unprepare(aclk->clk);
	if (aclk->fixed_rate)
		clk_unregister_fixed_rate(aclk->clk);
}

static int stmmac_acpi_get_enabled_clk(struct device *dev, const char *id,
				       const char *frequency_property,
				       bool required, struct clk **clk)
{
	struct stmmac_acpi_clk *aclk;
	const char *clk_name;
	u32 frequency;
	int ret;

	*clk = devm_clk_get_optional(dev, id);
	if (IS_ERR(*clk))
		return dev_err_probe(dev, PTR_ERR(*clk),
				     "failed to get %s clock\n", id);

	aclk = devm_kzalloc(dev, sizeof(*aclk), GFP_KERNEL);
	if (!aclk)
		return -ENOMEM;

	if (!*clk) {
		ret = device_property_read_u32(dev, frequency_property, &frequency);
		if (ret) {
			if (!required)
				return 0;

			return dev_err_probe(dev, ret, "missing %s property\n", frequency_property);
		}

		clk_name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s", dev_name(dev), id);
		if (!clk_name)
			return -ENOMEM;

		*clk = clk_register_fixed_rate(dev, clk_name, NULL, 0, frequency);
		if (IS_ERR(*clk))
			return dev_err_probe(dev, PTR_ERR(*clk),
					     "failed to register %s clock\n", id);

		aclk->fixed_rate = true;
	}

	aclk->clk = *clk;

	ret = clk_prepare_enable(*clk);
	if (ret) {
		if (aclk->fixed_rate)
			clk_unregister_fixed_rate(*clk);
		*clk = NULL;
		return dev_err_probe(dev, ret, "failed to enable %s clock\n", id);
	}

	return devm_add_action_or_reset(dev, stmmac_acpi_clk_release, aclk);
}

static int stmmac_acpi_clock_setup(struct platform_device *pdev,
				   struct plat_stmmacenet_data *plat)
{
	struct device *dev = &pdev->dev;
	u32 ptp_rate;
	int ret;

	ret = stmmac_acpi_get_enabled_clk(dev, STMMAC_RESOURCE_NAME,
					  "clock-frequency", true,
					  &plat->stmmac_clk);
	if (ret)
		return ret;

	if (!clk_get_rate(plat->stmmac_clk))
		return dev_err_probe(dev, -EINVAL, "invalid main clock rate\n");

	ret = stmmac_acpi_get_enabled_clk(dev, "pclk", "pclk-frequency",
					  false, &plat->pclk);
	if (ret)
		return ret;

	plat->clk_ptp_ref = devm_clk_get_optional(dev, "ptp_ref");
	if (IS_ERR(plat->clk_ptp_ref))
		return dev_err_probe(dev, PTR_ERR(plat->clk_ptp_ref),
				     "failed to get PTP reference clock\n");

	if (plat->clk_ptp_ref) {
		plat->clk_ptp_rate = clk_get_rate(plat->clk_ptp_ref);
	} else if (!device_property_read_u32(dev, "ptp-clock-frequency",
					     &ptp_rate)) {
		plat->clk_ptp_rate = ptp_rate;
	} else {
		plat->clk_ptp_rate = clk_get_rate(plat->stmmac_clk);
		dev_info(dev, "PTP uses main clock\n");
	}

	if (!plat->clk_ptp_rate)
		return dev_err_probe(dev, -EINVAL, "invalid PTP clock rate\n");

	return 0;
}

static struct plat_stmmacenet_data *
spacemit_probe_config_acpi(struct platform_device *pdev, u8 *mac)
{
	static int bus_id = -ENODEV;
	struct device *dev = &pdev->dev;
	struct plat_stmmacenet_data *plat;
	struct stmmac_dma_cfg *dma_cfg;
	int phy_mode;
	int ret;

	plat = devm_kzalloc(dev, sizeof(*plat), GFP_KERNEL);
	if (!plat)
		return ERR_PTR(-ENOMEM);

	ret = device_get_mac_address(dev, mac);
	if (ret) {
		if (ret == -EPROBE_DEFER)
			return ERR_PTR(ret);

		eth_zero_addr(mac);
	}

	phy_mode = device_get_phy_mode(dev);
	if (phy_mode < 0)
		return ERR_PTR(dev_err_probe(dev, phy_mode,
					     "missing or invalid phy-mode\n"));

	plat->phy_interface = phy_mode;
	plat->port_node = dev_fwnode(dev);

	device_property_read_u32(dev, "max-speed", &plat->max_speed);
	device_property_read_u32(dev, "tx-fifo-depth", &plat->tx_fifo_size);
	device_property_read_u32(dev, "rx-fifo-depth", &plat->rx_fifo_size);

	ret = stmmac_acpi_get_bus_id(dev, &plat->bus_id);
	if (ret) {
		/* No usable _UID: follow the DT alias fallback semantics. */
		if (bus_id < 0)
			bus_id = -1;
		plat->bus_id = ++bus_id;
	} else if (plat->bus_id > bus_id) {
		bus_id = plat->bus_id;
	}

	plat->clk_csr = -1;
	if (device_property_read_u32(dev, "snps,clk-csr", &plat->clk_csr))
		device_property_read_u32(dev, "clk_csr", &plat->clk_csr);

	ret = stmmac_acpi_mdio_setup(plat, dev);
	if (ret)
		return ERR_PTR(ret);

	plat->force_sf_dma_mode =
		device_property_read_bool(dev, "snps,force_sf_dma_mode");

	if (device_property_read_bool(dev, "snps,en-tx-lpi-clockgating")) {
		dev_warn(dev,
			 "property snps,en-tx-lpi-clockgating is deprecated\n");
		plat->flags |= STMMAC_FLAG_EN_TX_LPI_CLOCKGATING;
	}

	plat->maxmtu = JUMBO_LEN;
	plat->multicast_filter_bins = HASH_TABLE_SIZE;
	plat->unicast_filter_entries = 1;

	ret = stmmac_acpi_core_setup(dev, plat);
	if (ret)
		return ERR_PTR(ret);

	dma_cfg = devm_kzalloc(dev, sizeof(*dma_cfg), GFP_KERNEL);
	if (!dma_cfg)
		return ERR_PTR(-ENOMEM);

	plat->dma_cfg = dma_cfg;

	device_property_read_u32(dev, "snps,pbl", &dma_cfg->pbl);
	if (!dma_cfg->pbl)
		dma_cfg->pbl = DEFAULT_DMA_PBL;

	device_property_read_u32(dev, "snps,txpbl", &dma_cfg->txpbl);
	device_property_read_u32(dev, "snps,rxpbl", &dma_cfg->rxpbl);

	dma_cfg->pblx8 =
		!device_property_read_bool(dev, "snps,no-pbl-x8");
	dma_cfg->aal =
		device_property_read_bool(dev, "snps,aal");
	dma_cfg->fixed_burst =
		device_property_read_bool(dev, "snps,fixed-burst");
	dma_cfg->mixed_burst =
		device_property_read_bool(dev, "snps,mixed-burst");

	plat->force_thresh_dma_mode =
		device_property_read_bool(dev, "snps,force_thresh_dma_mode");

	if (plat->force_thresh_dma_mode && plat->force_sf_dma_mode) {
		plat->force_sf_dma_mode = 0;
		dev_warn(dev,
			 "force_sf_dma_mode is ignored if force_thresh_dma_mode is set\n");
	}

	device_property_read_u32(dev, "snps,ps-speed",
				 &plat->mac_port_sel_speed);

	plat->axi = stmmac_acpi_axi_setup(pdev);
	if (IS_ERR(plat->axi))
		return ERR_CAST(plat->axi);

	ret = stmmac_acpi_mtl_setup(pdev, plat);
	if (ret)
		return ERR_PTR(ret);

	ret = stmmac_acpi_clock_setup(pdev, plat);
	if (ret)
		return ERR_PTR(ret);

	return plat;
}

/**
 * devm_spacemit_probe_config_acpi - parse ACPI stmmac configuration
 * @pdev: platform device
 * @mac: MAC address to use
 *
 * This is the ACPI counterpart of devm_stmmac_probe_config_dt(). Platform
 * wrapper registers, resets and private clocks are expected to have been
 * configured by platform firmware before this function is called.
 *
 * Return: stmmac platform data or an error pointer.
 */
struct plat_stmmacenet_data *
devm_spacemit_probe_config_acpi(struct platform_device *pdev, u8 *mac)
{
	if (!has_acpi_companion(&pdev->dev))
		return ERR_PTR(-ENODEV);

	return spacemit_probe_config_acpi(pdev, mac);
}

static int stmmac_acpi_get_irq(struct platform_device *pdev,
			       const char *name, unsigned int index,
			       bool required)
{
	int irq;

	irq = fwnode_irq_get_byname(dev_fwnode(&pdev->dev), name);
	if (irq >= 0 || irq == -EPROBE_DEFER)
		return irq;

	if (required)
		return platform_get_irq(pdev, index);

	return platform_get_irq_optional(pdev, index);
}

/**
 * spacemit_get_platform_resources_acpi - get ACPI platform resources
 * @pdev: platform device
 * @stmmac_res: stmmac resource structure
 *
 * ACPI _CRS resources are interpreted by index:
 *
 *   0: MAC interrupt
 *   1: wake interrupt (optional)
 *   2: LPI interrupt (optional) - no longer used, see below
 *   3: safety interrupt (optional)
 *   memory 0: MAC register window
 *
 * Return: 0 on success or a negative error code.
 */
int spacemit_get_platform_resources_acpi(struct platform_device *pdev,
				       struct stmmac_resources *stmmac_res)
{
	memset(stmmac_res, 0, sizeof(*stmmac_res));

	stmmac_res->irq = stmmac_acpi_get_irq(pdev, "macirq", 0, true);
	if (stmmac_res->irq < 0)
		return stmmac_res->irq;

	stmmac_res->wol_irq = stmmac_acpi_get_irq(pdev, "eth_wake_irq", 1, false);
	if (stmmac_res->wol_irq < 0) {
		if (stmmac_res->wol_irq == -EPROBE_DEFER)
			return -EPROBE_DEFER;

		stmmac_res->wol_irq = stmmac_res->irq;
	}

	/*
	 * Index 2 (eth_lpi) is left unused: support for lpi_intr_o was
	 * removed in commit d8a286503553 ("net: stmmac: remove support for
	 * lpi_intr_o").  LPI interrupts still arrive through the main
	 * interrupt path, which is not affected by the receive clock.
	 */
	stmmac_res->sfty_irq = stmmac_acpi_get_irq(pdev, "sfty", 3, false);
	if (stmmac_res->sfty_irq == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	stmmac_res->addr = devm_platform_ioremap_resource(pdev, 0);

	return PTR_ERR_OR_ZERO(stmmac_res->addr);
}

#endif /* CONFIG_ACPI */
