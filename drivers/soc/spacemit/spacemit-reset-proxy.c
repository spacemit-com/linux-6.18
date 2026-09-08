// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/byteorder/generic.h>

#include <soc/spacemit/spacemit-reset-proxy.h>
#include <uapi/linux/spacemit_reset_proxy.h>

#define SPACEMIT_RESET_PROXY_MAX_PROVIDERS 64

struct spacemit_reset_proxy_provider {
	struct device_node *np;
	const char *name;
};

struct spacemit_reset_proxy_resource {
	struct list_head node;
	u32 provider;
	u32 local_id;
	struct reset_control *rstc;
	u32 state;
};

struct spacemit_reset_proxy {
	struct device *dev;
	struct mutex lock;
	struct spacemit_reset_proxy_provider *providers;
	unsigned int provider_count;
	__be32 *reset_values;
	unsigned int reset_cell_count;
	struct list_head resources;
#if IS_ENABLED(CONFIG_SPACEMIT_RESET_PROXY_DEBUGFS)
	struct dentry *debugfs_dir;
	struct mutex debugfs_lock;
	char last_command[128];
	int last_status;
	u32 last_provider;
	u32 last_local_id;
	u32 last_state;
#endif
};

static DEFINE_MUTEX(spacemit_reset_proxy_global_lock);
static struct spacemit_reset_proxy *spacemit_reset_proxy_global;

#if IS_ENABLED(CONFIG_SPACEMIT_RESET_PROXY_DEBUGFS)
static const char *spacemit_reset_proxy_state_name(u32 state)
{
	switch (state) {
	case SPACEMIT_RESET_STATE_ASSERTED:
		return "asserted";
	case SPACEMIT_RESET_STATE_DEASSERTED:
		return "deasserted";
	default:
		return "unknown";
	}
}
#endif

static struct spacemit_reset_proxy_resource *
spacemit_reset_proxy_find_resource(struct spacemit_reset_proxy *proxy,
					   u32 provider, u32 local_id)
{
	struct spacemit_reset_proxy_resource *res;

	list_for_each_entry(res, &proxy->resources, node)
		if (res->provider == provider && res->local_id == local_id)
			return res;
	return NULL;
}

static struct spacemit_reset_proxy_resource *
spacemit_reset_proxy_get_resource_locked(struct spacemit_reset_proxy *proxy,
						 u32 provider, u32 local_id, int *retp)
{
	struct spacemit_reset_proxy_resource *res;
	struct reset_control *rstc;
	struct property *prop;
	__be32 *values;

	if (provider >= proxy->provider_count ||
	    local_id == SPACEMIT_RESET_ID_INVALID ||
	    !proxy->providers[provider].np) {
		*retp = -EINVAL;
		return NULL;
	}

	res = spacemit_reset_proxy_find_resource(proxy, provider, local_id);
	if (res) {
		*retp = 0;
		return res;
	}

	if (proxy->reset_cell_count != proxy->provider_count * 2) {
		*retp = -EINVAL;
		return NULL;
	}

	if (be32_to_cpu(proxy->reset_values[provider * 2 + 1]) != local_id) {
		values = kmemdup(proxy->reset_values,
					 proxy->reset_cell_count * sizeof(*values), GFP_KERNEL);
		if (!values) {
			*retp = -ENOMEM;
			return NULL;
		}
		values[provider * 2 + 1] = cpu_to_be32(local_id);
		prop = kzalloc(sizeof(*prop), GFP_KERNEL);
		if (!prop) {
			kfree(values);
			*retp = -ENOMEM;
			return NULL;
		}
		prop->name = kstrdup("resets", GFP_KERNEL);
		if (!prop->name) {
			kfree(prop);
			kfree(values);
			*retp = -ENOMEM;
			return NULL;
		}
		prop->length = proxy->reset_cell_count * sizeof(*values);
		prop->value = values;
		*retp = of_update_property(proxy->dev->of_node, prop);
		if (*retp) {
			kfree(prop->name);
			kfree(prop->value);
			kfree(prop);
			return NULL;
		}
		memcpy(proxy->reset_values, values, prop->length);
	}

	rstc = of_reset_control_get_shared_by_index(proxy->dev->of_node,
						      provider);
	if (IS_ERR(rstc)) {
		*retp = PTR_ERR(rstc);
		return NULL;
	}

	res = kzalloc(sizeof(*res), GFP_KERNEL);
	if (!res) {
		reset_control_put(rstc);
		*retp = -ENOMEM;
		return NULL;
	}
	res->provider = provider;
	res->local_id = local_id;
	res->rstc = rstc;
	res->state = SPACEMIT_RESET_STATE_UNKNOWN;
	list_add_tail(&res->node, &proxy->resources);
	*retp = 0;
	return res;
}

static struct spacemit_reset_proxy *spacemit_reset_proxy_lock(void)
{
	struct spacemit_reset_proxy *proxy;

	mutex_lock(&spacemit_reset_proxy_global_lock);
	proxy = spacemit_reset_proxy_global;
	if (proxy)
		mutex_lock(&proxy->lock);
	mutex_unlock(&spacemit_reset_proxy_global_lock);
	return proxy;
}

static void spacemit_reset_proxy_unlock(struct spacemit_reset_proxy *proxy)
{
	mutex_unlock(&proxy->lock);
}

static int spacemit_reset_proxy_operate(struct spacemit_reset_client *client,
					 u32 provider, u32 local_id,
					 unsigned int op)
{
	struct spacemit_reset_proxy *proxy = spacemit_reset_proxy_lock();
	struct spacemit_reset_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_reset_proxy_get_resource_locked(proxy, provider, local_id,
							&ret);
	if (!res)
		goto out;

	switch (op) {
	case SPACEMIT_RESET_OP_ASSERT:
		ret = reset_control_assert(res->rstc);
		if (!ret)
			res->state = SPACEMIT_RESET_STATE_ASSERTED;
		break;
	case SPACEMIT_RESET_OP_DEASSERT:
		ret = reset_control_deassert(res->rstc);
		if (!ret)
			res->state = SPACEMIT_RESET_STATE_DEASSERTED;
		break;
	case SPACEMIT_RESET_OP_RESET:
		ret = reset_control_reset(res->rstc);
		if (!ret)
			res->state = SPACEMIT_RESET_STATE_DEASSERTED;
		break;
	default:
		ret = -EOPNOTSUPP;
		break;
	}

out:
	spacemit_reset_proxy_unlock(proxy);
	return ret;
}

int spacemit_reset_assert(struct spacemit_reset_client *client,
				  u32 provider, u32 local_id)
{
	return spacemit_reset_proxy_operate(client, provider, local_id,
						SPACEMIT_RESET_OP_ASSERT);
}
EXPORT_SYMBOL_GPL(spacemit_reset_assert);

int spacemit_reset_deassert(struct spacemit_reset_client *client,
				    u32 provider, u32 local_id)
{
	return spacemit_reset_proxy_operate(client, provider, local_id,
						SPACEMIT_RESET_OP_DEASSERT);
}
EXPORT_SYMBOL_GPL(spacemit_reset_deassert);

int spacemit_reset_reset(struct spacemit_reset_client *client,
				  u32 provider, u32 local_id)
{
	return spacemit_reset_proxy_operate(client, provider, local_id,
						SPACEMIT_RESET_OP_RESET);
}
EXPORT_SYMBOL_GPL(spacemit_reset_reset);

int spacemit_reset_get_state(u32 provider, u32 local_id,
				     struct spacemit_reset_state *state)
{
	struct spacemit_reset_proxy *proxy = spacemit_reset_proxy_lock();
	struct spacemit_reset_proxy_resource *res;
	int ret;

	if (!state) {
		if (proxy)
			spacemit_reset_proxy_unlock(proxy);
		return -EINVAL;
	}
	memset(state, 0, sizeof(*state));
	state->state = SPACEMIT_RESET_STATE_UNKNOWN;
	state->flags = SPACEMIT_RESET_STATE_UNAVAILABLE;
	if (!proxy)
		return -ENODEV;

	res = spacemit_reset_proxy_get_resource_locked(proxy, provider, local_id,
							&ret);
	if (res) {
		ret = reset_control_status(res->rstc);
		if (ret < 0) {
			state->state = res->state;
			if (state->state != SPACEMIT_RESET_STATE_UNKNOWN)
				ret = 0;
		} else {
			state->state = ret ? SPACEMIT_RESET_STATE_ASSERTED :
				SPACEMIT_RESET_STATE_DEASSERTED;
			res->state = state->state;
			ret = 0;
		}
		if (state->state != SPACEMIT_RESET_STATE_UNKNOWN)
			state->flags = 0;
	}
	spacemit_reset_proxy_unlock(proxy);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_reset_get_state);

#if IS_ENABLED(CONFIG_SPACEMIT_RESET_PROXY_DEBUGFS)
static char *spacemit_reset_proxy_token(char **cursor)
{
	char *token;

	while (*cursor) {
		token = strsep(cursor, " \t\n");
		if (token && *token)
			return token;
	}
	return NULL;
}

static int spacemit_reset_proxy_u32(char **cursor, u32 *value)
{
	char *token = spacemit_reset_proxy_token(cursor);

	if (!token)
		return -EINVAL;
	return kstrtou32(token, 0, value);
}

static int spacemit_reset_proxy_exec(struct spacemit_reset_proxy *proxy,
					     char *command)
{
	struct spacemit_reset_client client = { .id = 0 };
	struct spacemit_reset_state state = { };
	char *cursor = command;
	char *op;
	u32 provider = SPACEMIT_RESET_ID_INVALID;
	u32 local_id = SPACEMIT_RESET_ID_INVALID;
	int ret;

	op = spacemit_reset_proxy_token(&cursor);
	if (!op) {
		ret = -EINVAL;
		goto record;
	}
	ret = spacemit_reset_proxy_u32(&cursor, &provider);
	if (!ret)
		ret = spacemit_reset_proxy_u32(&cursor, &local_id);
	if (!ret && !strcmp(op, "get"))
		ret = spacemit_reset_get_state(provider, local_id, &state);
	else if (!ret && !strcmp(op, "assert"))
		ret = spacemit_reset_assert(&client, provider, local_id);
	else if (!ret && !strcmp(op, "deassert"))
		ret = spacemit_reset_deassert(&client, provider, local_id);
	else if (!ret && !strcmp(op, "reset"))
		ret = spacemit_reset_reset(&client, provider, local_id);
	else if (!ret)
		ret = -EOPNOTSUPP;
	if (!ret && spacemit_reset_proxy_token(&cursor))
		ret = -EINVAL;
	if (!ret && strcmp(op, "get"))
		spacemit_reset_get_state(provider, local_id, &state);

record:
	mutex_lock(&proxy->lock);
	proxy->last_status = ret;
	proxy->last_provider = provider;
	proxy->last_local_id = local_id;
	proxy->last_state = state.state;
	mutex_unlock(&proxy->lock);
	return ret;
}

static ssize_t spacemit_reset_proxy_command_write(struct file *file,
						  const char __user *user_buf,
						  size_t count, loff_t *ppos)
{
	struct spacemit_reset_proxy *proxy = file->private_data;
	char command[128];
	int ret;

	if (!count || count >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, user_buf, count))
		return -EFAULT;
	command[count] = '\0';
	mutex_lock(&proxy->debugfs_lock);
	mutex_lock(&proxy->lock);
	strscpy(proxy->last_command, strim(command), sizeof(proxy->last_command));
	mutex_unlock(&proxy->lock);
	ret = spacemit_reset_proxy_exec(proxy, command);
	mutex_unlock(&proxy->debugfs_lock);
	return ret ? ret : count;
}

static int spacemit_reset_proxy_providers_show(struct seq_file *s, void *unused)
{
	struct spacemit_reset_proxy *proxy = s->private;
	unsigned int i;

	mutex_lock(&proxy->lock);
	for (i = 0; i < proxy->provider_count; i++)
		seq_printf(s, "%u %s\n", i, proxy->providers[i].name);
	mutex_unlock(&proxy->lock);
	return 0;
}

static int spacemit_reset_proxy_resources_show(struct seq_file *s, void *unused)
{
	struct spacemit_reset_proxy *proxy = s->private;
	struct spacemit_reset_proxy_resource *res;
	int status;

	mutex_lock(&proxy->lock);
	seq_puts(s, "state: 0=unknown 1=asserted 2=deasserted\n");
	list_for_each_entry(res, &proxy->resources, node) {
		status = reset_control_status(res->rstc);
		if (status >= 0)
			res->state = status ? SPACEMIT_RESET_STATE_ASSERTED :
				SPACEMIT_RESET_STATE_DEASSERTED;
		seq_printf(s, "provider=%u local_id=%u state=%s(%u)\n",
			   res->provider, res->local_id,
			   spacemit_reset_proxy_state_name(res->state), res->state);
	}
	mutex_unlock(&proxy->lock);
	return 0;
}

static int spacemit_reset_proxy_last_result_show(struct seq_file *s,
							 void *unused)
{
	struct spacemit_reset_proxy *proxy = s->private;

	mutex_lock(&proxy->lock);
	seq_printf(s, "command: %s\nstatus: %d\nprovider: %u\nlocal_id: %u\nstate: %s(%u)\n",
		   proxy->last_command, proxy->last_status, proxy->last_provider,
		   proxy->last_local_id,
		   spacemit_reset_proxy_state_name(proxy->last_state),
		   proxy->last_state);
	mutex_unlock(&proxy->lock);
	return 0;
}

#define SPACEMIT_RESET_PROXY_SEQ_FOPS(_name, _show) \
static int _name##_open(struct inode *inode, struct file *file) \
{ return single_open(file, _show, inode->i_private); } \
static const struct file_operations _name##_fops = { \
	.owner = THIS_MODULE, .open = _name##_open, .read = seq_read, \
	.llseek = seq_lseek, .release = single_release, \
}

SPACEMIT_RESET_PROXY_SEQ_FOPS(spacemit_reset_proxy_providers,
				      spacemit_reset_proxy_providers_show);
SPACEMIT_RESET_PROXY_SEQ_FOPS(spacemit_reset_proxy_resources,
				      spacemit_reset_proxy_resources_show);
SPACEMIT_RESET_PROXY_SEQ_FOPS(spacemit_reset_proxy_last_result,
				      spacemit_reset_proxy_last_result_show);

static const struct file_operations spacemit_reset_proxy_command_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = spacemit_reset_proxy_command_write,
	.llseek = noop_llseek,
};

static void spacemit_reset_proxy_debugfs_init(struct spacemit_reset_proxy *proxy)
{
	mutex_init(&proxy->debugfs_lock);
	proxy->last_status = -ENODEV;
	proxy->last_provider = SPACEMIT_RESET_ID_INVALID;
	proxy->last_local_id = SPACEMIT_RESET_ID_INVALID;
	proxy->debugfs_dir = debugfs_create_dir("spacemit-reset-proxy", NULL);
	if (IS_ERR_OR_NULL(proxy->debugfs_dir))
		return;
	debugfs_create_file("command", 0600, proxy->debugfs_dir, proxy,
				   &spacemit_reset_proxy_command_fops);
	debugfs_create_file("providers", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_reset_proxy_providers_fops);
	debugfs_create_file("resources", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_reset_proxy_resources_fops);
	debugfs_create_file("last_result", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_reset_proxy_last_result_fops);
}

static void spacemit_reset_proxy_debugfs_exit(struct spacemit_reset_proxy *proxy)
{
	debugfs_remove_recursive(proxy->debugfs_dir);
}
#else
static void spacemit_reset_proxy_debugfs_init(struct spacemit_reset_proxy *proxy) { }
#endif

static void spacemit_reset_proxy_release(void *data)
{
	struct spacemit_reset_proxy *proxy = data;
	struct spacemit_reset_proxy_resource *res, *tmp;
	unsigned int i;

#if IS_ENABLED(CONFIG_SPACEMIT_RESET_PROXY_DEBUGFS)
	mutex_lock(&proxy->debugfs_lock);
	spacemit_reset_proxy_debugfs_exit(proxy);
	mutex_unlock(&proxy->debugfs_lock);
#endif
	mutex_lock(&spacemit_reset_proxy_global_lock);
	if (spacemit_reset_proxy_global == proxy) {
		mutex_lock(&proxy->lock);
		spacemit_reset_proxy_global = NULL;
		mutex_unlock(&spacemit_reset_proxy_global_lock);
		mutex_unlock(&proxy->lock);
	} else {
		mutex_unlock(&spacemit_reset_proxy_global_lock);
	}
	list_for_each_entry_safe(res, tmp, &proxy->resources, node) {
		list_del(&res->node);
		reset_control_put(res->rstc);
		kfree(res);
	}
	for (i = 0; i < proxy->provider_count; i++)
		of_node_put(proxy->providers[i].np);
}

static int spacemit_reset_proxy_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct spacemit_reset_proxy *proxy;
	int count, reset_name_count, i, ret;

	count = of_count_phandle_with_args(np, "resets", "#reset-cells");
	if (count <= 0 || count > SPACEMIT_RESET_PROXY_MAX_PROVIDERS)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid reset provider list\n");
	reset_name_count = of_property_count_strings(np, "reset-names");
	if (reset_name_count != count)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "reset entries must match provider list\n");

	proxy = devm_kzalloc(&pdev->dev, sizeof(*proxy), GFP_KERNEL);
	if (!proxy)
		return -ENOMEM;
	proxy->dev = &pdev->dev;
	proxy->provider_count = count;
	proxy->providers = devm_kcalloc(&pdev->dev, count,
					       sizeof(*proxy->providers), GFP_KERNEL);
	if (!proxy->providers)
		return -ENOMEM;
	proxy->reset_cell_count = count * 2;
	proxy->reset_values = devm_kmalloc_array(&pdev->dev,
						proxy->reset_cell_count,
						sizeof(*proxy->reset_values), GFP_KERNEL);
	if (!proxy->reset_values)
		return -ENOMEM;
	mutex_init(&proxy->lock);
	INIT_LIST_HEAD(&proxy->resources);
	ret = devm_add_action_or_reset(&pdev->dev, spacemit_reset_proxy_release,
					proxy);
	if (ret)
		return ret;

	for (i = 0; i < count; i++) {
		struct of_phandle_args args;

		ret = of_parse_phandle_with_args(np, "resets", "#reset-cells",
						 i, &args);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "invalid reset entry %u\n", i);
		if (args.args_count != 1) {
			of_node_put(args.np);
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "reset entry %u must have one cell\n", i);
		}
		proxy->providers[i].np = args.np;
		ret = of_property_read_string_index(np,
							    "reset-names",
							    i, &proxy->providers[i].name);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "missing reset provider name %u\n", i);
		proxy->reset_values[i * 2] =
			cpu_to_be32(proxy->providers[i].np->phandle);
		proxy->reset_values[i * 2 + 1] = args.args[0] ?
			cpu_to_be32(args.args[0]) : 0;
	}

	mutex_lock(&spacemit_reset_proxy_global_lock);
	if (spacemit_reset_proxy_global) {
		mutex_unlock(&spacemit_reset_proxy_global_lock);
		return dev_err_probe(&pdev->dev, -EBUSY,
					     "only one reset proxy is supported\n");
	}
	spacemit_reset_proxy_global = proxy;
	mutex_unlock(&spacemit_reset_proxy_global_lock);
	spacemit_reset_proxy_debugfs_init(proxy);
	platform_set_drvdata(pdev, proxy);
	return 0;
}

static const struct of_device_id spacemit_reset_proxy_of_match[] = {
	{ .compatible = "spacemit,reset-proxy" },
	{ }
};
MODULE_DEVICE_TABLE(of, spacemit_reset_proxy_of_match);

static struct platform_driver spacemit_reset_proxy_driver = {
	.probe = spacemit_reset_proxy_probe,
	.driver = {
		.name = "spacemit-reset-proxy",
		.of_match_table = spacemit_reset_proxy_of_match,
	},
};
module_platform_driver(spacemit_reset_proxy_driver);

MODULE_DESCRIPTION("SpacemiT reset proxy service");
MODULE_LICENSE("GPL");
