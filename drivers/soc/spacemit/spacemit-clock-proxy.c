// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/debugfs.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include <soc/spacemit/spacemit-clock-proxy.h>

#define SPACEMIT_CLK_PROXY_MAX_PROVIDERS	64

struct spacemit_clk_proxy_provider {
	struct device_node *np;
	const char *name;
};

struct spacemit_clk_proxy_resource {
	struct list_head node;
	u32 provider;
	u32 local_id;
	struct clk *clk;
	u32 prepare_count;
	u32 enable_count;
	u32 parent_provider;
	u32 parent_local_id;
};

struct spacemit_clk_proxy {
	struct device *dev;
	struct mutex lock;
	struct spacemit_clk_proxy_provider *providers;
	unsigned int provider_count;
	struct list_head resources;
#if IS_ENABLED(CONFIG_SPACEMIT_CLOCK_PROXY_DEBUGFS)
	struct dentry *debugfs_dir;
	struct mutex debugfs_lock;
	char last_command[128];
	int last_status;
	u64 last_rate;
	u32 last_provider;
	u32 last_local_id;
	u32 last_prepare_count;
	u32 last_enable_count;
#endif
};

static DEFINE_MUTEX(spacemit_proxy_global_lock);
static struct spacemit_clk_proxy *spacemit_proxy_global;

static struct spacemit_clk_proxy_resource *
spacemit_proxy_find_resource(struct spacemit_clk_proxy *proxy, u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy_resource *res;

	list_for_each_entry(res, &proxy->resources, node)
		if (res->provider == provider && res->local_id == local_id)
			return res;

	return NULL;
}

static struct spacemit_clk_proxy_resource *
spacemit_proxy_get_resource_locked(struct spacemit_clk_proxy *proxy, u32 provider,
				     u32 local_id, int *retp)
{
	struct of_phandle_args args = { };
	struct spacemit_clk_proxy_resource *res;
	struct clk *clk;

	if (provider >= proxy->provider_count ||
	    local_id == SPACEMIT_CLK_ID_INVALID ||
	    !proxy->providers[provider].np) {
		*retp = -EINVAL;
		return NULL;
	}

	res = spacemit_proxy_find_resource(proxy, provider, local_id);
	if (res) {
		*retp = 0;
		return res;
	}

	args.np = proxy->providers[provider].np;
	args.args_count = 1;
	args.args[0] = local_id;
	clk = of_clk_get_from_provider(&args);
	if (IS_ERR(clk)) {
		*retp = PTR_ERR(clk);
		return NULL;
	}

	res = kzalloc(sizeof(*res), GFP_KERNEL);
	if (!res) {
		clk_put(clk);
		*retp = -ENOMEM;
		return NULL;
	}

	res->provider = provider;
	res->local_id = local_id;
	res->clk = clk;
	res->parent_provider = SPACEMIT_CLK_ID_INVALID;
	res->parent_local_id = SPACEMIT_CLK_ID_INVALID;
	list_add_tail(&res->node, &proxy->resources);
	*retp = 0;
	return res;
}

/*
 * Return with the proxy lock held while the global lock is still held.  This
 * closes the probe/remove race: release cannot clear and free the proxy
 * between lookup and taking proxy->lock.
 */
static struct spacemit_clk_proxy *spacemit_proxy_lock_global(void)
{
	struct spacemit_clk_proxy *proxy;

	mutex_lock(&spacemit_proxy_global_lock);
	proxy = spacemit_proxy_global;
	if (proxy)
		mutex_lock(&proxy->lock);
	mutex_unlock(&spacemit_proxy_global_lock);
	return proxy;
}

int spacemit_clk_prepare(struct spacemit_clk_client *client,
				u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res)
		ret = clk_prepare(res->clk);
	if (!ret)
		res->prepare_count++;
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_prepare);

int spacemit_clk_unprepare(struct spacemit_clk_client *client,
				  u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res && (!res->prepare_count || res->enable_count))
		ret = -EINVAL;
	else if (res) {
		clk_unprepare(res->clk);
		res->prepare_count--;
	}
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_unprepare);

int spacemit_clk_enable(struct spacemit_clk_client *client,
				   u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res && !res->prepare_count)
		ret = -EINVAL;
	else if (res)
		ret = clk_enable(res->clk);
	if (!ret)
		res->enable_count++;
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_enable);

int spacemit_clk_disable(struct spacemit_clk_client *client,
				    u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res && !res->enable_count)
		ret = -EINVAL;
	else if (res) {
		clk_disable(res->clk);
		res->enable_count--;
	}
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_disable);

int spacemit_clk_on(struct spacemit_clk_client *client,
			       u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res)
		ret = clk_prepare_enable(res->clk);
	if (!ret) {
		res->prepare_count++;
		res->enable_count++;
	}
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_on);

int spacemit_clk_off(struct spacemit_clk_client *client,
				 u32 provider, u32 local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res && (!res->prepare_count || !res->enable_count))
		ret = -EINVAL;
	else if (res) {
		clk_disable_unprepare(res->clk);
		res->enable_count--;
		res->prepare_count--;
	}
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_off);

int spacemit_clk_set_rate(struct spacemit_clk_client *client,
				     u32 provider, u32 local_id,
				     unsigned long rate,
				     unsigned long *actual_rate)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	int ret;

	if (!proxy)
		return -ENODEV;
	(void)client;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (res)
		ret = clk_set_rate(res->clk, rate);
	if (!ret && actual_rate)
		*actual_rate = clk_get_rate(res->clk);
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_set_rate);

int spacemit_clk_set_parent(struct spacemit_clk_client *client,
				       u32 provider, u32 local_id,
				       u32 parent_provider, u32 parent_local_id)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res, *parent;
	int ret;

	if (!proxy)
		return -ENODEV;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (!res)
		goto out;
	parent = spacemit_proxy_get_resource_locked(proxy, parent_provider,
						      parent_local_id, &ret);
	if (parent)
		ret = clk_set_parent(res->clk, parent->clk);
	if (!ret) {
		res->parent_provider = parent_provider;
		res->parent_local_id = parent_local_id;
	}
out:
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_set_parent);

int spacemit_clk_get_state(u32 provider, u32 local_id,
				      struct spacemit_clk_state *state)
{
	struct spacemit_clk_proxy *proxy = spacemit_proxy_lock_global();
	struct spacemit_clk_proxy_resource *res;
	struct clk *parent;
	int ret;

	if (!proxy)
		return -ENODEV;
	if (!state) {
		mutex_unlock(&proxy->lock);
		return -EINVAL;
	}
	memset(state, 0, sizeof(*state));
	state->parent_provider = SPACEMIT_CLK_ID_INVALID;
	state->parent_local_id = SPACEMIT_CLK_ID_INVALID;
	res = spacemit_proxy_get_resource_locked(proxy, provider, local_id, &ret);
	if (!res)
		goto out;
	state->rate = clk_get_rate(res->clk);
	state->prepare_count = res->prepare_count;
	state->enable_count = res->enable_count;
	parent = clk_get_parent(res->clk);
	if (parent) {
		struct spacemit_clk_proxy_resource *parent_res;

		list_for_each_entry(parent_res, &proxy->resources, node) {
			if (parent_res->clk == parent) {
				state->parent_provider = parent_res->provider;
				state->parent_local_id = parent_res->local_id;
				break;
			}
		}
		if (state->parent_provider == SPACEMIT_CLK_ID_INVALID)
			state->flags |= SPACEMIT_CLK_STATE_PARENT_UNKNOWN;
	}
out:
	mutex_unlock(&proxy->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(spacemit_clk_get_state);

#if IS_ENABLED(CONFIG_SPACEMIT_CLOCK_PROXY_DEBUGFS)
static char *spacemit_proxy_debugfs_token(char **cursor)
{
	char *token;

	while (*cursor) {
		token = strsep(cursor, " \t\n");
		if (token && *token)
			return token;
	}

	return NULL;
}

static int spacemit_proxy_debugfs_u32(char **cursor, u32 *value)
{
	char *token = spacemit_proxy_debugfs_token(cursor);

	if (!token)
		return -EINVAL;
	return kstrtou32(token, 0, value);
}

static int spacemit_proxy_debugfs_u64(char **cursor, u64 *value)
{
	char *token = spacemit_proxy_debugfs_token(cursor);

	if (!token)
		return -EINVAL;
	return kstrtou64(token, 0, value);
}

static int spacemit_proxy_debugfs_exec(struct spacemit_clk_proxy *proxy, char *command)
{
	struct spacemit_clk_client client = { .id = 0 };
	struct spacemit_clk_state state = { };
	char *cursor = command;
	char *op;
	u32 provider, local_id, parent_provider, parent_local_id;
	u64 rate;
	unsigned long actual_rate = 0;
	bool state_valid = false;
	int ret;

	provider = SPACEMIT_CLK_ID_INVALID;
	local_id = SPACEMIT_CLK_ID_INVALID;
	parent_provider = SPACEMIT_CLK_ID_INVALID;
	parent_local_id = SPACEMIT_CLK_ID_INVALID;
	op = spacemit_proxy_debugfs_token(&cursor);
	if (!op) {
		ret = -EINVAL;
		goto record;
	}
	if (!strcmp(op, "get")) {
		ret = spacemit_proxy_debugfs_u32(&cursor, &provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &local_id);
		if (!ret)
			ret = spacemit_clk_get_state(provider, local_id, &state);
		if (!ret) {
			actual_rate = state.rate;
			state_valid = true;
		}
	} else if (!strcmp(op, "prepare") || !strcmp(op, "unprepare") ||
		   !strcmp(op, "enable") || !strcmp(op, "disable")) {
		ret = spacemit_proxy_debugfs_u32(&cursor, &provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &local_id);
		if (!ret && !strcmp(op, "prepare"))
			ret = spacemit_clk_prepare(&client, provider, local_id);
		else if (!ret && !strcmp(op, "unprepare"))
			ret = spacemit_clk_unprepare(&client, provider, local_id);
		else if (!ret && !strcmp(op, "enable"))
			ret = spacemit_clk_enable(&client, provider, local_id);
		else if (!ret)
			ret = spacemit_clk_disable(&client, provider, local_id);
	} else if (!strcmp(op, "on") || !strcmp(op, "off")) {
		ret = spacemit_proxy_debugfs_u32(&cursor, &provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &local_id);
		if (!ret && !strcmp(op, "on")) {
			ret = spacemit_clk_on(&client, provider, local_id);
		} else if (!ret) {
			ret = spacemit_clk_off(&client, provider, local_id);
		}
	} else if (!strcmp(op, "set_rate")) {
		ret = spacemit_proxy_debugfs_u32(&cursor, &provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &local_id);
		if (!ret)
			ret = spacemit_proxy_debugfs_u64(&cursor, &rate);
		if (!ret && rate > (u64)ULONG_MAX)
			ret = -ERANGE;
		if (!ret)
			ret = spacemit_clk_set_rate(&client, provider, local_id,
						      (unsigned long)rate,
						      &actual_rate);
	} else if (!strcmp(op, "set_parent")) {
		ret = spacemit_proxy_debugfs_u32(&cursor, &provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &local_id);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &parent_provider);
		if (!ret)
			ret = spacemit_proxy_debugfs_u32(&cursor, &parent_local_id);
		if (!ret)
			ret = spacemit_clk_set_parent(&client, provider, local_id,
							 parent_provider, parent_local_id);
	} else {
		ret = -EOPNOTSUPP;
	}

	if (!ret && spacemit_proxy_debugfs_token(&cursor))
		ret = -EINVAL;

	if (!ret && !state_valid &&
	    !spacemit_clk_get_state(provider, local_id, &state)) {
		actual_rate = state.rate;
		state_valid = true;
	}
record:
	mutex_lock(&proxy->lock);
	proxy->last_status = ret;
	proxy->last_provider = provider;
	proxy->last_local_id = local_id;
	proxy->last_rate = actual_rate;
	if (state_valid) {
		proxy->last_prepare_count = state.prepare_count;
		proxy->last_enable_count = state.enable_count;
	} else {
		proxy->last_prepare_count = 0;
		proxy->last_enable_count = 0;
	}
	mutex_unlock(&proxy->lock);

	return ret;
}

static ssize_t spacemit_proxy_debugfs_command_write(struct file *file,
					      const char __user *user_buf,
					      size_t count, loff_t *ppos)
{
	struct spacemit_clk_proxy *proxy = file->private_data;
	char command[128];
	int ret;

	if (!count || count >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, user_buf, count))
		return -EFAULT;
	command[count] = '\0';
	mutex_lock(&proxy->debugfs_lock);
	mutex_lock(&proxy->lock);
	strscpy(proxy->last_command, strim(command),
		sizeof(proxy->last_command));
	mutex_unlock(&proxy->lock);
	ret = spacemit_proxy_debugfs_exec(proxy, command);
	mutex_unlock(&proxy->debugfs_lock);
	return ret ? ret : count;
}

static int spacemit_proxy_debugfs_resources_show(struct seq_file *s, void *unused)
{
	struct spacemit_clk_proxy *proxy = s->private;
	struct spacemit_clk_proxy_resource *res;

	mutex_lock(&proxy->lock);
	list_for_each_entry(res, &proxy->resources, node)
		seq_printf(s, "provider=%u local_id=%u rate=%lu prepare=%u enable=%u "
			   "parent=%u:%u\n", res->provider, res->local_id,
			   clk_get_rate(res->clk), res->prepare_count,
			   res->enable_count, res->parent_provider,
			   res->parent_local_id);
	mutex_unlock(&proxy->lock);
	return 0;
}

static int spacemit_proxy_debugfs_resources_open(struct inode *inode, struct file *file)
{
	return single_open(file, spacemit_proxy_debugfs_resources_show, inode->i_private);
}

static const struct file_operations spacemit_proxy_debugfs_resources_fops = {
	.owner = THIS_MODULE,
	.open = spacemit_proxy_debugfs_resources_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int spacemit_proxy_debugfs_last_result_show(struct seq_file *s, void *unused)
{
	struct spacemit_clk_proxy *proxy = s->private;

	mutex_lock(&proxy->lock);
	seq_printf(s, "command: %s\nstatus: %d\nprovider: %u\nlocal_id: %u\n"
			   "actual_rate: %llu\nprepare_count: %u\nenable_count: %u\n",
		   proxy->last_command, proxy->last_status, proxy->last_provider,
		   proxy->last_local_id, proxy->last_rate,
		   proxy->last_prepare_count, proxy->last_enable_count);
	mutex_unlock(&proxy->lock);
	return 0;
}

static int spacemit_proxy_debugfs_last_result_open(struct inode *inode,
						     struct file *file)
{
	return single_open(file, spacemit_proxy_debugfs_last_result_show,
				   inode->i_private);
}

static const struct file_operations spacemit_proxy_debugfs_last_result_fops = {
	.owner = THIS_MODULE,
	.open = spacemit_proxy_debugfs_last_result_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int spacemit_proxy_debugfs_providers_show(struct seq_file *s, void *unused)
{
	struct spacemit_clk_proxy *proxy = s->private;
	unsigned int i;

	mutex_lock(&proxy->lock);
	for (i = 0; i < proxy->provider_count; i++)
		seq_printf(s, "%u %s\n", i, proxy->providers[i].name);
	mutex_unlock(&proxy->lock);
	return 0;
}

static int spacemit_proxy_debugfs_providers_open(struct inode *inode,
						   struct file *file)
{
	return single_open(file, spacemit_proxy_debugfs_providers_show,
				   inode->i_private);
}

static const struct file_operations spacemit_proxy_debugfs_providers_fops = {
	.owner = THIS_MODULE,
	.open = spacemit_proxy_debugfs_providers_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations spacemit_proxy_debugfs_command_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = spacemit_proxy_debugfs_command_write,
	.llseek = noop_llseek,
};

static void spacemit_proxy_debugfs_init(struct spacemit_clk_proxy *proxy)
{
	mutex_init(&proxy->debugfs_lock);
	proxy->last_status = -ENODEV;
	proxy->last_provider = SPACEMIT_CLK_ID_INVALID;
	proxy->last_local_id = SPACEMIT_CLK_ID_INVALID;
	proxy->debugfs_dir = debugfs_create_dir("spacemit-clock-proxy", NULL);
	if (IS_ERR_OR_NULL(proxy->debugfs_dir))
		return;
	debugfs_create_file("command", 0600, proxy->debugfs_dir, proxy,
				   &spacemit_proxy_debugfs_command_fops);
	debugfs_create_file("resources", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_proxy_debugfs_resources_fops);
	debugfs_create_file("last_result", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_proxy_debugfs_last_result_fops);
	debugfs_create_file("providers", 0400, proxy->debugfs_dir, proxy,
				   &spacemit_proxy_debugfs_providers_fops);
}

static void spacemit_proxy_debugfs_exit(struct spacemit_clk_proxy *proxy)
{
	debugfs_remove_recursive(proxy->debugfs_dir);
	proxy->debugfs_dir = NULL;
}
#else
static void spacemit_proxy_debugfs_init(struct spacemit_clk_proxy *proxy) { }
static void spacemit_proxy_debugfs_exit(struct spacemit_clk_proxy *proxy) { }
#endif

static void spacemit_proxy_release(void *data)
{
	struct spacemit_clk_proxy *proxy = data;
	struct spacemit_clk_proxy_resource *res, *tmp;
	unsigned int i;

	spacemit_proxy_debugfs_exit(proxy);

	mutex_lock(&spacemit_proxy_global_lock);
	if (spacemit_proxy_global == proxy) {
		mutex_lock(&proxy->lock);
		spacemit_proxy_global = NULL;
		mutex_unlock(&proxy->lock);
	}
	mutex_unlock(&spacemit_proxy_global_lock);

	list_for_each_entry_safe(res, tmp, &proxy->resources, node) {
		list_del(&res->node);
		while (res->enable_count) {
			clk_disable(res->clk);
			res->enable_count--;
		}
		while (res->prepare_count) {
			clk_unprepare(res->clk);
			res->prepare_count--;
		}
		clk_put(res->clk);
		kfree(res);
	}
	for (i = 0; i < proxy->provider_count; i++)
		of_node_put(proxy->providers[i].np);
}

static int spacemit_proxy_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct spacemit_clk_proxy *proxy;
	int count;
	int name_count;
	int i;
	int ret;

	count = of_count_phandle_with_args(np, "spacemit,clock-providers", NULL);
	if (count <= 0 || count > SPACEMIT_CLK_PROXY_MAX_PROVIDERS)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid clock provider list\n");
	name_count = of_property_count_strings(np,
						       "spacemit,clock-provider-names");
	if (name_count != count)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "clock provider names must match provider list\n");

	proxy = devm_kzalloc(&pdev->dev, sizeof(*proxy), GFP_KERNEL);
	if (!proxy)
		return -ENOMEM;
	proxy->dev = &pdev->dev;
	proxy->provider_count = count;
	proxy->providers = devm_kcalloc(&pdev->dev, count,
					   sizeof(*proxy->providers), GFP_KERNEL);
	if (!proxy->providers)
		return -ENOMEM;
	mutex_init(&proxy->lock);
	INIT_LIST_HEAD(&proxy->resources);
	ret = devm_add_action_or_reset(&pdev->dev, spacemit_proxy_release, proxy);
	if (ret)
		return ret;

	for (i = 0; i < count; i++) {
		proxy->providers[i].np = of_parse_phandle(np,
							  "spacemit,clock-providers", i);
		if (!proxy->providers[i].np)
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "missing clock provider %u\n", i);
		ret = of_property_read_string_index(np,
							    "spacemit,clock-provider-names",
							    i, &proxy->providers[i].name);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "missing clock provider name %u\n", i);
	}

	mutex_lock(&spacemit_proxy_global_lock);
	if (spacemit_proxy_global) {
		mutex_unlock(&spacemit_proxy_global_lock);
		return dev_err_probe(&pdev->dev, -EBUSY,
				     "only one clock proxy is supported\n");
	}
	spacemit_proxy_global = proxy;
	mutex_unlock(&spacemit_proxy_global_lock);

	spacemit_proxy_debugfs_init(proxy);
	platform_set_drvdata(pdev, proxy);
	return 0;
}

static const struct of_device_id spacemit_proxy_of_match[] = {
	{ .compatible = "spacemit,clock-proxy" },
	{ }
};
MODULE_DEVICE_TABLE(of, spacemit_proxy_of_match);

static struct platform_driver spacemit_proxy_driver = {
	.probe = spacemit_proxy_probe,
	.driver = {
		.name = "spacemit-clock-proxy",
		.of_match_table = spacemit_proxy_of_match,
	},
};
module_platform_driver(spacemit_proxy_driver);

MODULE_DESCRIPTION("SpacemiT clock proxy service");
MODULE_LICENSE("GPL");
