// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2021 Western Digital Corporation or its affiliates.
 * Copyright (C) 2022 Ventana Micro Systems Inc.
 */

#define pr_fmt(fmt) "riscv-imsic: " fmt
#include <linux/acpi.h>
#include <linux/bitmap.h>
#include <linux/cpu.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/smp.h>
#ifdef CONFIG_SPACEMIT_HMP
#include <linux/soc/spacemit/spacemit-hmp.h>
#endif

#include <linux/irqchip/irq-msi-lib.h>
#include "irq-riscv-imsic-state.h"

static bool imsic_cpu_page_phys(unsigned int cpu, unsigned int guest_index,
				phys_addr_t *out_msi_pa)
{
	struct imsic_global_config *global;
	struct imsic_local_config *local;

	global = &imsic->global;
	local = per_cpu_ptr(global->local, cpu);

	if (BIT(global->guest_index_bits) <= guest_index)
		return false;

	if (out_msi_pa)
		*out_msi_pa = local->msi_pa + (guest_index * IMSIC_MMIO_PAGE_SZ);

	return true;
}

/*
 * Migrating a Multi-MSI group replaces the chip_data of every member and hands
 * the old vectors over to the asynchronous synchronization, which releases
 * them back to the vector matrix and lets them be reused. The chip callbacks
 * below resolve the vector from chip_data, but the descriptor lock of the
 * member they run on does not order them against a migration started from
 * another member of the same group.
 *
 * Take the same per-IMSIC affinity lock as the group migration so that the
 * pointer lookup and the state change on the vector cannot straddle a move.
 * A lock-free fast path is deliberately not attempted here: the vector lives
 * in a fixed per-CPU array and is recycled, so group membership cannot be
 * sampled without already being protected against the move.
 */
static void imsic_irq_mask(struct irq_data *d)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);
	imsic_vector_mask(irq_data_get_irq_chip_data(d));
	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);
}

static void imsic_irq_unmask(struct irq_data *d)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);
	imsic_vector_unmask(irq_data_get_irq_chip_data(d));
	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);
}

static int imsic_irq_retrigger(struct irq_data *d)
{
	struct imsic_local_config *local;
	struct imsic_vector *vec;
	unsigned long flags;

	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);

	vec = irq_data_get_irq_chip_data(d);
	if (WARN_ON(!vec)) {
		raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);
		return -ENOENT;
	}

	local = per_cpu_ptr(imsic->global.local, vec->cpu);
	writel_relaxed(vec->local_id, local->msi_va);

	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);

	return 0;
}

static void imsic_irq_ack(struct irq_data *d)
{
	irq_move_irq(d);
}

static void imsic_irq_compose_vector_msg(struct imsic_vector *vec, struct msi_msg *msg)
{
	phys_addr_t msi_addr;

	if (WARN_ON(!vec))
		return;

	if (WARN_ON(!imsic_cpu_page_phys(vec->cpu, 0, &msi_addr)))
		return;

	msg->address_hi = upper_32_bits(msi_addr);
	msg->address_lo = lower_32_bits(msi_addr);
	msg->data = vec->local_id;
}

static void imsic_irq_compose_msg(struct irq_data *d, struct msi_msg *msg)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);
	imsic_irq_compose_vector_msg(irq_data_get_irq_chip_data(d), msg);
	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);
}

/*
 * Undo the Multi-MSI group bookkeeping done by imsic_vector_alloc_range().
 * This is kept outside of the CONFIG_SMP block below because batched vector
 * allocations are not SMP specific either.
 */
static void imsic_vector_clear_group(struct imsic_vector *vec, unsigned int nr_irqs)
{
	unsigned int i;

	for (i = 0; i < nr_irqs; i++) {
		vec[i].group_size = 1;
		vec[i].group_base = vec[i].local_id;
	}
}

#ifdef CONFIG_SMP
static void imsic_msi_update_msg(struct irq_data *d, struct imsic_vector *vec)
{
	struct msi_msg msg = { };

	imsic_irq_compose_vector_msg(vec, &msg);
	irq_data_get_irq_chip(d)->irq_write_msi_msg(d, &msg);
}

static void imsic_vector_free_range(struct imsic_vector *vec, unsigned int nr_irqs)
{
	unsigned int i;

	for (i = 0; i < nr_irqs; i++)
		imsic_vector_free(vec + i);
}

/*
 * Multi-MSI group affinity records must not lose a CPU just because that CPU
 * happened to be offline when the group was last configured.
 *
 * CPU hotplug calls ->irq_set_affinity() with the recorded affinity minus the
 * dying CPUs, and the broke-affinity fallback passes a snapshot of
 * cpu_online_mask. IRQ_SET_MASK_OK_NOCOPY then makes that trimmed mask the
 * recorded one, because the generic IRQ core deliberately does not write the
 * raw request back for a group whose single MSI message can only be rewritten
 * through its base member. The loss is permanent: irq_restore_affinity_of_irq()
 * only re-arms a group when the returning CPU is still part of the recorded
 * affinity, so a CPU which was offline at that moment is gone for good and the
 * mask keeps shrinking by one CPU per hotplug round until the group can no
 * longer be migrated at all.
 *
 * Keep the recorded mask when every CPU which disappeared from @mask_val is
 * offline, because then nothing was dropped on purpose. Adopt @mask_val when an
 * online CPU was dropped, which means the caller is really changing policy.
 * Adopt @mask_val as well when it contains a CPU which is not part of the
 * record yet, because a caller asking for a CPU that was never recorded can
 * only be widening its policy, while CPU hotplug and the broke-affinity
 * fallback only ever hand down masks which are derived from the record itself.
 * The record is only kept while it still has an online CPU, so that the generic
 * broke-affinity fallback of a group which was narrowed down to a single CPU
 * keeps working after that CPU went away.
 */
static void imsic_group_affinity_mask(struct irq_data *d,
				      const struct cpumask *mask_val,
				      struct cpumask *group_mask)
{
	struct cpumask recorded, dropped, added;

	cpumask_copy(&recorded, irq_data_get_affinity_mask(d));
	cpumask_andnot(&dropped, &recorded, mask_val);
	cpumask_andnot(&added, mask_val, &recorded);
	if (!cpumask_empty(&dropped) &&
	    cpumask_empty(&added) &&
	    !cpumask_intersects(&dropped, cpu_online_mask) &&
	    cpumask_intersects(&recorded, cpu_online_mask))
		cpumask_copy(group_mask, &recorded);
	else
		cpumask_copy(group_mask, mask_val);
}

/*
 * PCI Multi-MSI encodes the vector index in the MSI data, so a group can never
 * hold more than 32 members.
 */
#define IMSIC_MAX_GROUP_MEMBERS	32

static int imsic_irq_set_affinity_range(struct irq_data *d,
					struct imsic_vector *old_vec,
					const struct cpumask *mask_val)
{
	struct imsic_vector *new_base, tmp_vec;
	struct irq_data *base_d, *members[IMSIC_MAX_GROUP_MEMBERS];
	struct cpumask group_mask, online_mask;
	unsigned int align_order, base_irq, i, nr_irqs, offset;
	unsigned int old_cpu = old_vec->cpu, old_base = old_vec->group_base;

	/*
	 * imsic_vector_move() below hands the old members over to the local
	 * synchronization which frees them, and imsic_vector_free() clears
	 * group_base of the member which triggered this move. Keep the old CPU
	 * and the old group base in local variables so that the loops below
	 * always operate on the group this move started from.
	 */
	nr_irqs = old_vec->group_size;
	offset = old_vec->local_id - old_base;
	base_irq = old_vec->irq - offset;
	align_order = ilog2(nr_irqs);
	if (!is_power_of_2(nr_irqs))
		align_order++;

	/*
	 * The whole group is one logical interrupt, so the request of the
	 * member which triggered this change is adopted for the entire group
	 * and published on every member below. Intersecting it with the
	 * affinity recorded by the other members would look desirable, but it
	 * cannot work: the members are migrated one by one by the CPU hotplug
	 * code, so the first member which finds a new range already rewrites
	 * the effective affinity of the whole group and the intersection with
	 * the still stale siblings would degrade into the broke-affinity
	 * fallback.
	 */
	imsic_group_affinity_mask(d, mask_val, &group_mask);

	for (i = 0; i < nr_irqs; i++) {
		struct imsic_vector *old_member;

		old_member = imsic_vector_from_local_id(old_cpu, old_base + i);
		if (WARN_ON_ONCE(!old_member || old_member->irq != base_irq + i))
			return -EINVAL;

		if (!imsic_vector_try_complete_move(old_member))
			return -EBUSY;
	}

	/*
	 * irq_do_set_affinity() already intersects the requested mask with
	 * cpu_online_mask before invoking this callback (unless the caller
	 * passes @force, which the CPU hotplug path deliberately does not),
	 * so @mask_val cannot contain an offline CPU in the first place and
	 * the recorded affinity of the group is necessarily the online
	 * subset. Re-intersecting here is therefore only a safety net, but
	 * the allocation must never be handed an empty mask.
	 */
	cpumask_and(&online_mask, &group_mask, cpu_online_mask);
	if (cpumask_empty(&online_mask)) {
		pr_warn_ratelimited("IRQ %u: Multi-MSI group %u..%u has no online CPU left\n",
				    d->irq, base_irq, base_irq + nr_irqs - 1);
		return -EINVAL;
	}

	new_base = imsic_vector_alloc_range(base_irq, nr_irqs, align_order,
					    &online_mask);
	if (!new_base)
		return -ENOSPC;

	base_d = irq_get_irq_data(base_irq);
	if (WARN_ON_ONCE(!base_d)) {
		imsic_vector_free_range(new_base, nr_irqs);
		return -EINVAL;
	}

	/*
	 * irq_domain_get_irq_data() returns NULL when a sibling mapping is
	 * gone, and the shared MSI message must not be rewritten before the
	 * whole group is known to be addressable: imsic_msi_update_msg() below
	 * programs the device with the new range, so a member discovered to be
	 * missing afterwards would leave the device and part of the group
	 * pointing at different vectors with no way back. Validate every
	 * member first and keep the commit below infallible.
	 */
	if (WARN_ON_ONCE(nr_irqs > IMSIC_MAX_GROUP_MEMBERS)) {
		imsic_vector_free_range(new_base, nr_irqs);
		return -EINVAL;
	}

	/*
	 * Pin the descriptors found here and reuse them below instead of
	 * looking them up again. affinity_lock does not serialize against an
	 * MSI-domain teardown of a sibling, so a second lookup performed after
	 * imsic_msi_update_msg() could return NULL and dereferencing it would
	 * leave the device and part of the group on different vectors. With
	 * the descriptors pinned, the commit below cannot fail half-way.
	 */
	for (i = 0; i < nr_irqs; i++) {
		members[i] = irq_domain_get_irq_data(d->domain, base_irq + i);
		if (WARN_ON_ONCE(!members[i])) {
			imsic_vector_free_range(new_base, nr_irqs);
			return -EINVAL;
		}
	}

	if (!irq_can_move_in_process_context(d) &&
	    new_base->local_id != old_base) {
		tmp_vec.cpu = old_cpu;
		tmp_vec.local_id = new_base->local_id;
		imsic_msi_update_msg(base_d, &tmp_vec);
	}

	imsic_msi_update_msg(base_d, new_base);

	for (i = 0; i < nr_irqs; i++) {
		struct imsic_vector *old_member, *new_member = new_base + i;
		struct irq_data *member_d = members[i];

		old_member = imsic_vector_from_local_id(old_cpu, old_base + i);
		member_d->chip_data = new_member;

		/*
		 * Publish the common group mask on every member so that the
		 * recorded affinity keeps describing the placement of the whole
		 * group. IRQ_SET_MASK_OK_NOCOPY below stops the generic IRQ core
		 * from overwriting the value of the triggering member with the raw
		 * request, which may be wider than what the group agreed on.
		 */
		irq_data_update_affinity(member_d, &group_mask);
		irq_data_update_effective_affinity(member_d,
						   cpumask_of(new_member->cpu));
		imsic_vector_move(old_member, new_member);
	}

	if (old_cpu == smp_processor_id())
		imsic_local_sync_all(false);

	return IRQ_SET_MASK_OK_NOCOPY;
}

/*
 * Publish @mask on every member of the group @d belongs to. Used when the group
 * does not have to move, so that reporting and the next hotplug decision do not
 * depend on which member happened to be configured last.
 */
static void imsic_irq_set_affinity_group(struct irq_data *d,
					 const struct cpumask *mask)
{
	struct imsic_vector *vec = irq_data_get_irq_chip_data(d);
	struct cpumask group_mask;
	unsigned int base_irq, i, nr_irqs, offset;

	if (WARN_ON_ONCE(!vec))
		return;

	nr_irqs = vec->group_size;
	offset = vec->local_id - vec->group_base;
	base_irq = vec->irq - offset;

	imsic_group_affinity_mask(d, mask, &group_mask);

	for (i = 0; i < nr_irqs; i++) {
		struct irq_data *member_d;

		member_d = irq_domain_get_irq_data(d->domain, base_irq + i);
		if (WARN_ON_ONCE(!member_d))
			return;
		irq_data_update_affinity(member_d, &group_mask);
	}
}

static int imsic_irq_set_affinity(struct irq_data *d, const struct cpumask *mask_val,
				  bool force)
{
	struct imsic_vector *old_vec, *new_vec;
	struct imsic_vector tmp_vec;
	unsigned long flags;
	int ret;

	/*
	 * Requirements for the downstream irqdomains (or devices):
	 *
	 * 1) Downstream irqdomains (or devices) with atomic MSI update can
	 *    happily do imsic_irq_set_affinity() in the process-context on
	 *    any CPU so the irqchip of such irqdomains must not set the
	 *    IRQCHIP_MOVE_DEFERRED flag.
	 *
	 * 2) Downstream irqdomains (or devices) with non-atomic MSI update
	 *    must use imsic_irq_set_affinity() in nterrupt-context upon
	 *    the next device interrupt so the irqchip of such irqdomains
	 *    must set the IRQCHIP_MOVE_DEFERRED flag.
	 */

	/*
	 * The members of a Multi-MSI group share one MSI message, so the
	 * affinity of a member can only be changed together with the affinity
	 * of all the other members of the group. The descriptor lock of the
	 * generic IRQ core only serializes the member which triggered this
	 * change against itself, hence take the per-IMSIC lock to serialize
	 * the group handling against affinity changes of the other members as
	 * well as against CPU hotplug migrating the group. The chip callbacks
	 * which resolve the vector hold the same lock, so it also protects the
	 * chip_data read below against a concurrent group migration.
	 */
	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);

	old_vec = irq_data_get_irq_chip_data(d);
	if (WARN_ON(!old_vec)) {
		ret = -ENOENT;
		goto out_unlock;
	}

	/*
	 * A Multi-MSI group is allocated as a consecutive, naturally
	 * aligned range of local IDs on a single CPU and the device has
	 * only one MSI message for the whole group: the message data of
	 * the N-th interrupt is derived from "group base data + N".
	 * Moving one member to another CPU (or to another local ID)
	 * therefore breaks the addressing of all other members and the
	 * affected queues never receive an interrupt again, while
	 * pci_msi_domain_write_msg() can only ever rewrite the message
	 * for the first interrupt of the group. Keep the allowed affinity
	 * mask wider than the current target CPU, so CPU hotplug can move
	 * the whole group away from a dying CPU. If no suitable target range
	 * exists, return the allocation error and let the generic IRQ hotplug
	 * path apply its normal failure policy.
	 */
	if (old_vec->group_size > 1) {
		if (cpumask_test_cpu(old_vec->cpu, mask_val)) {
			/*
			 * No hardware move is needed, but the group is one
			 * logical interrupt: publish the request on every
			 * member so that all of them report the same requested
			 * affinity. IRQ_SET_MASK_OK_NOCOPY keeps the generic IRQ
			 * core from writing the request back to the triggering
			 * member only.
			 */
			imsic_irq_set_affinity_group(d, mask_val);
			ret = IRQ_SET_MASK_OK_NOCOPY;
		} else {
			ret = imsic_irq_set_affinity_range(d, old_vec, mask_val);
		}

		goto out_unlock;
	}

	/* If old vector cpu belongs to the target cpumask then do nothing */
	if (cpumask_test_cpu(old_vec->cpu, mask_val)) {
		ret = IRQ_SET_MASK_OK_DONE;
		goto out_unlock;
	}

	/* If move is already in-flight then return failure */
	if (!imsic_vector_try_complete_move(old_vec)) {
		ret = -EBUSY;
		goto out_unlock;
	}

	/* Get a new vector on the desired set of CPUs */
	new_vec = imsic_vector_alloc(old_vec->irq, mask_val);
	if (!new_vec) {
		ret = -ENOSPC;
		goto out_unlock;
	}

	/*
	 * Device having non-atomic MSI update might see an intermediate
	 * state when changing target IMSIC vector from one CPU to another.
	 *
	 * To avoid losing interrupt to such intermediate state, do the
	 * following (just like x86 APIC):
	 *
	 * 1) First write a temporary IMSIC vector to the device which
	 * has MSI address same as the old IMSIC vector but MSI data
	 * matches the new IMSIC vector.
	 *
	 * 2) Next write the new IMSIC vector to the device.
	 *
	 * Based on the above, __imsic_local_sync() must check pending
	 * status of both old MSI data and new MSI data on the old CPU.
	 */
	if (!irq_can_move_in_process_context(d) &&
	    new_vec->local_id != old_vec->local_id) {
		/* Setup temporary vector */
		tmp_vec.cpu = old_vec->cpu;
		tmp_vec.local_id = new_vec->local_id;

		/* Point device to the temporary vector */
		imsic_msi_update_msg(irq_get_irq_data(d->irq), &tmp_vec);
	}

	/* Point device to the new vector */
	imsic_msi_update_msg(irq_get_irq_data(d->irq), new_vec);

	/* Update irq descriptors with the new vector */
	d->chip_data = new_vec;

	/* Update effective affinity */
	irq_data_update_effective_affinity(d, cpumask_of(new_vec->cpu));

	/* Move state of the old vector to the new vector */
	imsic_vector_move(old_vec, new_vec);

	ret = IRQ_SET_MASK_OK_DONE;

out_unlock:
	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);

	return ret;
}

static void imsic_irq_force_complete_move(struct irq_data *d)
{
	struct imsic_vector *mvec, *vec;
	unsigned int cpu = smp_processor_id();
	unsigned long flags;

	/*
	 * The in-flight move cleaned up below can also be completed by a
	 * concurrent affinity change of another member of the same Multi-MSI
	 * group, so serialize against imsic_irq_set_affinity().
	 */
	raw_spin_lock_irqsave(&imsic->affinity_lock, flags);

	vec = irq_data_get_irq_chip_data(d);
	if (WARN_ON(!vec))
		goto out_unlock;

	/* Do nothing if there is no in-flight move */
	mvec = imsic_vector_get_move(vec);
	if (!mvec)
		goto out_unlock;

	/* Do nothing if the old IMSIC vector does not belong to current CPU */
	if (mvec->cpu != cpu)
		goto out_unlock;

	/*
	 * The best we can do is force cleanup the old IMSIC vector.
	 *
	 * The challenges over here are same as x86 vector domain so
	 * refer to the comments in irq_force_complete_move() function
	 * implemented at arch/x86/kernel/apic/vector.c.
	 */

	/* Force cleanup in-flight move */
	pr_info("IRQ fixup: irq %d move in progress, old vector cpu %d local_id %d\n",
		d->irq, mvec->cpu, mvec->local_id);
	imsic_vector_force_move_cleanup(vec);

out_unlock:
	raw_spin_unlock_irqrestore(&imsic->affinity_lock, flags);
}
#endif

static struct irq_chip imsic_irq_base_chip = {
	.name				= "IMSIC",
	.irq_mask			= imsic_irq_mask,
	.irq_unmask			= imsic_irq_unmask,
#ifdef CONFIG_SMP
	.irq_set_affinity		= imsic_irq_set_affinity,
	.irq_force_complete_move	= imsic_irq_force_complete_move,
#endif
	.irq_retrigger			= imsic_irq_retrigger,
	.irq_ack			= imsic_irq_ack,
	.irq_compose_msi_msg		= imsic_irq_compose_msg,
	.flags				= IRQCHIP_SKIP_SET_WAKE | IRQCHIP_MASK_ON_SUSPEND,
};

static int imsic_irq_domain_alloc(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs, void *args)
{
	msi_alloc_info_t *info = args;
	struct imsic_vector *vec;
	struct cpumask cpu_mask;
	unsigned int i;

#ifdef CONFIG_SPACEMIT_HMP
	/* try allocate irq domain from online regular cpus as default */
	if (!hmp_get_cpumask(&cpu_mask, HMP_REGULAR))
		cpumask_and(&cpu_mask, cpu_online_mask, &cpu_mask);
	else
		cpumask_copy(&cpu_mask, cpu_online_mask);
#else
	cpumask_copy(&cpu_mask, cpu_online_mask);
#endif

	if (nr_irqs > 1) {
		unsigned int align_order = ilog2(nr_irqs);
		bool is_multi_msi = info && info->desc && dev_is_pci(info->desc->dev) &&
				    !info->desc->pci.msi_attrib.is_msix &&
				    info->desc->nvec_used == nr_irqs;

		/*
		 * Multi-MSI requires consecutive, naturally aligned
		 * interrupt IDs (PCIe spec requirement).
		 */
		if (!is_power_of_2(nr_irqs))
			align_order++;

		vec = imsic_vector_alloc_range(virq, nr_irqs, align_order,
					       &cpu_mask);
		if (!vec)
			return -ENOSPC;

		if (!is_multi_msi)
			imsic_vector_clear_group(vec, nr_irqs);

		for (i = 0; i < nr_irqs; i++) {
			struct imsic_vector *v = vec + i;
			struct irq_data *irqd;

			irq_domain_set_info(domain, virq + i, virq + i,
					    &imsic_irq_base_chip, v,
					    handle_edge_irq, NULL, NULL);
			irq_set_noprobe(virq + i);

			/*
			 * A single non MSI-X PCI MSI descriptor covering the whole
			 * range is a Multi-MSI group. Keep the allowed IRQ affinity
			 * mask wide enough for CPU hotplug to migrate the group, but
			 * expose the actual target through the effective affinity.
			 * Batched allocations of standalone descriptors, e.g. MSI-X,
			 * must stay independently movable.
			 */
			irqd = irq_get_irq_data(virq + i);
			irq_data_update_affinity(irqd, &cpu_mask);
			irq_data_update_effective_affinity(irqd,
							   cpumask_of(v->cpu));
			irqd_set_single_target(irqd);
			irqd_set_affinity_on_activate(irqd);
		}
	} else {
		vec = imsic_vector_alloc(virq, &cpu_mask);
		if (!vec)
			return -ENOSPC;

		irq_domain_set_info(domain, virq, virq, &imsic_irq_base_chip,
				    vec, handle_edge_irq, NULL, NULL);
		irq_set_noprobe(virq);
		irq_set_affinity(virq, &cpu_mask);
		irq_data_update_effective_affinity(
			irq_get_irq_data(virq), cpumask_of(vec->cpu));
	}

	return 0;
}

static void imsic_irq_domain_free(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs)
{
	unsigned int i;

	for (i = 0; i < nr_irqs; i++) {
		struct irq_data *d = irq_domain_get_irq_data(domain, virq + i);

		if (d)
			imsic_vector_free(irq_data_get_irq_chip_data(d));
	}
	irq_domain_free_irqs_parent(domain, virq, nr_irqs);
}

#ifdef CONFIG_GENERIC_IRQ_DEBUGFS
static void imsic_irq_debug_show(struct seq_file *m, struct irq_domain *d,
				 struct irq_data *irqd, int ind)
{
	if (!irqd) {
		imsic_vector_debug_show_summary(m, ind);
		return;
	}

	imsic_vector_debug_show(m, irq_data_get_irq_chip_data(irqd), ind);
}
#endif

static const struct irq_domain_ops imsic_base_domain_ops = {
	.alloc		= imsic_irq_domain_alloc,
	.free		= imsic_irq_domain_free,
	.select		= msi_lib_irq_domain_select,
#ifdef CONFIG_GENERIC_IRQ_DEBUGFS
	.debug_show	= imsic_irq_debug_show,
#endif
};

static bool imsic_init_dev_msi_info(struct device *dev, struct irq_domain *domain,
				    struct irq_domain *real_parent, struct msi_domain_info *info)
{
	if (!msi_lib_init_dev_msi_info(dev, domain, real_parent, info))
		return false;

	switch (info->bus_token) {
	case DOMAIN_BUS_PCI_DEVICE_MSI:
	case DOMAIN_BUS_PCI_DEVICE_MSIX:
		info->chip->flags |= IRQCHIP_MOVE_DEFERRED;
		break;
	default:
		break;
	}

	return true;
}

static const struct msi_parent_ops imsic_msi_parent_ops = {
	.supported_flags	= MSI_GENERIC_FLAGS_MASK |
				  MSI_FLAG_PCI_MSIX |
				  MSI_FLAG_MULTI_PCI_MSI,
	.required_flags		= MSI_FLAG_USE_DEF_DOM_OPS |
				  MSI_FLAG_USE_DEF_CHIP_OPS |
				  MSI_FLAG_PCI_MSI_MASK_PARENT,
	.chip_flags		= MSI_CHIP_FLAG_SET_ACK,
	.bus_select_token	= DOMAIN_BUS_NEXUS,
	.bus_select_mask	= MATCH_PCI_MSI | MATCH_PLATFORM_MSI,
	.init_dev_msi_info	= imsic_init_dev_msi_info,
};

int imsic_irqdomain_init(void)
{
	struct irq_domain_info info = {
		.ops		= &imsic_base_domain_ops,
		.host_data	= imsic,
	};
	struct imsic_global_config *global;

	if (!imsic || !imsic->fwnode) {
		pr_err("early driver not probed\n");
		return -ENODEV;
	}

	if (imsic->base_domain) {
		pr_err("%pfwP: irq domain already created\n", imsic->fwnode);
		return -ENODEV;
	}

	/* Create Base IRQ domain */
	info.fwnode = imsic->fwnode,
	imsic->base_domain = msi_create_parent_irq_domain(&info, &imsic_msi_parent_ops);
	if (!imsic->base_domain) {
		pr_err("%pfwP: failed to create IMSIC base domain\n", imsic->fwnode);
		return -ENOMEM;
	}

	global = &imsic->global;
	pr_info("%pfwP:  hart-index-bits: %d,  guest-index-bits: %d\n",
		imsic->fwnode, global->hart_index_bits, global->guest_index_bits);
	pr_info("%pfwP: group-index-bits: %d, group-index-shift: %d\n",
		imsic->fwnode, global->group_index_bits, global->group_index_shift);
	pr_info("%pfwP: per-CPU IDs %d at base address %pa\n",
		imsic->fwnode, global->nr_ids, &global->base_addr);
	pr_info("%pfwP: total %d interrupts available\n",
		imsic->fwnode, num_possible_cpus() * (global->nr_ids - 1));

	return 0;
}

static int imsic_platform_probe_common(struct fwnode_handle *fwnode)
{
	if (imsic && imsic->fwnode != fwnode) {
		pr_err("%pfwP: fwnode mismatch\n", fwnode);
		return -ENODEV;
	}

	return imsic_irqdomain_init();
}

static int imsic_platform_dt_probe(struct platform_device *pdev)
{
	return imsic_platform_probe_common(pdev->dev.fwnode);
}

#ifdef CONFIG_ACPI

/*
 *  On ACPI based systems, PCI enumeration happens early during boot in
 *  acpi_scan_init(). PCI enumeration expects MSI domain setup before
 *  it calls pci_set_msi_domain(). Hence, unlike in DT where
 *  imsic-platform drive probe happens late during boot, ACPI based
 *  systems need to setup the MSI domain early.
 */
int imsic_platform_acpi_probe(struct fwnode_handle *fwnode)
{
	return imsic_platform_probe_common(fwnode);
}

#endif

static const struct of_device_id imsic_platform_match[] = {
	{ .compatible = "riscv,imsics" },
	{}
};

static struct platform_driver imsic_platform_driver = {
	.driver = {
		.name		= "riscv-imsic",
		.of_match_table	= imsic_platform_match,
	},
	.probe = imsic_platform_dt_probe,
};
builtin_platform_driver(imsic_platform_driver);
