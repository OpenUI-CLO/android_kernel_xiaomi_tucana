/* Copyright (c) 2016-2017, 2020, The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <soc/qcom/service-locator.h>
#include <soc/qcom/service-notifier.h>
#include "audio_pdr.h"

static struct pd_qmi_client_data audio_pdr_services[AUDIO_PDR_DOMAIN_MAX] = {
	{	/* AUDIO_PDR_DOMAIN_ADSP */
		.client_name = "audio_pdr_adsp",
		.service_name = "avs/audio"
	}
};

/* The domain of avs/audio that hosts the audio PD, as in adsprpc.c */
#define AUDIO_PDR_ADSP_DOMAIN_NAME "msm/adsp/audio_pd"

struct srcu_notifier_head audio_pdr_cb_list;

/*
 * The service locator answers only once. audio_pdr_lock makes that answer
 * and a registration on audio_pdr_cb_list mutually exclusive, so a client
 * gets the framework state exactly once: from the chain if it registered
 * before the answer, from audio_pdr_register() if it registered after.
 * The lock is held while the clients are called; they must not call
 * audio_pdr_register() or audio_pdr_deregister() from their callback.
 */
static DEFINE_MUTEX(audio_pdr_lock);
static bool audio_pdr_state_known;
static unsigned long audio_pdr_state = AUDIO_PDR_FRAMEWORK_DOWN;

/*
 * Own copy of the domain returned by the service locator, which frees its
 * list as soon as audio_pdr_locator_callback() returns: the entry named
 * AUDIO_PDR_ADSP_DOMAIN_NAME, or the first one if none is. The lock is a
 * leaf: audio_pdr_service_register() is called by the clients from inside
 * their framework callback, that is, with audio_pdr_lock held.
 */
static DEFINE_MUTEX(audio_pdr_domain_lock);
static struct servreg_loc_entry_v01 audio_pdr_domains[AUDIO_PDR_DOMAIN_MAX];
static bool audio_pdr_domain_valid[AUDIO_PDR_DOMAIN_MAX];

static int audio_pdr_locator_callback(struct notifier_block *this,
				      unsigned long opcode, void *data)
{
	struct pd_qmi_client_data *pd = data;
	unsigned long pdr_state = AUDIO_PDR_FRAMEWORK_DOWN;
	struct servreg_loc_entry_v01 *domain;
	int i;

	if (opcode == LOCATOR_DOWN) {
		pr_debug("%s: Service %s is down!", __func__,
			audio_pdr_services[AUDIO_PDR_DOMAIN_ADSP].
			service_name);
		goto done;
	}

	if (pd->total_domains > 0 && pd->domain_list) {
		domain = &pd->domain_list[0];
		for (i = 0; i < pd->total_domains; i++) {
			if (!strcmp(pd->domain_list[i].name,
				    AUDIO_PDR_ADSP_DOMAIN_NAME)) {
				domain = &pd->domain_list[i];
				break;
			}
		}
		mutex_lock(&audio_pdr_domain_lock);
		audio_pdr_domains[AUDIO_PDR_DOMAIN_ADSP] = *domain;
		audio_pdr_domain_valid[AUDIO_PDR_DOMAIN_ADSP] = true;
		mutex_unlock(&audio_pdr_domain_lock);
		pdr_state = AUDIO_PDR_FRAMEWORK_UP;
		pr_info("%s: Service %s: state %lu, total domains %d, using %s, instance %u\n",
			__func__,
			audio_pdr_services[AUDIO_PDR_DOMAIN_ADSP].service_name,
			pdr_state, pd->total_domains, domain->name,
			domain->instance_id);
	} else
		pr_err("%s: Service %s returned invalid total domains %d",
			__func__,
			audio_pdr_services[AUDIO_PDR_DOMAIN_ADSP].service_name,
			pd->total_domains);
done:
	mutex_lock(&audio_pdr_lock);
	audio_pdr_state = pdr_state;
	audio_pdr_state_known = true;
	srcu_notifier_call_chain(&audio_pdr_cb_list, pdr_state, NULL);
	mutex_unlock(&audio_pdr_lock);
	return NOTIFY_OK;
}

static struct notifier_block audio_pdr_locator_nb = {
	.notifier_call = audio_pdr_locator_callback,
	.priority = 0,
};

/**
 * audio_pdr_register -
 *        register to PDR framework
 *
 * @nb: notifier block
 *
 * If the service locator has already answered, @nb is called with the
 * framework state before this function returns.
 *
 * Returns 0 on success or error on failure
 */
int audio_pdr_register(struct notifier_block *nb)
{
	int ret;

	if (nb == NULL) {
		pr_err("%s: Notifier block is NULL\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&audio_pdr_lock);
	ret = srcu_notifier_chain_register(&audio_pdr_cb_list, nb);
	if (!ret && audio_pdr_state_known) {
		pr_info("%s: PDR framework state %lu was already known\n",
			__func__, audio_pdr_state);
		nb->notifier_call(nb, audio_pdr_state, NULL);
	}
	mutex_unlock(&audio_pdr_lock);
	return ret;
}
EXPORT_SYMBOL(audio_pdr_register);

/**
 * audio_pdr_deregister -
 *        Deregister from PDR framework
 *
 * @nb: notifier block
 *
 * Returns 0 on success or error on failure
 */
int audio_pdr_deregister(struct notifier_block *nb)
{
	int ret;

	if (nb == NULL) {
		pr_err("%s: Notifier block is NULL\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&audio_pdr_lock);
	ret = srcu_notifier_chain_unregister(&audio_pdr_cb_list, nb);
	mutex_unlock(&audio_pdr_lock);
	return ret;
}
EXPORT_SYMBOL(audio_pdr_deregister);

void *audio_pdr_service_register(int domain_id,
				 struct notifier_block *nb, int *curr_state)
{
	struct servreg_loc_entry_v01 domain;
	bool valid;
	void *handle;

	if ((domain_id < 0) ||
	    (domain_id >= AUDIO_PDR_DOMAIN_MAX)) {
		pr_err("%s: Invalid service ID %d\n", __func__, domain_id);
		return ERR_PTR(-EINVAL);
	}

	mutex_lock(&audio_pdr_domain_lock);
	valid = audio_pdr_domain_valid[domain_id];
	domain = audio_pdr_domains[domain_id];
	mutex_unlock(&audio_pdr_domain_lock);
	if (!valid) {
		pr_err("%s: No domain known yet for service ID %d\n",
			__func__, domain_id);
		return ERR_PTR(-ENODEV);
	}

	handle = service_notif_register_notifier(domain.name,
						 domain.instance_id,
						 nb, curr_state);
	if (IS_ERR_OR_NULL(handle)) {
		pr_err("%s: Failed to register for service %s, instance %d\n",
			__func__, domain.name, domain.instance_id);
	}
	return handle;
}
EXPORT_SYMBOL(audio_pdr_service_register);

int audio_pdr_service_deregister(void *service_handle,
	struct notifier_block *nb)
{
	int ret;

	if (service_handle == NULL) {
		pr_err("%s: service handle is NULL\n", __func__);
		ret = -EINVAL;
		goto done;
	}

	ret = service_notif_unregister_notifier(
		service_handle, nb);
	if (ret < 0)
		pr_err("%s: Failed to deregister service ret %d\n",
			__func__, ret);
done:
	return ret;
}
EXPORT_SYMBOL(audio_pdr_service_deregister);

static int __init audio_pdr_subsys_init(void)
{
	srcu_init_notifier_head(&audio_pdr_cb_list);
	return 0;
}

static int __init audio_pdr_late_init(void)
{
	int ret;

	audio_pdr_subsys_init();

	ret = get_service_location(
		audio_pdr_services[AUDIO_PDR_DOMAIN_ADSP].client_name,
		audio_pdr_services[AUDIO_PDR_DOMAIN_ADSP].service_name,
		&audio_pdr_locator_nb);
	if (ret < 0) {
		pr_err("%s get_service_location failed ret %d\n",
			__func__, ret);
		mutex_lock(&audio_pdr_lock);
		audio_pdr_state = AUDIO_PDR_FRAMEWORK_DOWN;
		audio_pdr_state_known = true;
		srcu_notifier_call_chain(&audio_pdr_cb_list,
					 AUDIO_PDR_FRAMEWORK_DOWN, NULL);
		mutex_unlock(&audio_pdr_lock);
	}

	return ret;
}
module_init(audio_pdr_late_init);

static void __exit audio_pdr_late_exit(void)
{
}
module_exit(audio_pdr_late_exit);

MODULE_DESCRIPTION("PDR framework driver");
MODULE_LICENSE("GPL v2");
