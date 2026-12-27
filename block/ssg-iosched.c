/*
 * SSG-style (SamSung Generic inspired) I/O scheduler for Linux 4.4 legacy block layer.
 *
 * Adapted for legacy elevator_ops (non blk-mq-sched) kernels such as msm-4.4:
 *  - Lightweight sector-sorted RB-tree per data direction for merging and
 *    sequential dispatch.
 *  - Separate SYNC / ASYNC FIFO lists for READ and WRITE to prioritize
 *    synchronous reads (UI, app launch, page faults) with low CPU overhead.
 *  - Deadline expiration and writes_starved control to prevent write starvation.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/blkdev.h>
#include <linux/elevator.h>
#include <linux/bio.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/compiler.h>
#include <linux/rbtree.h>

enum {
	SSG_ASYNC = 0,
	SSG_SYNC  = 1,
};

static const int ssg_read_expire    = HZ / 2;	/* 500 ms */
static const int ssg_write_expire   = 5 * HZ;	/* 5000 ms */
static const int ssg_writes_starved = 2;	/* max read batches before write */
static const int ssg_fifo_batch     = 16;	/* sequential batch size */

struct ssg_data {
	struct rb_root sort_list[2];
	struct list_head fifo_list[2][2];	/* [SYNC/ASYNC][READ/WRITE] */

	struct request *next_rq[2];
	unsigned int batching;
	sector_t last_sector;
	unsigned int starved;

	/* Tunables */
	int fifo_expire[2];
	int fifo_batch;
	int writes_starved;
	int front_merges;
};

static inline struct rb_root *ssg_rb_root(struct ssg_data *sd, struct request *rq)
{
	return &sd->sort_list[rq_data_dir(rq)];
}

static inline struct request *ssg_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	if (node)
		return rb_entry_rq(node);

	return NULL;
}

static void ssg_add_rq_rb(struct ssg_data *sd, struct request *rq)
{
	elv_rb_add(ssg_rb_root(sd, rq), rq);
}

static inline void ssg_del_rq_rb(struct ssg_data *sd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	if (sd->next_rq[data_dir] == rq)
		sd->next_rq[data_dir] = ssg_latter_request(rq);

	elv_rb_del(ssg_rb_root(sd, rq), rq);
}

static void ssg_add_request(struct request_queue *q, struct request *rq)
{
	struct ssg_data *sd = q->elevator->elevator_data;
	const int data_dir = rq_data_dir(rq);
	const int sync = rq_is_sync(rq) ? SSG_SYNC : SSG_ASYNC;

	ssg_add_rq_rb(sd, rq);

	rq->fifo_time = jiffies + sd->fifo_expire[data_dir];
	list_add_tail(&rq->queuelist, &sd->fifo_list[sync][data_dir]);
}

static void ssg_remove_request(struct request_queue *q, struct request *rq)
{
	struct ssg_data *sd = q->elevator->elevator_data;

	rq_fifo_clear(rq);
	ssg_del_rq_rb(sd, rq);
}

static int ssg_merge(struct request_queue *q, struct request **req,
		     struct bio *bio)
{
	struct ssg_data *sd = q->elevator->elevator_data;
	struct request *__rq;

	if (sd->front_merges) {
		sector_t sector = bio_end_sector(bio);

		__rq = elv_rb_find(&sd->sort_list[bio_data_dir(bio)], sector);
		if (__rq) {
			BUG_ON(sector != blk_rq_pos(__rq));

			if (elv_bio_merge_ok(__rq, bio)) {
				*req = __rq;
				return ELEVATOR_FRONT_MERGE;
			}
		}
	}

	return ELEVATOR_NO_MERGE;
}

static void ssg_merged_request(struct request_queue *q, struct request *req,
			       int type)
{
	struct ssg_data *sd = q->elevator->elevator_data;

	if (type == ELEVATOR_FRONT_MERGE) {
		elv_rb_del(ssg_rb_root(sd, req), req);
		ssg_add_rq_rb(sd, req);
	}
}

static void ssg_merged_requests(struct request_queue *q, struct request *req,
				struct request *next)
{
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before(next->fifo_time, req->fifo_time)) {
			list_move(&req->queuelist, &next->queuelist);
			req->fifo_time = next->fifo_time;
		}
	}

	ssg_remove_request(q, next);
}

static inline void ssg_move_to_dispatch(struct ssg_data *sd, struct request *rq)
{
	struct request_queue *q = rq->q;

	ssg_remove_request(q, rq);
	elv_dispatch_add_tail(q, rq);
}

static void ssg_move_request(struct ssg_data *sd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	sd->next_rq[READ] = NULL;
	sd->next_rq[WRITE] = NULL;
	sd->next_rq[data_dir] = ssg_latter_request(rq);
	sd->last_sector = rq_end_sector(rq);

	ssg_move_to_dispatch(sd, rq);
}

static inline int ssg_check_fifo(struct ssg_data *sd, int sync, int data_dir)
{
	struct request *rq;

	if (list_empty(&sd->fifo_list[sync][data_dir]))
		return 0;

	rq = rq_entry_fifo(sd->fifo_list[sync][data_dir].next);
	return time_after_eq(jiffies, rq->fifo_time);
}

static struct request *ssg_expired_request(struct ssg_data *sd, int data_dir)
{
	if (ssg_check_fifo(sd, SSG_SYNC, data_dir))
		return rq_entry_fifo(sd->fifo_list[SSG_SYNC][data_dir].next);

	if (ssg_check_fifo(sd, SSG_ASYNC, data_dir))
		return rq_entry_fifo(sd->fifo_list[SSG_ASYNC][data_dir].next);

	return NULL;
}

static int ssg_dispatch_requests(struct request_queue *q, int force)
{
	struct ssg_data *sd = q->elevator->elevator_data;
	const bool sync_reads = !list_empty(&sd->fifo_list[SSG_SYNC][READ]);
	const bool async_reads = !list_empty(&sd->fifo_list[SSG_ASYNC][READ]);
	const bool sync_writes = !list_empty(&sd->fifo_list[SSG_SYNC][WRITE]);
	const bool async_writes = !list_empty(&sd->fifo_list[SSG_ASYNC][WRITE]);
	const bool reads = sync_reads || async_reads;
	const bool writes = sync_writes || async_writes;
	struct request *rq;
	int data_dir;
	int sync;

	/* Continue current sequential batch if available */
	if (sd->next_rq[WRITE])
		rq = sd->next_rq[WRITE];
	else
		rq = sd->next_rq[READ];

	if (rq && sd->batching < sd->fifo_batch)
		goto dispatch_request;

	if (reads) {
		BUG_ON(RB_EMPTY_ROOT(&sd->sort_list[READ]));

		if (writes && (sd->starved++ >= sd->writes_starved))
			goto dispatch_writes;

		data_dir = READ;
		sync = sync_reads ? SSG_SYNC : SSG_ASYNC;
		goto dispatch_find_request;
	}

	if (writes) {
dispatch_writes:
		BUG_ON(RB_EMPTY_ROOT(&sd->sort_list[WRITE]));

		sd->starved = 0;
		data_dir = WRITE;
		sync = sync_writes ? SSG_SYNC : SSG_ASYNC;
		goto dispatch_find_request;
	}

	return 0;

dispatch_find_request:
	rq = ssg_expired_request(sd, data_dir);
	if (!rq) {
		if (sd->next_rq[data_dir])
			rq = sd->next_rq[data_dir];
		else
			rq = rq_entry_fifo(sd->fifo_list[sync][data_dir].next);
	}

	sd->batching = 0;

dispatch_request:
	sd->batching++;
	ssg_move_request(sd, rq);

	return 1;
}

static void ssg_exit_queue(struct elevator_queue *e)
{
	struct ssg_data *sd = e->elevator_data;

	BUG_ON(!list_empty(&sd->fifo_list[SSG_SYNC][READ]));
	BUG_ON(!list_empty(&sd->fifo_list[SSG_ASYNC][READ]));
	BUG_ON(!list_empty(&sd->fifo_list[SSG_SYNC][WRITE]));
	BUG_ON(!list_empty(&sd->fifo_list[SSG_ASYNC][WRITE]));

	kfree(sd);
}

static int ssg_init_queue(struct request_queue *q, struct elevator_type *e)
{
	struct ssg_data *sd;
	struct elevator_queue *eq;

	eq = elevator_alloc(q, e);
	if (!eq)
		return -ENOMEM;

	sd = kzalloc_node(sizeof(*sd), GFP_KERNEL, q->node);
	if (!sd) {
		kobject_put(&eq->kobj);
		return -ENOMEM;
	}
	eq->elevator_data = sd;

	INIT_LIST_HEAD(&sd->fifo_list[SSG_SYNC][READ]);
	INIT_LIST_HEAD(&sd->fifo_list[SSG_ASYNC][READ]);
	INIT_LIST_HEAD(&sd->fifo_list[SSG_SYNC][WRITE]);
	INIT_LIST_HEAD(&sd->fifo_list[SSG_ASYNC][WRITE]);
	sd->sort_list[READ] = RB_ROOT;
	sd->sort_list[WRITE] = RB_ROOT;

	sd->fifo_expire[READ] = ssg_read_expire;
	sd->fifo_expire[WRITE] = ssg_write_expire;
	sd->writes_starved = ssg_writes_starved;
	sd->front_merges = 1;
	sd->fifo_batch = ssg_fifo_batch;

	spin_lock_irq(q->queue_lock);
	q->elevator = eq;
	spin_unlock_irq(q->queue_lock);

	return 0;
}

/*
 * sysfs tunables
 */
static ssize_t ssg_var_show(int var, char *page)
{
	return sprintf(page, "%d\n", var);
}

static void ssg_var_store(int *var, const char *page)
{
	char *p = (char *)page;

	*var = simple_strtol(p, &p, 10);
}

#define SHOW_FUNCTION(__FUNC, __VAR, __CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct ssg_data *sd = e->elevator_data;				\
	int __data = __VAR;						\
	if (__CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return ssg_var_show(__data, (page));				\
}
SHOW_FUNCTION(ssg_read_expire_show, sd->fifo_expire[READ], 1);
SHOW_FUNCTION(ssg_write_expire_show, sd->fifo_expire[WRITE], 1);
SHOW_FUNCTION(ssg_writes_starved_show, sd->writes_starved, 0);
SHOW_FUNCTION(ssg_front_merges_show, sd->front_merges, 0);
SHOW_FUNCTION(ssg_fifo_batch_show, sd->fifo_batch, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page,	\
		      size_t count)					\
{									\
	struct ssg_data *sd = e->elevator_data;				\
	int __data;							\
	ssg_var_store(&__data, (page));					\
	if (__data < (MIN))						\
		__data = (MIN);						\
	else if (__data > (MAX))					\
		__data = (MAX);						\
	if (__CONV)							\
		*(__PTR) = msecs_to_jiffies(__data);			\
	else								\
		*(__PTR) = __data;					\
	return count;							\
}
STORE_FUNCTION(ssg_read_expire_store, &sd->fifo_expire[READ], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_write_expire_store, &sd->fifo_expire[WRITE], 0, INT_MAX, 1);
STORE_FUNCTION(ssg_writes_starved_store, &sd->writes_starved, 0, INT_MAX, 0);
STORE_FUNCTION(ssg_front_merges_store, &sd->front_merges, 0, 1, 0);
STORE_FUNCTION(ssg_fifo_batch_store, &sd->fifo_batch, 0, INT_MAX, 0);
#undef STORE_FUNCTION

#define SSG_ATTR(name) \
	__ATTR(name, S_IRUGO | S_IWUSR, ssg_##name##_show, ssg_##name##_store)

static struct elv_fs_entry ssg_attrs[] = {
	SSG_ATTR(read_expire),
	SSG_ATTR(write_expire),
	SSG_ATTR(writes_starved),
	SSG_ATTR(front_merges),
	SSG_ATTR(fifo_batch),
	__ATTR_NULL
};

static struct elevator_type iosched_ssg = {
	.ops = {
		.elevator_merge_fn      = ssg_merge,
		.elevator_merged_fn     = ssg_merged_request,
		.elevator_merge_req_fn  = ssg_merged_requests,
		.elevator_dispatch_fn   = ssg_dispatch_requests,
		.elevator_add_req_fn    = ssg_add_request,
		.elevator_former_req_fn = elv_rb_former_request,
		.elevator_latter_req_fn = elv_rb_latter_request,
		.elevator_init_fn       = ssg_init_queue,
		.elevator_exit_fn       = ssg_exit_queue,
	},
	.elevator_attrs = ssg_attrs,
	.elevator_name  = "ssg",
	.elevator_owner = THIS_MODULE,
};

static int __init ssg_init(void)
{
	return elv_register(&iosched_ssg);
}

static void __exit ssg_exit(void)
{
	elv_unregister(&iosched_ssg);
}

module_init(ssg_init);
module_exit(ssg_exit);

MODULE_AUTHOR("Adapted for Linux 4.4");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("SSG-style legacy IO scheduler");
