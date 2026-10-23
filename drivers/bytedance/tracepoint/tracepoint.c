/*
 * Copyright [2023] - [2023] PICO. All rights reserved.
 * NOTICE: All information contained herein is, and remains the property of PICO.
 * The intellectual and technical concepts contained herein are proprietary to PICO.
 * and may be covered by patents, patents in process, and are protected by trade
 * secret or copyright law. Dissemination of this information or reproduction of
 * this material is strictly forbidden unless prior written permission is obtained
 * from PICO.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/device.h>
#include <linux/timer.h>
#include <linux/err.h>
#include <linux/kobject.h>
#include <soc/qcom/socinfo.h>
#include <soc/qcom/boot_stats.h>
#include <asm-generic/bug.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <asm/system_misc.h>
#include <linux/kthread.h>
#include <linux/sched/clock.h>
#include <linux/delay.h>
#include "tracepoint.h"
#include "tracepoint_DataType.h"
#include <linux/ring_buffer.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <uapi/linux/sched/types.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <asm/local.h>
#include <linux/trace_clock.h>
#include <linux/delay.h>
#include <linux/timekeeping.h>

#ifdef CONFIG_BSP_KMEMIND
#include "../kmem_indicators.h"
#endif

#ifdef CONFIG_BSP_KIOIND
#include "../kio_indicators.h"
#endif

#ifdef CONFIG_PROC_SCHED_METRICS
#include <linux/sched_metrics.h>
#endif

//#ifdef CONFIG_GPU_ONLINE_DATA
#include "../../gpu/msm/kgsl_online_tap.h"
//#endif

#define RB_SIZE			4096*2
#define MAX_TRACE_POINT_SIZE	512
#define _NAME_LEN		8
#define DELTA_READ_TIME		15
#define HEAD_SIZE		sizeof(event_head_t)
#define TMP_BUF_SIZE		4096
#define TMP_BUF_GAP		256
#define MAX_TRACE_POINT_CONTENT_SIZE	(MAX_TRACE_POINT_SIZE-HEAD_SIZE)

#define GETDATA_TIMER_THREAD

static struct ring_buffer *buffer = NULL;
static DEFINE_MUTEX(buffer_lock); // Add lock for buffer
static spinlock_t trigger_lock;

static int rb_writed_len = 0;

static ktime_t last_rb_read_time = 0;
static ktime_t current_rb_data_time = 0;

int read_ringbuffer_to_tempbuf(void);
void *tracepoint_ring_buffer_lock_reserve(struct ring_buffer_event *event, int length, char *event_name, char module_index, char sub_index);
void tracepoint_ring_buffer_commit(void *event);
static int common_getdata_thread(void *arg);

/* all tracepoint modules name should be added in tracepoint.h */
#define KEYWORD(_name) _name##_INDEX,
enum module_index {
#include "tracepoint.h"
};
#undef KEYWORD

typedef struct event_head {
	u64 tstamp;
	char index;		//module_index
	char sub_index;		//module:trace_type
	char event_name[_NAME_LEN];
	char trace_type;	//0: tracepoint 1: error
	int data_len;
} event_head_t;

static char *tp_buffer_sum;		//read ringbuffer to here
static int current_data_len = 0;	// data length has read by thread
static struct task_struct *consumer;
#ifdef GETDATA_TIMER_THREAD
static struct task_struct *common_thread; //read data from other module
#define SLEEP_TIME 5
#else
#define TIMER_SCHED 5000
#define TIMER_FIRST_SCHED 20000
static struct timer_list common_timer;
#endif

/* switch trace on/off */
static int trace_on = 1;
static int kmemind_interval = 2; // frequncy to handle kmemind: (kmemind_interval * 5) seconds
static int kioind_interval = 12;
static int sched_interval = 2; // frequncy to handle sched: (sched * 5) seconds
static int display_interval = 10;
static int kgsl_interval = 2;
static int rb_size = RB_SIZE;

static DECLARE_COMPLETION(data_ready);
static DECLARE_COMPLETION(tmp_data_done);

static struct kobject *k_trace_point = NULL;

typedef struct {
	char *trace_point_name;
	int (*trace_point_set)(void *, int, char);
} trace_point_t;

/* pass in data point, get a buffer from ringbuffer */
#define GET_RESERVED_BUFFER(event_data, buf_len, event_name, module_index, sub_index) \
	struct ring_buffer_event *event;\
	if (trace_on == 0) \
	return 0; \
	event_data = tracepoint_ring_buffer_lock_reserve(event, buf_len, event_name, module_index, sub_index)

/* commit event to rb */
#define COMMIT_BUFFER() tracepoint_ring_buffer_commit(event)


#define KEYWORD(_name)\
	int _name##_trace_point_set(void *trace_content, int e_size, char sub_index);
#include "tracepoint.h"
#undef KEYWORD

/*
 * define the modules options.
 */
#define KEYWORD(_name) \
	[_name] = {.trace_point_name = __stringify(_name), \
		.trace_point_set = _name##_trace_point_set},

static trace_point_t trace_point[TRACE_POINT_MAX] =
{
#include "tracepoint.h"
};
#undef KEYWORD

/* *
 * _name##_trace_point_set - export funtion to modules. this function
 * copy event data to ringbuffer, and fill the head data.
 *
 * @trace_content :event data
 * @e_size : the size of trace_content
 * @sub_index : the module's sub trace_type
 *
 * if the trace_on or modulename_on flag is 0, do nothing.
 * */
#define KEYWORD(_name)\
	int _name##_trace_point_set(void *trace_content, int e_size, char sub_index)\
{\
	void *event_data; \
	GET_RESERVED_BUFFER(event_data, e_size, #_name, _name##_INDEX, sub_index); \
	if (!event_data) \
	return 0; \
	memcpy(event_data, trace_content, e_size);\
	COMMIT_BUFFER();\
	rb_writed_len = e_size + HEAD_SIZE; \
	return 0;\
}\
EXPORT_SYMBOL(_name##_trace_point_set);
#include "tracepoint.h"
#undef KEYWORD

/*
 * show: sys node to read. return the size of buf.
 *
 * after userspace read the data, reset some flag.
 * */
static ssize_t trace_point_show(struct kobject *kobj, struct kobj_attribute *attr, char * buf)
{
	int n = 0;
	event_head_t *temp;
	int temp_len;

	if (current_data_len > TMP_BUF_SIZE) {
		pr_err("data len is out of memory\n");
		current_data_len = TMP_BUF_SIZE;
	}

	temp_len = current_data_len;

	//pr_info("show : len:%d\n", current_data_len);

	mutex_lock(&buffer_lock);
	if (current_data_len > 0) {
		memcpy(buf, (char*)tp_buffer_sum, current_data_len);
		temp = (event_head_t *)buf;
		while (temp_len>0)
		{
			if (!temp)
				break;
			pr_debug("time: %lld, index=%d, sub_index=%d, len=%d\n", temp->tstamp, temp->index, temp->sub_index, temp->data_len);
			temp_len = temp_len - temp->data_len - HEAD_SIZE;
			temp = (event_head_t*)((char*)temp + temp->data_len + HEAD_SIZE);
		}
		n = current_data_len;
		current_data_len = 0;
	}
	mutex_unlock(&buffer_lock);

	complete(&tmp_data_done);

	return n;
}

/*
 * store: store a event data for test
 * */
static ssize_t trace_point_store(struct kobject *kobj, struct kobj_attribute *attr, const char * buf, size_t n)
{
	int i = 0;
	int buf_len;
	char buf_trace[MAX_TRACE_POINT_SIZE] = {'\0'};

	if (n >= MAX_TRACE_POINT_CONTENT_SIZE) {
		pr_err("buf len limit \n");
		return -EINVAL;
	}

	buf_len = MAX_TRACE_POINT_CONTENT_SIZE > n ? n:(MAX_TRACE_POINT_CONTENT_SIZE-1);
	memcpy(buf_trace, buf, buf_len);

	for(; i < TRACE_POINT_MAX && strcmp(trace_point[i].trace_point_name, attr->attr.name)&&++i;);

	trace_point[i].trace_point_set((void *)buf_trace, buf_len, 0); //write data to ringbuffer

	return n;
}

static ssize_t trace_on_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", trace_on);
}

static ssize_t trace_on_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;
	int prev_trace_on = trace_on;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp !=0 && tmp != 1)
		return -EINVAL;

	trace_on = tmp;

	if (trace_on != prev_trace_on) {
		if (trace_on) {
			pr_info("trace_on enable\n");
#ifdef GETDATA_TIMER_THREAD
			if (!common_thread) {
				common_thread = kthread_create(common_getdata_thread,
					NULL, "ts_timer_getdata_thread");
				if (IS_ERR(common_thread))
				{
					common_thread = NULL;
					pr_err("failed to restart getdata_thread\n");
					return -EINVAL;
				}
				wake_up_process(common_thread);
			}
#else
			mod_timer(&common_timer, jiffies + msecs_to_jiffies(TIMER_SCHED));
#endif
			/* need add lock if realloc rb buffer, refine it future.
			if (!buffer)
				buffer = ring_buffer_alloc(rb_size, RB_FL_OVERWRITE);
			*/
		} else {
			pr_info("trace_on disable\n");
#ifdef GETDATA_TIMER_THREAD
			if (common_thread) {
				kthread_stop(common_thread);
				common_thread = NULL;
			}
#else
			del_timer(&common_timer);
#endif
			/* need add lock if free rb buffer, refine it future.
			if (buffer) {
				ring_buffer_free(buffer);
				buffer = NULL;
			}
			*/
		}
	}

	return count;
}

static struct kobj_attribute trace_on_attribute = __ATTR(trace_on, 0664, trace_on_show, trace_on_store);

static ssize_t kmemind_interval_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", kmemind_interval);
}

static ssize_t kmemind_interval_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < 0 || tmp > 10000)
		return -EINVAL;

	kmemind_interval = tmp;

	return count;
}

static struct kobj_attribute kmemind_interval_attribute = __ATTR(kmemind_interval, 0664, kmemind_interval_show, kmemind_interval_store);

static ssize_t kioind_interval_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", kioind_interval);
}

static ssize_t kioind_interval_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < 0 || tmp > 10000)
		return -EINVAL;

	kioind_interval = tmp;

	return count;
}

static struct kobj_attribute kioind_interval_attribute = __ATTR(kioind_interval, 0664, kioind_interval_show, kioind_interval_store);

static ssize_t sched_interval_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", sched_interval);
}

static ssize_t sched_interval_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < 0 || tmp > 10000)
		return -EINVAL;

	sched_interval = tmp;

	return count;
}

static struct kobj_attribute sched_interval_attribute = __ATTR(sched_interval, 0664, sched_interval_show, sched_interval_store);

static ssize_t kgsl_interval_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", kgsl_interval);
}

static ssize_t kgsl_interval_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < 0 || tmp > 10000)
		return -EINVAL;

	kgsl_interval = tmp;

	return count;
}

static struct kobj_attribute kgsl_interval_attribute = __ATTR(kgsl_interval, 0664, kgsl_interval_show, kgsl_interval_store);

static ssize_t display_interval_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	return sprintf(buf, "%d\n", display_interval);
}

static ssize_t display_interval_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < 0 || tmp > 10000)
		return -EINVAL;

	display_interval = tmp;

	return count;
}

static struct kobj_attribute display_interval_attribute = __ATTR(display_interval, 0664, display_interval_show, display_interval_store);

int get_display_interval(void) {
	return display_interval;
}
EXPORT_SYMBOL(get_display_interval);

static ssize_t rb_size_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf) {
	int real_size = 0;
	int cpu;

	if (buffer) {
		for_each_online_cpu(cpu) {
			real_size = ring_buffer_size(buffer, cpu);
			pr_info("cpu %d rb_size = %d\n", cpu, real_size);
		}
	}

	return sprintf(buf, "%d\n", real_size);
}

static ssize_t rb_size_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	int tmp;
	int ret = 0;

	if (sscanf(buf, "%d", &tmp) != 1)
		return -EINVAL;

	if (tmp < SZ_4K || tmp > SZ_1M) // max size: 1M, min size: 4K
		return -EINVAL;

	rb_size = tmp;
	ret = ring_buffer_resize(buffer, rb_size, RING_BUFFER_ALL_CPUS);
	if (ret < 0)
		pr_err("ringbuffer resize fail\n");

	return count;
}

static struct kobj_attribute rb_size_attribute = __ATTR(rb_size, 0664, rb_size_show, rb_size_store);

static unsigned long trigger_time;
static unsigned long next_jiffies;

/* userspace trigger data collection */
static ssize_t trigger_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count) {
	if (common_thread) {
		trigger_time = jiffies;
		spin_lock(&trigger_lock);
		next_jiffies = trigger_time +  msecs_to_jiffies(2*SLEEP_TIME*1000);
		spin_unlock(&trigger_lock);
		wake_up_process(common_thread);
		pr_info("tracepoint start\n");
	}
	//add train time.
	traintime_trace_point_set(NULL, 0, 0);

	return count;
}

static struct kobj_attribute trigger_attribute = __ATTR(trigger, 0664, NULL, trigger_store);

#define KEYWORD(_name) \
	static struct kobj_attribute trace_point##_name##_attr = {   \
		.attr   = {                             \
			.name = __stringify(_name),     \
			.mode = 0644,                   \
		},                                      \
		.show   = trace_point_show,                 \
		.store  = trace_point_store,                \
	};
#include "tracepoint.h"
#undef KEYWORD
#define KEYWORD(_name)\
	[_name] = &trace_point##_name##_attr.attr,

static struct attribute * g[] = {
#include "tracepoint.h"
	&trace_on_attribute.attr,
	&kmemind_interval_attribute.attr,
	&kioind_interval_attribute.attr,
	&sched_interval_attribute.attr,
	&display_interval_attribute.attr,
	&kgsl_interval_attribute.attr,
	&rb_size_attribute.attr,
	&trigger_attribute.attr,
	NULL
};
#undef KEYWORD
static struct attribute_group attr_group = {
	.attrs = g,
};

/*
 * should_read_ringbuffer
 *
 * If the total number is greater than TMP_BUF_SIZE or the time elapsed
 * since the last report to the user space is greater than DELTA seconds,
 * return true.
 * */
bool should_read_ringbuffer()
{
	int delta_time = 0;

	current_rb_data_time = ktime_get();

	delta_time = (current_rb_data_time - last_rb_read_time)/NSEC_PER_SEC; //sencond

	/* 256 is a gap to avoid buf is not enough */
	if ((rb_writed_len > (TMP_BUF_SIZE - TMP_BUF_GAP)) || (delta_time > DELTA_READ_TIME)) {
		return true;
	}

	return false;
}

/*
 * read_rb_stat_reset - reset all write stat 
 * 
 * this function should be called after ringbuffer be consumed
 * */
void read_rb_stat_reset()
{
	last_rb_read_time = current_rb_data_time;
	rb_writed_len = 0;
}

/*
 * read_rb_to_user - consume ringbuffer and return the number of data
 * buf_to_user - the buf to copy
 *
 * this function is called by show_function
 */
int read_rb_to_user(char *buf_to_user)
{
	int cpu;
	struct ring_buffer_event *event;
	event_head_t *entry;
	u64 ts;
	int head_data_len = 0;
	int num_percpu = 0;
	int n = 0;

	//pr_info("%s: %d\n", __func__, smp_processor_id());

	if (!buffer) {
		pr_info("ring buffer is NULL\n");
		return 0;
	}

	for_each_online_cpu(cpu) {
		num_percpu = ring_buffer_entries_cpu(buffer, cpu); //get the num of rb can be consumed.
		if (num_percpu == 0)
			continue;

		//warn: this event is on ringbuffer, not a new buffer, if ringbuffer is full, this data may be wrong.
		//consume all rb-percpu
		while ((event = ring_buffer_consume(buffer, cpu, &ts, NULL)) != NULL) {

			entry = ring_buffer_event_data(event);
			head_data_len = entry->data_len + HEAD_SIZE;

			mutex_lock(&buffer_lock);
			if (n + head_data_len < TMP_BUF_SIZE) {
				memcpy(buf_to_user + n, entry, head_data_len);
				n += head_data_len;
				pr_info("data: %lld, %d, %d, %s, %d\n", entry->tstamp, entry->index, entry->sub_index, entry->event_name, entry->data_len);
			} else {
				pr_info("may be lost data\n");
				mutex_unlock(&buffer_lock);
				return n;
			}
			mutex_unlock(&buffer_lock);
		}
	}

	read_rb_stat_reset();

	return n;
}

int read_ringbuffer_to_tempbuf()
{
	int cpu;
	struct ring_buffer_event *event;
	event_head_t *entry;
	event_head_t *temp;
	u64 ts;
	int head_data_len = 0;
	static ktime_t last_data_time = 0;
	static ktime_t current_data_time = 0;
	int delta_time = 0;
	int num_percpu = 0;
	bool notify = 0;
	unsigned long timeout = 0;

	if (!buffer) {
		pr_info("ring buffer is NULL\n");
		return 0;
	}

	//pr_info("%s: %d\n", __func__, smp_processor_id());
	for_each_online_cpu(cpu) {
		num_percpu = ring_buffer_entries_cpu(buffer, cpu);
		if (num_percpu == 0) {
			continue;
		}

		event = ring_buffer_consume(buffer, cpu, &ts, NULL);
		if (!event) {
			continue;
		}

		entry = ring_buffer_event_data(event);
		head_data_len = entry->data_len + HEAD_SIZE;
		current_data_time = entry->tstamp;
		delta_time = (current_data_time - last_data_time) / NSEC_PER_SEC;

		mutex_lock(&buffer_lock);

		if (current_data_len + head_data_len >= TMP_BUF_SIZE) {
			mutex_unlock(&buffer_lock);
			last_data_time = current_data_time;
			reinit_completion(&tmp_data_done);
			sysfs_notify(k_trace_point, NULL, "trace");
			pr_info("Buffer is full. waiting for data to be read.\n");
			timeout = wait_for_completion_timeout(&tmp_data_done, msecs_to_jiffies(5000));
			if (timeout == 0) { //timeout occured, drop data
				pr_info("read data timeout, drop it\n");
				continue;
			}
			mutex_lock(&buffer_lock);
		}

		temp = (event_head_t *)(tp_buffer_sum + current_data_len);
		memcpy(tp_buffer_sum + current_data_len, entry, head_data_len);
		current_data_len += head_data_len;

		/* TMP_BUF_GAP is a gap to avoid buf is not enough */
		notify = (current_data_len + head_data_len > (TMP_BUF_SIZE - TMP_BUF_GAP)) || (delta_time > DELTA_READ_TIME);
		mutex_unlock(&buffer_lock);

		if (notify) {
			last_data_time = current_data_time;
			reinit_completion(&tmp_data_done);
			sysfs_notify(k_trace_point, NULL, "trace");
			timeout = wait_for_completion_timeout(&tmp_data_done, msecs_to_jiffies(5000));
			if (timeout == 0) { //timeout occured, drop data
				pr_info("read data timeout\n");
			}
		}
	}

	return 0;
}

/*
 * tracepoint_ring_buffer_lock_reserve - get buffer from ring buffer
 * buffer:HEAD + data
 * fill the head info
 *
 * return the data buffer addr, not include the head data.
 */
void * tracepoint_ring_buffer_lock_reserve(struct ring_buffer_event *event, int length, char *event_name, char module_index, char sub_index)
{
	void *entry;
	event_head_t *head;
	struct timespec64 ts;

	int event_len = length+HEAD_SIZE;

	event = ring_buffer_lock_reserve(buffer, event_len);
	if (!event) {
		pr_err("get ringbuffer fail\n");
		return NULL;
	}

	event_len = ring_buffer_event_length(event);
	//pr_info("data_length= %d, event len: %d, index=%d, sub_index = %d\n",length, event_len, module_index, sub_index);

	entry = ring_buffer_event_data(event);

	//fill the head
	head = entry;
	head->data_len = length;
	head->index = module_index;
	head->sub_index = sub_index;
	//memset(head->event_name, '\0', _NAME_LEN);
	//strncpy(head->event_name, event_name, _NAME_LEN);
	//head->tstamp = ktime_get(); //TODO: some module should delete this for low cost.

	ktime_get_real_ts64(&ts); //get wall time
	head->tstamp = ((u64)ts.tv_sec * 1000000000) + ts.tv_nsec;

	return (entry + HEAD_SIZE);
}

/*
 * tracepoint_ring_buffer_commit - commit event to ringbuffer
 * after run this function, buffer can be consumed.
 */
void tracepoint_ring_buffer_commit(void *event)
{

	if (!trace_on) {
		//pr_info("trace_on is off\n");
		return;
	}

	if (!buffer) {
		return;
	}

	ring_buffer_unlock_commit(buffer, event);
	complete(&data_ready);
}

static int ring_buffer_consumer_thread(void *arg)
{
	while (!kthread_should_stop()) {
		wait_for_completion(&data_ready);
#if 0
		if (should_read_ringbuffer())
		{
			sysfs_notify(k_trace_point, NULL, "trace");
			pr_info("it's time to consume ringbuffer\n");
		}
#else
		read_ringbuffer_to_tempbuf();
#endif

	}

	return 0;
}

#ifdef CONFIG_BSP_KMEMIND
extern  struct kmemind *get_all_kmemind(void);
#endif

//#ifdef CONFIG_DISPLAY_IND
extern int display_tear_trace_point_update(void);
extern int display_error_trace_point_update(void);
//#endif

#ifdef GETDATA_TIMER_THREAD
/* read some global data, like meminfo, count 
 * TODO: this will be instead by timer
 * */
static int common_getdata_thread(void *arg)
{
#ifdef CONFIG_BSP_KMEMIND
	struct kmemind *kmemind_ptr = NULL;
	static int kmem_cnt;
#endif
#ifdef CONFIG_BSP_KIOIND
	struct kioind *kioind_ptr = NULL;
	static int kio_cnt;
#endif
#ifdef CONFIG_PROC_SCHED_METRICS
	struct sched_metrics_info *sched_metrics_prt = NULL;
	static int sched_cnt;
#endif
//#ifdef CONFIG_DISPLAY_IND
	static int disp_cnt;
//#endif

//#ifdef CONFIG_GPU_ONLINE_DATA
	const struct kgsl_online_tap *kgsl_tap = NULL;
	static int kgsl_cnt;
//#endif

	while (!kthread_should_stop()) {
		//ssleep(SLEEP_TIME);
		if (time_after(next_jiffies, jiffies)) {
			msleep(jiffies_to_msecs(next_jiffies-jiffies));
		} else {
			spin_lock(&trigger_lock);
			next_jiffies += msecs_to_jiffies(2*SLEEP_TIME*1000);
			spin_unlock(&trigger_lock);
			continue;
		}
		/* if system suspend, reinit next_jiffies */
		if ((jiffies -  next_jiffies) > msecs_to_jiffies(SLEEP_TIME*1000)) {
			spin_lock(&trigger_lock);
			next_jiffies = jiffies;
			spin_unlock(&trigger_lock);
			pr_info("system suspend and resume\n");
		}
#ifdef CONFIG_BSP_KMEMIND
		// handle kmemind
		kmem_cnt++;
		if ((kmem_cnt >= kmemind_interval) && (kmemind_interval != 0)) {
			kmem_cnt = 0;
			pr_debug("handle kmemind info get\n");
			kmemind_ptr = get_all_kmemind();
			if ((kmemind_ptr != NULL)) {
				kmem_trace_point_set((void *)kmemind_ptr, sizeof(struct kmemind), 0);
				memset(kmemind_ptr, 0, sizeof(struct kmemind));
				pr_debug("handle kmemind info done\n");
			}
		}
#endif

#ifdef CONFIG_BSP_KIOIND
		// handle kioind
		kio_cnt++;
		if ((kio_cnt >= kioind_interval) && (kioind_interval != 0)) {
			kio_cnt = 0;
			pr_debug("handle kioind info get\n");
			kioind_ptr = get_all_kioind();
			if ((kioind_ptr != NULL)) {
				kio_trace_point_set((void *)kioind_ptr, sizeof(struct kioind), 0);
				memset(kioind_ptr, 0, sizeof(struct kioind));
				pr_debug("handle kioind info done\n");
			}
		}
#endif

#ifdef CONFIG_PROC_SCHED_METRICS
		pr_debug("handle sched \n");
		sched_cnt++;
		if ((sched_cnt >= sched_interval) && (sched_interval != 0)) {
			sched_cnt = 0;
			sched_metrics_prt = sched_metrics_info_upload();
			if (sched_metrics_prt != NULL) {
				sched_trace_point_set((void *)sched_metrics_prt, sizeof(struct sched_metrics_info), 0);
				pr_debug("handle sched done\n");
			}
		}
#endif

//#ifdef CONFIG_GPU_ONLINE_DATA
		kgsl_cnt++;
		if ((kgsl_cnt >= kgsl_interval) && (kgsl_interval != 0)) {
			kgsl_cnt = 0;
			kgsl_tap = kgsl_online_tap_data();
			if ((kgsl_tap != NULL)) {
				gpu_trace_point_set((void *)kgsl_tap, sizeof(struct kgsl_online_tap), 0);
				//memset(kgsl_tap, 0, sizeof(struct kioind));
				kgsl_online_tap_clear();
				pr_debug("handle kgsl info done\n");
			}
		}
//endif

//#ifdef CONFIG_DISPLAY_IND
		pr_debug("handle display \n");
		disp_cnt++;
		if (((disp_cnt*SLEEP_TIME) >= display_interval) && (display_interval != 0)) {
			disp_cnt = 0;
			display_tear_trace_point_update();
			display_error_trace_point_update();
		}
//#endif
		spin_lock(&trigger_lock);
		next_jiffies += msecs_to_jiffies(SLEEP_TIME*1000);
		spin_unlock(&trigger_lock);
		pr_debug("get info done\n");
	}

	return 0;
}
#else
static void common_timer_callback(struct timer_list *t)
{
#ifdef CONFIG_BSP_KMEMIND
	struct kmemind *kmemind_ptr = NULL;
	static int counter;

	// handle kmemind
	counter++;
	// ... handle something here ...
	if ((counter >= kmemind_interval) && (kmemind_interval != 0)) {
		counter = 0;
		//pr_info("handle kmemind info get\n");
		kmemind_ptr = get_all_kmemind();
		if (kmemind_ptr != NULL) {
			kmem_trace_point_set((void *)kmemind_ptr, sizeof(struct kmemind), 0);
			memset(kmemind_ptr, 0, sizeof(struct kmemind));
		}
		//pr_info("handle kmemind info done\n");
	}
#endif

#ifdef CONFIG_PROC_SCHED_METRICS
               sched_metrics_info_upload();
#endif
	// reset timer
	mod_timer(&common_timer, jiffies + msecs_to_jiffies(TIMER_SCHED));
}
#endif

static int __init trace_point_init(void)
{
	int ret;

	spin_lock_init(&trigger_lock);

	if ( (k_trace_point = kobject_create_and_add("tracepoint", NULL)) == NULL ) {
		printk(KERN_CRIT "%s:trace_point sys node create error \n", __func__);
	}

	if (k_trace_point == NULL) {
		printk(KERN_CRIT "%s: trace_point sys node create error \n", __func__);
		return -ENOMEM;
	}

	if( sysfs_create_group(k_trace_point, &attr_group) ) {
		printk(KERN_CRIT "%s:sysfs_create_group failed\n", __func__);
		kobject_put(k_trace_point);
		return -ENOMEM;
	}

	/* make a one ring buffer in overwite mode */
	buffer = ring_buffer_alloc(RB_SIZE, RB_FL_OVERWRITE);
	if (!buffer) {
		pr_err("failed to alloc ringbuffer\n");
		return -ENOMEM;
	}

	tp_buffer_sum = kzalloc(TMP_BUF_SIZE, GFP_KERNEL);
	if (!tp_buffer_sum) {
		pr_err("failed to alloc tp_buffer_sum\n");
		sysfs_remove_group(k_trace_point, &attr_group);
		kobject_put(k_trace_point);
		ring_buffer_free(buffer);
		return -ENOMEM;
	}

	consumer = kthread_create(ring_buffer_consumer_thread,
		NULL, "rb_consumer");
	ret = PTR_ERR(consumer);
	if (IS_ERR(consumer))
		goto out_fail;

	init_completion(&data_ready);
	init_completion(&tmp_data_done);
	//smp_wmb();
	wake_up_process(consumer);

	/* drop the first data after boot */
#ifdef CONFIG_BSP_KMEMIND
	get_all_kmemind();
#endif
#ifdef CONFIG_BSP_KIOIND
	get_all_kioind();
#endif
#ifdef CONFIG_PROC_SCHED_METRICS
	sched_metrics_info_upload();
#endif

#ifdef GETDATA_TIMER_THREAD
	common_thread = kthread_create(common_getdata_thread,
		NULL, "ts_timer_getdata_thread");
	ret = PTR_ERR(common_thread);
	if (IS_ERR(common_thread))
	{
		kthread_stop(consumer);
		goto out_fail;
	}

	//smp_wmb();
	next_jiffies = jiffies +  msecs_to_jiffies(SLEEP_TIME*1000);
	wake_up_process(common_thread);
#else
	/* add a timer do something */
	timer_setup(&common_timer, common_timer_callback, 0);
	mod_timer(&common_timer, jiffies + msecs_to_jiffies(TIMER_FIRST_SCHED));
#endif

	return 0;

out_fail:
	ring_buffer_free(buffer);
	kfree(tp_buffer_sum);
	return -ENOMEM;
}

static void __exit trace_point_exit(void)
{
	if (consumer)
		kthread_stop(consumer);

#ifdef GETDATA_TIMER_THREAD
	if (common_thread)
		kthread_stop(common_thread);
#else
	del_timer(&common_timer);
#endif

	kfree(tp_buffer_sum);
	ring_buffer_free(buffer);

	sysfs_remove_group(k_trace_point, &attr_group);
	kobject_put(k_trace_point);

	return;
}

//fs_initcall(trace_point_init);
late_initcall(trace_point_init);
module_exit(trace_point_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("kernel tracepoint");
