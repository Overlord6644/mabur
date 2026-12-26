#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "detect_host.h"
#include "boxes_out.h"
#include "detect_plugin.h"
#include "star6e.h"
#include "timing.h"

#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

/* MI_SYS's output buffer, as waybeam declares it */
typedef struct {
	int tile, format, compress, scan, field, layout;
	MI_U16 width, height;
	void *virt[3];
	MI_U64 phy[3];
	MI_U32 stride[3];
	MI_U32 size;
	MI_U16 ring_start, ring_height;
	struct { int type; union { MI_U32 gradient; } u; } isp;
	MI_U8 rect[16];
} Frame;

typedef struct {
	MI_U64 pts, sideband;
	int type;
	MI_BOOL end, user;
	MI_U32 seq;
	MI_BOOL drop;
	union { Frame frame; MI_U8 room[512]; };
	MI_U8 custom;
} Buffer;

#define BUFFER_FRAME 1
#define MAX_BOXES 64

struct WyvernDetect {
	WyvernDetectCfg cfg;
	const DetectBackend *backend;
	void *plugin;
	MI_SYS_ChnPort_t port;
	int port_on, thread_on, stop;
	pthread_t thread;
	pthread_mutex_t busy;                /* the plugin: one call at a time */
	struct boxes_out out;
	unsigned long done, failed;
	MI_S32 (*get_fd)(MI_SYS_ChnPort_t *, MI_S32 *);
	MI_S32 (*close_fd)(MI_S32);
	MI_S32 (*get_buf)(MI_SYS_ChnPort_t *, Buffer *, MI_S32 *);
	MI_S32 (*put_buf)(MI_S32);
};

static int stopping(const WyvernDetect *d)
{
	return __atomic_load_n(&d->stop, __ATOMIC_ACQUIRE);
}

static void one(WyvernDetect *d, const Buffer *b)
{
	DetectBox boxes[MAX_BOXES];
	const Frame *f = &b->frame;
	DetectFrame in = { .width = d->cfg.net_w, .height = d->cfg.net_h };
	int n = 0, rc;

	in.stride_y = f->stride[0] ? f->stride[0] : d->cfg.net_w;
	in.stride_uv = f->stride[1] ? f->stride[1] : in.stride_y;
	in.phy_y = f->phy[0];
	/* some SDKs leave the second plane out: it follows the first */
	in.phy_uv = f->phy[1] ? f->phy[1] : in.phy_y + (uint64_t)in.stride_y * f->height;
	pthread_mutex_lock(&d->busy);
	rc = d->backend->process(&in, boxes, MAX_BOXES, &n);
	pthread_mutex_unlock(&d->busy);
	if (rc) {
		if (!d->failed++)
			fprintf(stderr, "wyvern ai: the model refuses a picture (%d)\n", rc);
		return;
	}
	d->done++;
	n = n < 0 ? 0 : n > MAX_BOXES ? MAX_BOXES : n;
	boxes_out_send(&d->out, boxes, n, d->cfg.net_w, d->cfg.net_h, d->cfg.model_id,
		       wb_monotonic_us());
}

static void *reader(void *arg)
{
	WyvernDetect *d = arg;
	unsigned long count = 0;
	MI_S32 fd = -1;

	if (d->get_fd && d->get_fd(&d->port, &fd))
		fd = -1;
	while (!stopping(d)) {
		Buffer b;
		MI_S32 handle = 0;

		if (fd >= 0) {
			struct timeval wait = { 0, 50000 };
			fd_set r;

			FD_ZERO(&r);
			FD_SET(fd, &r);
			if (select(fd + 1, &r, NULL, NULL, &wait) <= 0)
				continue;
		}
		memset(&b, 0, sizeof(b));
		if (d->get_buf(&d->port, &b, &handle)) {
			usleep(1000);
			continue;
		}
		if (b.type == BUFFER_FRAME && b.frame.phy[0] &&
		    count++ % (unsigned)(d->cfg.interval > 1 ? d->cfg.interval : 1) == 0)
			one(d, &b);
		d->put_buf(handle);
	}
	if (fd >= 0 && d->close_fd)
		d->close_fd(fd);
	return NULL;
}

/* The depth first, then the port: a depth left behind makes the driver queue
 * pictures for nobody, and the next process inherits the queue. */
static void port_off(WyvernDetect *d)
{
	if (!d->port_on)
		return;
	(void)MI_SYS_SetChnOutputPortDepth(&d->port, 0, 0);
	(void)MI_VPE_DisablePort(0, 1);
	d->port_on = 0;
}

void wyvern_detect_close(WyvernDetect *d)
{
	if (!d)
		return;
	if (d->thread_on) {
		__atomic_store_n(&d->stop, 1, __ATOMIC_RELEASE);
		pthread_join(d->thread, NULL);
		printf("wyvern ai: stopped after %lu pictures, %lu refused\n", d->done, d->failed);
		fflush(stdout);
	}
	if (d->backend)
		d->backend->deinit();
	port_off(d);
	if (d->plugin)
		dlclose(d->plugin);
	boxes_out_close(&d->out);
	pthread_mutex_destroy(&d->busy);
	free(d);
}

static const char *load(WyvernDetect *d, int disp_w, int disp_h)
{
	static void *sys;                    /* stays for the whole run */
	WaybeamDetectEntryFn entry;
	const DetectBackend *b;
	MI_VPE_PortAttr_t attr;
	DetectBackendConfig c = { .model_path = d->cfg.model, .firmware_path = d->cfg.firmware,
				  .display_w = disp_w, .display_h = disp_h,
				  .conf_thresh = d->cfg.conf, .nms_iou = d->cfg.iou,
				  .net_width = d->cfg.net_w, .net_height = d->cfg.net_h };
	uint32_t w = d->cfg.net_w, h = d->cfg.net_h, mw = 0, mh = 0;

	if (w % 32 || h % 32 || w < 64 || h < 64)
		return "the model's picture size has to be a multiple of 32";
	if (access(d->cfg.model, R_OK))
		return "no model file";
	d->plugin = dlopen(d->cfg.plugin, RTLD_NOW | RTLD_GLOBAL);
	if (!d->plugin)
		return dlerror();
	entry = (WaybeamDetectEntryFn)dlsym(d->plugin, WAYBEAM_DETECT_ENTRY);
	b = entry ? entry() : NULL;
	if (!b || b->abi != DETECT_PLUGIN_ABI || !b->model_dims)
		return "the plugin is made for another version";
	if (!sys)
		sys = dlopen("libmi_sys.so", RTLD_LAZY | RTLD_GLOBAL);
	if (sys) {
		*(void **)&d->get_fd = dlsym(sys, "MI_SYS_GetFd");
		*(void **)&d->close_fd = dlsym(sys, "MI_SYS_CloseFd");
		*(void **)&d->get_buf = dlsym(sys, "MI_SYS_ChnOutputPortGetBuf");
		*(void **)&d->put_buf = dlsym(sys, "MI_SYS_ChnOutputPortPutBuf");
	}
	if (!d->get_buf || !d->put_buf)
		return "libmi_sys.so lacks a function";
	memset(&attr, 0, sizeof(attr));
	attr.output.width = w;
	attr.output.height = h;
	attr.pixFmt = I6_PIXFMT_YUV420SP;
	attr.compress = I6_COMPR_NONE;
	if (MI_VPE_SetPortMode(0, 1, &attr) || MI_VPE_EnablePort(0, 1))
		return "the VPE gives no second picture";
	d->port_on = 1;
	(void)MI_SYS_SetChnOutputPortDepth(&d->port, 2, 4);
	if (b->init(&c)) {
		b->deinit();                 /* what it had opened until then */
		return "the model does not load";
	}
	d->backend = b;
	/* a model for another size would run and never find anything */
	if (b->model_dims(&mw, &mh) || mw != w || mh != h)
		return "the model wants another picture size";
	return NULL;
}

WyvernDetect *wyvern_detect_open(const WyvernDetectCfg *c, int disp_w, int disp_h)
{
	WyvernDetect *d = calloc(1, sizeof(*d));
	const char *why;

	if (!d)
		return NULL;
	d->cfg = *c;
	d->port = (MI_SYS_ChnPort_t){ .module = I6_SYS_MOD_VPE, .device = 0, .channel = 0, .port = 1 };
	pthread_mutex_init(&d->busy, NULL);
	if (boxes_out_open(&d->out, c->port))
		fprintf(stderr, "wyvern ai: UDP port %u is taken: no boxes for the ground\n", c->port);
	why = load(d, disp_w, disp_h);
	if (!why && pthread_create(&d->thread, NULL, reader, d))
		why = "no thread";
	if (why) {
		fprintf(stderr, "wyvern ai: off: %s\n", why);
		wyvern_detect_close(d);
		return NULL;
	}
	d->thread_on = 1;
	pthread_setname_np(d->thread, "wyvern-ai");
	fprintf(stderr, "wyvern ai: %s, %ux%u, from %.2f\n", d->backend->name, c->net_w, c->net_h, c->conf);
	return d;
}

int wyvern_detect_thresholds(WyvernDetect *d, float conf, float iou)
{
	if (!d->backend->set_thresholds)
		return -1;
	pthread_mutex_lock(&d->busy);
	d->backend->set_thresholds(conf, iou);
	pthread_mutex_unlock(&d->busy);
	d->cfg.conf = conf;
	d->cfg.iou = iou;
	return 0;
}
