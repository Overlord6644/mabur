/* Runs a waybeam detector plugin (detect_plugin.h) in maburd: a small copy of the
 * picture from the VPE's second output, one thread that hands each to the plugin,
 * the boxes to boxes_out. After waybeam's src/star6e_ipu_yolo.c (MIT, OpenIPC). */
#ifndef WYVERN_DETECT_HOST_H
#define WYVERN_DETECT_HOST_H
#include <stdint.h>

typedef struct {
	int enabled;
	char plugin[128], model[128], firmware[128];
	uint32_t net_w, net_h;               /* the model's picture */
	uint32_t model_id;                   /* which class names, for the ground */
	int interval;                        /* one picture in this many */
	float conf, iou;
	uint16_t port;                       /* boxes_out */
} WyvernDetectCfg;

typedef struct WyvernDetect WyvernDetect;

/* Loading takes up to seconds. NULL: refused, the reason is in the log and
 * nothing is left behind. disp: the encoder's picture. */
WyvernDetect *wyvern_detect_open(const WyvernDetectCfg *c, int disp_w, int disp_h);
/* Before the VPE is stopped, always: the thread is gone when this returns. */
void wyvern_detect_close(WyvernDetect *d);
/* without loading the model again; -1: this plugin cannot */
int wyvern_detect_thresholds(WyvernDetect *d, float conf, float iou);
#endif
