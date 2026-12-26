/* cam_venc.c and the detector on the PC: the camera's libraries are pretended. The
 * plugin and libmi_sys.so are this same file, built as libraries. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "cam_venc.h"
#include "../detect/detect_plugin.h"
#include "star6e.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#ifdef AS_SYS
struct buffer { MI_U64 pts, side; int type; MI_BOOL a, b; MI_U32 seq; MI_BOOL drop;
	union { struct { int e[6]; MI_U16 w, h; void *v[3]; MI_U64 phy[3]; MI_U32 stride[3]; } f; MI_U8 room[512]; }; MI_U8 c; };
int sys_out, sys_got;
int sys_port_on;                             /* pictures only while the port is on */
MI_S32 MI_SYS_ChnOutputPortGetBuf(MI_SYS_ChnPort_t *p, struct buffer *b, MI_S32 *h)
{
	usleep(3000);
	if (!__atomic_load_n(&sys_port_on, __ATOMIC_ACQUIRE) || p->port != 1)
		return -1;
	b->type = 1; b->f.h = 352; b->f.phy[0] = 0x1000; b->f.stride[0] = 640;
	*h = 7;
	__atomic_add_fetch(&sys_out, 1, __ATOMIC_SEQ_CST);
	__atomic_add_fetch(&sys_got, 1, __ATOMIC_SEQ_CST);
	return 0;
}
MI_S32 MI_SYS_ChnOutputPortPutBuf(MI_S32 h) { __atomic_sub_fetch(&sys_out, h == 7, __ATOMIC_SEQ_CST); return 0; }
#elif defined(AS_PLUGIN)
int plug_opened, plug_loaded, plug_fail, plug_w = 640;
float plug_conf;
static int init(const DetectBackendConfig *c) { plug_conf = c->conf_thresh; plug_opened++; usleep(50000); if (plug_fail) return -1; plug_loaded++; return 0; }
static int process(const DetectFrame *f, DetectBox *o, int max, int *n)
{
	*n = 0;
	if (f->phy_uv != 0x1000 + 640 * 352 || max < 2) return -1;
	o[0] = (DetectBox){ 64, 35.2f, 128, 70.4f, 0.5f, 0 };
	o[1] = (DetectBox){ 320, 176, 640, 352, 0.9f, 3 };
	*n = 2;
	return 0;
}
static void deinit(void) { plug_opened--; if (plug_loaded) plug_loaded--; }
static int dims(uint32_t *w, uint32_t *h) { *w = plug_w; *h = 352; return 0; }
static void thresholds(float c, float i) { (void)i; plug_conf = c; }
static const DetectBackend be = { .name = "pretend", .abi = DETECT_PLUGIN_ABI, .init = init, .process = process,
	.deinit = deinit, .model_dims = dims, .set_thresholds = thresholds };
const DetectBackend *waybeam_detect_entry(void) { return &be; }
#else
#include "star6e_cus3a.h"
#include "star6e_pipeline.h"
#include "star6e_runtime.h"
#include "sensor_cal.h"
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <time.h>

star6e_vpe_impl g_mi_vpe; star6e_sys_impl g_mi_sys; star6e_snr_impl g_mi_snr;
static uint32_t smax, smin, gmax, limit = 11000, sensor = 90, moved;
static int locked, refuse, orien, too_long;
void star6e_cus3a_set_shutter_max(uint32_t v) { smax = v; }
void star6e_cus3a_set_shutter_min(uint32_t v) { smin = v; }
void star6e_cus3a_set_gain_max(uint32_t v) { gmax = v; }
int star6e_pipeline_cap_exposure_for_fps(uint32_t f, bool r) { (void)r; limit = sensor_cal_shutter_cap_us(f); return 0; }
void star6e_runtime_sensor_lock(void) { locked = 1; }
void star6e_runtime_sensor_unlock(void) { locked = 0; }
void star6e_runtime_sensor_moved(uint32_t f) { moved = f; }
uint64_t wb_monotonic_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000000ull + t.tv_nsec / 1000; }
static int set_fps(int pad, uint32_t f) {
	(void)pad;
	if (refuse || !locked) return -1;
	if (f > sensor && (smax ? smax : limit) > 1000000 / f) too_long = 1;
	sensor = f; return 0; }
static int set_orien(int p, uint8_t m, uint8_t f) { (void)p; orien = m * 2 + f; return 0; }
static _Atomic int *sys_port_on, *sys_out;
static _Atomic int port_deny, depth, early;
static int port_mode(int c, int p, void *a) { (void)c; (void)a; return p == 1 && !port_deny ? 0 : -1; }
static int port_enable(int c, int p) { (void)c; (void)p; *sys_port_on = 1; return 0; }
static int port_disable(int c, int p) { (void)c; (void)p; early |= *sys_out || depth; *sys_port_on = 0; return 0; }
static int set_depth(void *p, uint32_t u, uint32_t b) { (void)p; (void)b; depth = u; return 0; }

static int fails;
static void check(int ok, const char *what) { printf("%s  camera: %s\n", ok ? "ok  " : "FAIL", what); fails += !ok; }

static int wait_for(_Atomic int *v, int want, int ms) { for (; ms > 0 && *v != want; ms -= 10) usleep(10000); return *v == want; }

int main(int argc, char **argv)
{
	uint32_t fps = 90;
	struct wyvern_pipeline p = { .sensor_fps = &fps, .flip = 1, .width = 1920, .height = 1080 };
	WyvernDetectCfg c = { .enabled = 1, .net_w = 640, .net_h = 352, .model_id = 1, .interval = 1, .conf = 0.4f, .iou = 0.45f, .port = 45602 };
	const char *g = "guard.tmp";
	struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons(45602), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
	struct timeval lim = { 2, 0 };
	uint8_t d[600];
	void *sys, *plug;
	_Atomic int *loaded, *fail, *pw, *opened;
	int got, s, i, n = 0;
	float *conf;

	(void)argc;
	setvbuf(stdout, NULL, _IOLBF, 0);
	snprintf(c.plugin, sizeof(c.plugin), "%s", argv[1]);
	snprintf(c.model, sizeof(c.model), "%s", argv[0]);
	sys = dlopen("libmi_sys.so", RTLD_NOW | RTLD_GLOBAL);
	plug = dlopen(argv[1], RTLD_NOW | RTLD_GLOBAL);
	if (!sys || !plug) { printf("FAIL  %s\n", dlerror()); return 1; }
	sys_port_on = dlsym(sys, "sys_port_on"); sys_out = dlsym(sys, "sys_out");
	opened = dlsym(plug, "plug_opened"); loaded = dlsym(plug, "plug_loaded"); fail = dlsym(plug, "plug_fail"); conf = dlsym(plug, "plug_conf"); pw = dlsym(plug, "plug_w");
	g_mi_snr.fnSetFps = set_fps; g_mi_snr.fnSetOrien = set_orien;
	*(void **)&g_mi_vpe.fnSetPortMode = port_mode; *(void **)&g_mi_vpe.fnEnablePort = port_enable; *(void **)&g_mi_vpe.fnDisablePort = port_disable;
	*(void **)&g_mi_sys.fnSetChnOutputPortDepth = set_depth;

	/* --- sensor and exposure */
	check(!wyvern_cam_sensor_follow(), "no pipeline: nothing moves");
	smax = 77;
	wyvern_cam_exposure(0, 0, 0);
	wyvern_cam_pipeline_up(&p);
	check(smax == 77 && !wyvern_cam_sensor_follow() && fps == 90, "nothing asked: nothing touched");
	wyvern_cam_exposure(33333, 0, 0);
	check(smax && smax <= 11111, "a shutter longer than a picture is cut");
	wyvern_cam_sensor_fps(30);
	check(wyvern_cam_sensor_follow() && sensor == 30 && fps == 30 && moved == 30 && smax > 30000, "the sensor at 30: up to 33 ms of light");
	check(orien == 1 && !wyvern_cam_sensor_follow(), "still upside down; once is enough");
	wyvern_cam_sensor_fps(0);
	check(wyvern_cam_sensor_follow() && sensor == 90 && smax <= 11111 && !too_long, "back to 90, the shutter first");
	wyvern_cam_exposure(5000, 0, 0);
	refuse = 1; limit = 5000;
	wyvern_cam_sensor_fps(60);
	check(!wyvern_cam_sensor_follow() && fps == 90 && smax == 5000 && limit == 5000, "refused: all as before");
	refuse = 0;
	check(!wyvern_cam_sensor_follow(), "refused: not asked again");
	wyvern_cam_exposure(33333, 0, 0);
	wyvern_cam_sensor_fps(30);
	check(wyvern_cam_sensor_follow() && sensor == 30 && !wyvern_cam_sensor_behind(), "another rate is tried again");
	wyvern_cam_sensor_fps(0);
	refuse = 1;
	check(!wyvern_cam_sensor_follow() && sensor == 30 && wyvern_cam_sensor_behind(), "the way back refused: it says so");
	refuse = 0;
	check(wyvern_cam_sensor_follow() && sensor == 90 && !wyvern_cam_sensor_behind() && !too_long, "and asks again until it is back");
	{                                    /* the heat's steps */
		static const uint32_t step[] = { 30, 20, 5, 20, 10, 30 };
		int good = 1;
		for (unsigned i = 0; i < sizeof(step) / sizeof(*step); i++) {
			wyvern_cam_sensor_fps(step[i]);
			good &= wyvern_cam_sensor_follow() && sensor == step[i] && fps == step[i] && !too_long;
		}
		refuse = 1; wyvern_cam_sensor_fps(5);
		good &= !wyvern_cam_sensor_follow() && sensor == 30 && fps == 30;
		refuse = 0; wyvern_cam_sensor_fps(0);
		check(good && wyvern_cam_sensor_follow() && sensor == 90, "heat: 30, 20, 10, 5; one refused stays at the last; back to 90");
	}
	wyvern_cam_sensor_rest(30);
	check(wyvern_cam_sensor_follow() && sensor == 30, "disarmed: the sensor at 30");
	wyvern_cam_sensor_fps(10);
	check(wyvern_cam_sensor_follow() && sensor == 10, "and hot: the slower of the two");
	wyvern_cam_sensor_rest(0);
	check(!wyvern_cam_sensor_follow() && sensor == 10 && !wyvern_cam_sensor_behind(), "armed, still hot: as slow");
	wyvern_cam_sensor_fps(0);
	check(wyvern_cam_sensor_follow() && sensor == 90 && !too_long, "armed and cool: 90 again");
	wyvern_cam_sensor_fps(200);
	check(!wyvern_cam_sensor_follow() && fps == 90, "never faster than it started");

	/* --- the detector */
	if (argc > 2) {                      /* the last maburd ended with it */
		void *q = dlopen(argv[1], RTLD_NOW | RTLD_GLOBAL);
		_Atomic int *l = dlsym(q, "plug_loaded");

		close(open(g, O_WRONLY | O_CREAT, 0644));
		wyvern_cam_detect(&c, g, 0);
		sleep(5);
		check(*l == 0 && !access(g, F_OK), "guard found: the detector stays off");
		sleep(2);
		check(access(g, F_OK) && *l == 0, "a while without it: the next start may try again");
		wyvern_cam_detect(&c, g, 1);
		check(wait_for(l, 1, 3000) && !access(g, F_OK), "asked for: it runs, guarded");
		wyvern_cam_pipeline_down();
		return fails != 0;
	}
	s = socket(AF_INET, SOCK_DGRAM, 0);
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &lim, sizeof(lim));
	*loaded = 0;
	unlink(g);
	wyvern_cam_detect(&c, g, 1);
	check(wait_for(loaded, 1, 3000) && !access(g, F_OK), "detector: runs, and the guard is there");
	for (i = 0; i < 20 && n <= 0; i++) {
		sendto(s, "RTPS\1\1\0\0", 8, 0, (struct sockaddr *)&to, sizeof(to));
		usleep(20000);
		n = recv(s, d, sizeof(d), MSG_DONTWAIT);
	}
	/* the better one first: half of the picture, 0.9, kind 3 */
	check(n == 52 + 16 + 24 && !memcmp(d, "RTPS\1\2\0\x10", 8) && d[53] == 1 && d[57] == 2 && d[68] == 1 && d[69] == 10 &&
	      d[70] == 0x80 && d[78] == 230 && d[79] == 3, "detector: its boxes arrive");
	if (n > 0) { FILE *f = fopen("boxes.bin", "wb"); fwrite(d, 1, n, f); fclose(f); }
	got = *loaded; c.conf = 0.6f;
	wyvern_cam_detect(&c, g, 0);
	for (i = 0; i < 200 && *conf < 0.55f; i++) usleep(10000);
	check(*conf > 0.55f && *loaded == got, "detector: a new threshold without loading again");
	wyvern_cam_pipeline_down();
	check(*loaded == 0 && !*sys_port_on && !early && !*sys_out && access(g, F_OK), "pipeline down: detector gone first, all given back");
	fps = 90;
	wyvern_cam_pipeline_up(&p);
	usleep(1000000);
	check(*loaded == 0, "pipeline up: the video first");
	check(wait_for(loaded, 1, 4000), "then the detector again");
	c.enabled = 0;
	wyvern_cam_detect(&c, g, 1);
	check(wait_for(loaded, 0, 2000) && wait_for(sys_port_on, 0, 1000), "switched off");
	c.enabled = 1; *fail = 1;
	wyvern_cam_detect(&c, g, 1);
	usleep(500000);
	check(*loaded == 0 && *opened == 0 && !*sys_port_on && access(g, F_OK), "a model that does not load: off, port given back");
	*fail = 0; *pw = 416;
	wyvern_cam_detect(&c, g, 1);
	usleep(500000);
	check(*loaded == 0 && !*sys_port_on, "a model of another size: off");
	*pw = 640; port_deny = 1;
	wyvern_cam_detect(&c, g, 1);
	usleep(300000);
	check(*loaded == 0, "no second picture: off");
	port_deny = 0;
	/* taken down in the middle of loading, many times */
	for (i = 0; i < 30; i++) {
		wyvern_cam_detect(&c, g, 1);
		usleep(i * 4000);
		wyvern_cam_pipeline_down();
		if (*loaded || *sys_port_on) break;
		wyvern_cam_pipeline_up(&p);
	}
	check(i == 30 && !early, "down while loading, 30 times: never left behind");
	wyvern_cam_pipeline_down();
	close(s);
	return fails != 0;
}
#endif
