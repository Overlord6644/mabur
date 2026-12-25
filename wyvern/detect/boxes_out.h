/* The detector's boxes, as waybeam's sidecar sends them: wyvern-air asks with
 * an 8-byte "RTPS" message every 2 s and reads them on a UDP port of this camera
 * (wyvern: air/telemetry/boxes.c). Of the frame message only what it reads is
 * filled: the kind, the "detections follow" flag and the detections. */
#ifndef WYVERN_BOXES_OUT_H
#define WYVERN_BOXES_OUT_H
#include "detect_plugin.h"
#include <netinet/in.h>
#include <stddef.h>
#include <stdint.h>

#define BOXES_OUT_MAX 24                     /* best scores first */
#define BOXES_OUT_BYTES (52 + 16 + BOXES_OUT_MAX * 12)

struct boxes_out {
	int fd;
	int known;                           /* somebody asked */
	uint64_t asked_us;
	struct sockaddr_in to;
	uint32_t seq;
};

int boxes_out_open(struct boxes_out *o, uint16_t port);   /* 127.0.0.1 only; -1: port taken */
void boxes_out_close(struct boxes_out *o);
/* one inference: also with no box, which takes the old ones away */
void boxes_out_send(struct boxes_out *o, const DetectBox *b, int n, uint32_t net_w,
		    uint32_t net_h, uint16_t model_id, uint64_t now_us);
size_t boxes_out_build(uint8_t *d, uint32_t seq, const DetectBox *b, int n, uint32_t net_w,
		       uint32_t net_h, uint16_t model_id);
#endif
