/* Wyvern: the ROI's regions, apart so that the PC can test them */
#ifndef ROI_BANDS_H
#define ROI_BANDS_H

#include <stdint.h>
#include <stdlib.h>

/** Scale QP proportionally for a given band level.
 * level 1 = outermost (weakest), level steps = innermost (full qp).
 * Higher-index ROI regions override lower ones in overlap zones. */
static inline int pipeline_common_scale_roi_qp(int qp, int level, int steps)
{
	int mag;

	if (steps < 1 || level < 1 || level > steps)
		return 0;
	mag = abs(qp);
	mag = (mag * level + steps / 2) / steps;
	return qp < 0 ? -mag : mag;
}

/** Maximum number of ROI band regions. */
#define PIPELINE_ROI_MAX_STEPS 4

/* Wyvern: a negative qp makes the edges coarser, never the centre finer (waybeam
 * 0.96.12). Asked to spend more on the centre, CBR raised the picture's QP to pay
 * for it, and past the QP ceiling it missed its rate by multiples. So: region 0 is
 * the whole picture at +|qp|, the bands over it are lifted by |qp|, the innermost is
 * at 0. A higher index wins where regions overlap. A positive qp: the bands as they
 * are, no region 0. */
#define PIPELINE_ROI_MAX_REGIONS (PIPELINE_ROI_MAX_STEPS + 1)
#define PIPELINE_ROI_MAX_QP 20

typedef struct {
	uint32_t x, y, width, height;
	int qp;
} PipelineRoiBand;

static inline int pipeline_common_roi_region_count(int qp, int steps)
{
	return qp < 0 ? steps + 1 : steps;
}

/** Region `index` of the ROI. 0 = *out filled, -1 = skip it. */
static inline int pipeline_common_roi_region(uint32_t width, uint32_t height,
	double center, int qp, int steps, int index, PipelineRoiBand *out)
{
	const int lift = qp < 0 ? -qp : 0;
	double frac = 1.0;
	int level;

	if (!out || steps < 1 || index < 0 ||
	    index >= pipeline_common_roi_region_count(qp, steps))
		return -1;
	if (!(center >= 0.1))   /* NaN too */
		center = 0.1;
	else if (center > 0.9)
		center = 0.9;
	level = lift ? index : index + 1;   /* 0 = the whole picture */
	if (level > 0)
		frac = center + (1.0 - center) * (steps - level) / steps;
	out->width = (uint32_t)(frac * width) & ~31u;
	out->height = height & ~31u;
	out->x = ((width - out->width) / 2) & ~31u;
	out->y = 0;
	out->qp = pipeline_common_scale_roi_qp(qp, level, steps) + lift;
	return out->width && out->height ? 0 : -1;
}

/** The sharp centre's width: center_max at qp 0, narrowing to center at qp_low. */
static inline double pipeline_common_roi_center(double center, double center_max,
	int qp, int qp_low)
{
	double k;

	if (!(center_max > center) || qp_low == 0)
		return center;
	k = (double)abs(qp) / abs(qp_low);
	return k >= 1.0 ? center : center_max + k * (center - center_max);
}

#endif
