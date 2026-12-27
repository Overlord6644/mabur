// The ROI's regions (drone/venc/roi_bands.h), as the encoder combines them: the
// highest index wins where they overlap.
#include <cstdio>

#include "mtest.h"
#include "roi_bands.h"

static int qp_at(uint32_t x, uint32_t w, uint32_t h, double center, int qp, int steps) {
  int at = 0;
  for (int i = 0; i < PIPELINE_ROI_MAX_REGIONS; ++i) {
    PipelineRoiBand b;
    if (pipeline_common_roi_region(w, h, center, qp, steps, i, &b) != 0) continue;
    if (b.x % 32 || b.width % 32 || b.height % 32 || b.x + b.width > w) return 999;
    if (x >= b.x && x < b.x + b.width) at = b.qp;
  }
  return at;
}

TEST(edges_coarser_never_the_centre_finer) {
  for (uint32_t w : {1920u, 1280u}) {
    const uint32_t h = w * 9 / 16;
    for (int steps = 1; steps <= 4; ++steps)
      for (int qp = -20; qp < 0; ++qp) {
        CHECK(qp_at(w / 2, w, h, 0.2, qp, steps) == 0);
        CHECK(qp_at(0, w, h, 0.2, qp, steps) == -qp);
        int last = -qp;
        for (uint32_t x = 0; x < w / 2; x += 16) {   // never coarser inwards
          const int q = qp_at(x, w, h, 0.2, qp, steps);
          CHECK(q >= 0 && q <= last);
          last = q;
        }
      }
  }
}

TEST(positive_qp_and_none) {
  CHECK(qp_at(960, 1920, 1080, 0.4, 10, 2) == 10);
  CHECK(qp_at(0, 1920, 1080, 0.4, 10, 2) == 0);
  PipelineRoiBand b;
  CHECK(pipeline_common_roi_region(1920, 1080, 0.4, -10, 2, 3, &b) == -1);
}

TEST(centre_narrows_with_the_qp) {
  CHECK(pipeline_common_roi_center(0.2, 0.9, 0, -17) == 0.9);
  CHECK(pipeline_common_roi_center(0.2, 0.9, -17, -17) == 0.2);
  CHECK(pipeline_common_roi_center(0.2, 0.9, -20, -17) == 0.2);
  const double half = pipeline_common_roi_center(0.2, 0.9, -10, -20);
  CHECK(half > 0.54 && half < 0.56);
  CHECK(pipeline_common_roi_center(0.4, 0.0, -10, -20) == 0.4);   // off
}

MTEST_MAIN
