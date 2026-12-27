#ifndef VIT_HUD_H
#define VIT_HUD_H
#include "video_vit.h"
#include "image_draw.h"

typedef struct { float mean, m2; } HudStat;
typedef struct {
    uint32_t start, last_id, last_ms;
    unsigned frames, fps, samples;
    bool initialized, calibrating, eligible;
    HudStat lat, head;
} VitHud;

void VitHud_Update(VitHud *h, VitMode_t mode, const VisionDebug *d,
                   const VisionResult_t *r, uint32_t now, bool restart);
void VitHud_Draw(const VitHud *h, ImageCanvas img, VitMode_t mode,
                 const VisionDebug *d, const VisionResult_t *r);
#endif
