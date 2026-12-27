#ifndef IMAGE_PROC_H
#define IMAGE_PROC_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    const uint8_t *pixels;
    uint16_t width, height, stride;
} ImageView;
typedef struct { uint16_t x, y, width, height; } ImageROI;
typedef struct {
    uint16_t min_x, max_x, min_y, max_y;
    uint32_t area, sum_x, sum_y;
    float cx, cy;
} ImageBlob;
typedef enum { IMAGE_OK, IMAGE_INVALID, IMAGE_LABEL_LIMIT, IMAGE_BLOB_LIMIT } ImageStatus;
typedef struct { float x, y; } ImagePoint;
typedef struct {
    ImagePoint center, major, minor;
    float lambda_max, lambda_min, confidence;
    bool valid;
} ImagePCA;

/* ROI 外保持不变，NULL 表示全图。阈值含两端。 */
bool Image_Threshold(ImageView src, uint8_t *dst, uint16_t stride, const ImageROI *roi,
                     uint8_t low, uint8_t high, uint8_t foreground, uint8_t background);
/* labels 紧密排列，0 为背景，标签 n 对应 blobs[n-1]。失败时 count=0，丢弃输出。 */
ImageStatus Image_Labeling(ImageView bin, uint8_t *labels, ImageBlob *blobs,
                           size_t capacity, size_t *count);
bool Image_BlobNear(const ImageBlob *a, const ImageBlob *b, uint16_t gap);
bool Image_ComputeCentroid(const ImagePoint *points, size_t n, ImagePoint *center);
bool Image_PCA(const ImagePoint *points, size_t n, const ImagePoint *previous, ImagePCA *out);
#endif
