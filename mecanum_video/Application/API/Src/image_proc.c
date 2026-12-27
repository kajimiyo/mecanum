/* 移植自 kajimiyo/smart_car_2026 的 App/Src/image_proc.c 和 car_detect.c。
 * 保留四邻域两遍扫描及解析特征向量算法，移除信标、灯板和板级依赖。 */
#include "image_proc.h"
#include <math.h>
#include <string.h>

static bool valid_image(ImageView src)
{
    return src.pixels && src.width && src.height && src.stride >= src.width;
}

bool Image_Threshold(ImageView src, uint8_t *dst, uint16_t stride, const ImageROI *roi,
                     uint8_t low, uint8_t high, uint8_t foreground, uint8_t background)
{
    ImageROI r = roi ? *roi : (ImageROI){0, 0, src.width, src.height};
    if (!valid_image(src) || !dst || stride < src.width || low > high ||
        r.x + r.width > src.width || r.y + r.height > src.height) return false;
    for (size_t y = r.y; y < r.y + r.height; ++y) {
        for (size_t x = r.x; x < r.x + r.width; ++x) {
            uint8_t v = src.pixels[y * src.stride + x];
            dst[y * stride + x] = v >= low && v <= high ? foreground : background;
        }
    }
    return true;
}

static inline uint8_t uf_find(uint8_t *parent, uint8_t x)
{
    while (parent[x] != x) {
        parent[x] = parent[parent[x]];  /* path compression */
        x = parent[x];
    }
    return x;
}

static inline void uf_union(uint8_t *parent, uint8_t a, uint8_t b)
{
    uint8_t ra = uf_find(parent, a);
    uint8_t rb = uf_find(parent, b);
    if (ra != rb) {
        /* attach larger root under smaller (keep tree shallow) */
        if (ra < rb) parent[rb] = ra;
        else         parent[ra] = rb;
    }
}

ImageStatus Image_Labeling(ImageView bin, uint8_t *labels, ImageBlob *blobs,
                           size_t capacity, size_t *count)
{
    if (!count) return IMAGE_INVALID;
    *count = 0;
    if (!valid_image(bin) || !labels || !blobs || labels == bin.pixels) return IMAGE_INVALID;
    /* 面积及单轴坐标和的上界。只在入口做一次 64 位运算。 */
    uint32_t extent = bin.width > bin.height ? bin.width : bin.height;
    if ((uint64_t)bin.width * bin.height * (extent - 1) / 2 > UINT32_MAX) return IMAGE_INVALID;

    uint8_t parent[256], remap[256] = {0};
    unsigned next_label = 1;
    for (unsigned i = 0; i < 256; ++i) parent[i] = (uint8_t)i;
    for (size_t y = 0; y < bin.height; ++y) {
        for (size_t x = 0; x < bin.width; ++x) {
            size_t k = y * bin.width + x;
            labels[k] = 0;
            if (!bin.pixels[y * bin.stride + x]) continue;
            uint8_t up = y ? labels[k - bin.width] : 0;
            uint8_t left = x ? labels[k - 1] : 0;
            if (!up && !left) {
                if (next_label > UINT8_MAX) return IMAGE_LABEL_LIMIT;
                labels[k] = (uint8_t)next_label++;
            } else if (up && left) {
                labels[k] = up < left ? up : left;
                uf_union(parent, up, left);
            } else {
                labels[k] = up ? up : left;
            }
        }
    }

    size_t num = 0;
    for (unsigned i = 1; i < next_label; ++i) {
        parent[i] = uf_find(parent, (uint8_t)i);
        if (parent[i] == i) {
            if (num >= capacity) return IMAGE_BLOB_LIMIT;
            remap[i] = (uint8_t)++num;
        }
    }
    memset(blobs, 0, num * sizeof(*blobs));
    for (size_t y = 0; y < bin.height; ++y) {
        for (size_t x = 0; x < bin.width; ++x) {
            size_t k = y * bin.width + x;
            if (!labels[k]) continue;
            uint8_t id = remap[parent[labels[k]]];
            labels[k] = id;
            ImageBlob *b = &blobs[id - 1];
            if (!b->area || x < b->min_x) b->min_x = x;
            if (!b->area || y < b->min_y) b->min_y = y;
            if (x > b->max_x) b->max_x = x;
            if (y > b->max_y) b->max_y = y;
            ++b->area;
            b->sum_x += x;
            b->sum_y += y;
        }
    }
    for (size_t i = 0; i < num; ++i) {
        blobs[i].cx = (float)blobs[i].sum_x / blobs[i].area;
        blobs[i].cy = (float)blobs[i].sum_y / blobs[i].area;
    }
    *count = num;
    return IMAGE_OK;
}

bool Image_BlobNear(const ImageBlob *a, const ImageBlob *b, uint16_t gap)
{
    return a && b && a->max_x + gap >= b->min_x && b->max_x + gap >= a->min_x &&
           a->max_y + gap >= b->min_y && b->max_y + gap >= a->min_y;
}

bool Image_ComputeCentroid(const ImagePoint *points, size_t n, ImagePoint *center)
{
    if (!points || !n || !center) return false;
    float x = 0, y = 0;
    for (size_t i = 0; i < n; ++i) {
        x += points[i].x;
        y += points[i].y;
    }
    if (!isfinite(x) || !isfinite(y)) return false;
    *center = (ImagePoint){x / n, y / n};
    return true;
}

bool Image_PCA(const ImagePoint *points, size_t n, const ImagePoint *previous, ImagePCA *out)
{
    if (!out) return false;
    *out = (ImagePCA){0};
    ImagePoint c;
    if (n < 2 || !Image_ComputeCentroid(points, n, &c)) return false;
    float cxx = 0, cyy = 0, cxy = 0;
    for (size_t i = 0; i < n; ++i) {
        float dx = points[i].x - c.x, dy = points[i].y - c.y;
        cxx += dx * dx;
        cyy += dy * dy;
        cxy += dx * dy;
    }
    cxx /= n;
    cyy /= n;
    cxy /= n;
    const float eps = 1e-6f;
    float d = (cxx - cyy) * 0.5f;
    float half_trace = (cxx + cyy) * 0.5f;
    float r = hypotf(d, cxy);
    if (!isfinite(half_trace + r) || r <= eps || half_trace <= eps) return false;
    /* 等价的两个特征向量中选较长者，轴对齐时也不产生零向量。 */
    float nx = d > 0 ? r + d : cxy;
    float ny = d > 0 ? cxy : r - d;
    float norm = hypotf(nx, ny);
    if (!isfinite(norm) || norm <= eps) return false;
    nx /= norm;
    ny /= norm;
    if (previous && nx * previous->x + ny * previous->y < 0) {
        nx = -nx;
        ny = -ny;
    }
    *out = (ImagePCA){c, {nx, ny}, {-ny, nx}, half_trace + r,
                      fmaxf(0, half_trace - r), fminf(1, r / (half_trace + eps)), true};
    return true;
}
