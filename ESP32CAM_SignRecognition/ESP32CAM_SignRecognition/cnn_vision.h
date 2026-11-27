#ifndef CNN_VISION_H
#define CNN_VISION_H
/*
 * 红框四角检测 + 透视矫正采样（对齐 esp32car2 detect.py）
 * 在 80x60 的 g_redRel 掩码上找旋转矩形四角，再把 g_capRGB(80x60 RGB565)
 * 透视采样成 32x32 RGB(uint8)，喂给 cnn_infer.h。
 *
 * 算法：红像素极值点法（tl=x+y最小、br=x+y最大、tr=x-y最大、bl=x-y最小），
 *       与训练端 prepare_data.py 严格同口径，再按四角做双线性透视采样。
 *       避免 ESP32 上实现 findContours/minAreaRect。
 */
#include <math.h>
#include <string.h>

/* 外部提供的全局缓冲（在 .ino 中定义） */
extern uint8_t  g_redRel[DETECT_W * DETECT_H];
extern uint16_t g_capRGB[DETECT_W * DETECT_H];

/* 四角点（80x60 网格坐标），顺序 tl,tr,br,bl */
typedef struct { float x[4]; float y[4]; } Quad;

/* 从相对红掩码找红框四角点（极值点法）。
 * ★与训练端 prepare_data.py 的 detect_quad() 严格同算法：
 *   tl=x+y最小、br=x+y最大、tr=x-y最大、bl=x-y最小。
 * 训练/推理必须同口径，否则矫正错位导致准确率暴跌。 */
static int cnn_detect_quad(Quad *q)
{
    int n = 0;
    int minSum = 1 << 30, maxSum = -1, minDif = 1 << 30, maxDif = -1;
    int tlx = 0, tly = 0, brx = 0, bry = 0, trx = 0, try_ = 0, blx = 0, bly = 0;
    for (int y = 0; y < DETECT_H; y++)
        for (int x = 0; x < DETECT_W; x++)
            if (g_redRel[y * DETECT_W + x])
            {
                n++;
                int s = x + y, df = x - y;
                if (s < minSum) { minSum = s; tlx = x; tly = y; }
                if (s > maxSum) { maxSum = s; brx = x; bry = y; }
                if (df > maxDif) { maxDif = df; trx = x; try_ = y; }
                if (df < minDif) { minDif = df; blx = x; bly = y; }
            }
    if (n < 20) return 0;
    q->x[0] = tlx; q->y[0] = tly;
    q->x[1] = trx; q->y[1] = try_;
    q->x[2] = brx; q->y[2] = bry;
    q->x[3] = blx; q->y[3] = bly;
    /* 边长合理性 */
    float top = hypotf(q->x[1] - q->x[0], q->y[1] - q->y[0]);
    float bottom = hypotf(q->x[2] - q->x[3], q->y[2] - q->y[3]);
    float left = hypotf(q->x[3] - q->x[0], q->y[3] - q->y[0]);
    float right = hypotf(q->x[2] - q->x[1], q->y[2] - q->y[1]);
    float mn = fminf(fminf(top, bottom), fminf(left, right));
    /* 80x60 网格上红框边长较小（约15~25px），阈值放到4避免远处/斜视漏检 */
    if (mn < 4.0f) return 0;
    return 1;
}

/* 双线性采样 g_capRGB(80x60 RGB565) 单点 -> rgb[3](0..255) */
static inline void cnn_sample_rgb(float fx, float fy, uint8_t *rgb)
{
    int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
    float wx1 = fx - x0, wx0 = 1.0f - wx1;
    float wy1 = fy - y0, wy0 = 1.0f - wy1;
    if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0;
    int x1 = x0 + 1, y1 = y0 + 1;
    if (x1 >= DETECT_W) x1 = DETECT_W - 1;
    if (y1 >= DETECT_H) y1 = DETECT_H - 1;
    float acc[3] = {0, 0, 0};
    int xs[2] = {x0, x1}, ys[2] = {y0, y1};
    float ws[2] = {wx0, wx1}, wt[2] = {wy0, wy1};
    for (int a = 0; a < 2; a++)
        for (int b = 0; b < 2; b++)
        {
            uint16_t p = g_capRGB[ys[a] * DETECT_W + xs[b]];
            float w = ws[b] * wt[a];
            acc[0] += (float)R5(p) * w;
            acc[1] += (float)G6(p) * w;
            acc[2] += (float)B5(p) * w;
        }
    for (int c = 0; c < 3; c++)
    {
        int v = (int)(acc[c] + 0.5f);
        rgb[c] = (v < 0) ? 0 : (v > 255 ? 255 : (uint8_t)v);
    }
}

/* 解 3x3 单应矩阵 H：把 dst(0..31) 映射到 src 四角。
 * 用 4 点对应求 H（h33=1），标准 8x8 高斯消元。 */
static int cnn_solve_homography(const Quad *q, float *H /*9*/)
{
    /* 目标四角 (0,0),(31,0),(31,31),(0,31) -> 源 q */
    float dx[4] = {0, 31, 31, 0};
    float dy[4] = {0, 0, 31, 31};
    float A[8][9];
    for (int i = 0; i < 4; i++)
    {
        float x = dx[i], y = dy[i];
        float X = q->x[i], Y = q->y[i];
        A[2*i][0]=x; A[2*i][1]=y; A[2*i][2]=1; A[2*i][3]=0; A[2*i][4]=0; A[2*i][5]=0;
        A[2*i][6]=-X*x; A[2*i][7]=-X*y; A[2*i][8]=X;
        A[2*i+1][0]=0; A[2*i+1][1]=0; A[2*i+1][2]=0; A[2*i+1][3]=x; A[2*i+1][4]=y; A[2*i+1][5]=1;
        A[2*i+1][6]=-Y*x; A[2*i+1][7]=-Y*y; A[2*i+1][8]=Y;
    }
    /* 高斯消元 */
    for (int col = 0; col < 8; col++)
    {
        int piv = col;
        for (int r = col + 1; r < 8; r++)
            if (fabsf(A[r][col]) > fabsf(A[piv][col])) piv = r;
        if (fabsf(A[piv][col]) < 1e-9f) return 0;
        if (piv != col) for (int c = col; c < 9; c++) { float t=A[col][c]; A[col][c]=A[piv][c]; A[piv][c]=t; }
        float inv = 1.0f / A[col][col];
        for (int c = col; c < 9; c++) A[col][c] *= inv;
        for (int r = 0; r < 8; r++)
        {
            if (r == col) continue;
            float f = A[r][col];
            if (f == 0.0f) continue;
            for (int c = col; c < 9; c++) A[r][c] -= f * A[col][c];
        }
    }
    for (int i = 0; i < 8; i++) H[i] = A[i][8];
    H[8] = 1.0f;
    return 1;
}

/* 主入口：检测红框 -> 透视矫正 -> 32x32 RGB
 * out_rgb: 32*32*3 uint8。成功返回 1。 */
static int cnn_rectify32(uint8_t *out_rgb)
{
    Quad q;
    if (!cnn_detect_quad(&q)) return 0;
    float H[9];
    if (!cnn_solve_homography(&q, H)) return 0;
    for (int y = 0; y < 32; y++)
    {
        for (int x = 0; x < 32; x++)
        {
            float w = H[6]*x + H[7]*y + H[8];
            if (fabsf(w) < 1e-6f) { memset(out_rgb + (y*32+x)*3, 0, 3); continue; }
            float sx = (H[0]*x + H[1]*y + H[2]) / w;
            float sy = (H[3]*x + H[4]*y + H[5]) / w;
            cnn_sample_rgb(sx, sy, out_rgb + (y*32+x)*3);
        }
    }
    return 1;
}

#endif
