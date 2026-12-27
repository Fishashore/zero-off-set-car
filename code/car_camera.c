#include "car_modules.h"

#if MT9V03X_IMAGE_SIZE > 65535 || MT9V03X_H < 48 || MT9V03X_W < 24
#error Unsupported camera size
#endif
static uint8 frame_snapshot[MT9V03X_H][MT9V03X_W];
static callback_function library_vsync;
static uint32 last_frame_tick;
/* 已完成的 DMA 帧仍在使用时跳过新场同步，避免覆盖快照（沿用队友的保护逻辑）。
 * ISR 只做门控和库调用，不做拷贝、图像计算或刷屏。
 */
static void camera_vsync_guard(void)
{
    if (mt9v03x_finish_flag)
    {
        exti_flag_clear(MT9V03X_VSYNC_PIN);
        return;
    }
    library_vsync();
}

const uint8 *car_camera_frame(void)
{
    return frame_snapshot[0];
}

static uint8 raw_mean;

uint8 car_camera_mean(void) { return raw_mean; }

/* 只读 MT9V034，8 位寄存器地址，16 位数据高字节在前。 */
static uint16 camera_reg(soft_iic_info_struct *bus, uint8 reg)
{
    uint8 data[2];
    soft_iic_read_8bit_registers(bus, reg, data, 2);
    return (uint16)(((uint16)data[0] << 8) | data[1]);
}

uint8 car_camera_read_settings(uint16 *lines, uint16 *gain, uint8 *mode)
{
    static soft_iic_info_struct bus = {MT9V03X_COF_IIC_SCL, MT9V03X_COF_IIC_SDA,
                                       0x48, MT9V03X_COF_IIC_DELAY};
    uint16 ctrl, flags, g;
    uint8 b;
    /* UART 模式下不能占用配置线。先验证默认地址的芯片 ID。 */
    if (mt9v03x_config_bus() != MT9V03X_SCCB || camera_reg(&bus, 0x00) != 0x1324)
        return 0;
    ctrl = camera_reg(&bus, 0x07);
    flags = camera_reg(&bus, 0xAF);
    if (ctrl == 0xFFFF || !ctrl || flags == 0xFFFF) return 0;
    b = (uint8)(ctrl >> 15);
    *mode = (uint8)((flags >> (b ? 8 : 0)) & 3);
    /* 自动模式读取控制器输出，手动模式读取当前 A/B 组粗曝光和模拟增益。 */
    *lines = camera_reg(&bus, (*mode & 1) ? 0xBB : (b ? 0xD2 : 0x0B));
    g = camera_reg(&bus, (*mode & 2) ? 0xBA : (b ? 0x36 : 0x35));
    *gain = g & 0x7F;
    return *lines > 0 && *lines <= 32767 && *gain >= 16 && *gain <= 64;
}

static int left_edge[MT9V03X_H], right_edge[MT9V03X_H];
static int top_row;
#define LAST_X (MT9V03X_W - 1)
#define LAST_Y (MT9V03X_H - 1)

/* 在独立快照上原地二值化和滤波。原文上限为十个白邻点，八邻域不会填孔。 */
static void camera_filter(void)
{
    int x, y, k;
    uint32 gray_sum = 0;
    for (y = 0; y <= LAST_Y; ++y)
        for (x = 0; x <= LAST_X; ++x)
        {
            uint8 gray = frame_snapshot[y][x];
            gray_sum += gray;
            frame_snapshot[y][x] = gray > CAR_CAMERA_THRESHOLD ? 255 : 0;
        }
    raw_mean = (uint8)(gray_sum / MT9V03X_IMAGE_SIZE);
    for (y = 1; y < LAST_Y; ++y)
        for (x = 1; x < LAST_X; ++x)
        {
            int sum = -(int)frame_snapshot[y][x];
            for (k = y-1; k <= y+1; ++k)
                sum += frame_snapshot[k][x-1] + frame_snapshot[k][x] + frame_snapshot[k][x+1];
            if (sum <= 255) frame_snapshot[y][x] = 0;
            if (sum >= 2550) frame_snapshot[y][x] = 255;
        }
}

static void camera_search(void)
{
    int y, x, mid = MT9V03X_W / 2;
    for (y = 0; y <= LAST_Y; ++y) { left_edge[y] = 0; right_edge[y] = LAST_X; }
    top_row = MT9V03X_H;
    for (y = LAST_Y; y > 10; --y)
    {
        const uint8 *p = frame_snapshot[y];
        int l = mid, r = mid;
        if (y < MT9V03X_H - 40 && !p[mid] && !frame_snapshot[y-1][mid] &&
            !frame_snapshot[y-2][mid]) break;
        if (y < MT9V03X_H - 4)
        {
            if (left_edge[y+1]) l = left_edge[y+1] + 7;
            if (right_edge[y+1] != LAST_X) r = right_edge[y+1] - 7;
        }
        if (l > LAST_X) l = LAST_X;
        if (r < 0) r = 0;
        for (x = l; x > 2; --x)
            if (p[x] && !p[x-1] && !p[x-2]) { left_edge[y] = x-1; break; }
        for (x = r; x < LAST_X-2; ++x)
            if (p[x] && !p[x+1] && !p[x+2]) { right_edge[y] = x+1; break; }
        top_row = y;
    }
}

static int magnitude(int v) { return v < 0 ? -v : v; }

/* 沿稳定侧检查连续三段，另一侧按原文四种拐点的差值判断。 */
static int corner(const int *edge, int right, int upper)
{
    int y, k, step = upper ? -1 : 1;
    int tolerance = right && upper ? 5 : 3;
    int first = right && !upper ? 0 : 5;
    int rest = right && !upper ? 0 : (!right && upper ? 5 : 10);
    for (y = MT9V03X_H-5; y >= 10; --y)
    {
        for (k = 1; k <= 3; ++k)
        {
            int d = edge[y] - edge[y-k*step];
            if (right) d = -d;
            if (magnitude(edge[y+k*step] - edge[y+(k-1)*step]) > tolerance ||
                d < (k == 1 ? first : rest)) break;
        }
        if (k == 4) return y;
    }
    return 0;
}

static void bridge(int *edge, int y, int end)
{
    int x = edge[y], target = edge[end];
    int dx = magnitude(target-x), dy = y-end, step = target > x ? 1 : -1;
    int err = dx-dy;
    for (;;)
    {
        int twice = 2*err;
        edge[y] = x;
        frame_snapshot[y][x] = 0;
        if (x == target && y == end) break;
        if (twice > -dy) { err -= dy; x += step; }
        if (twice < dx) { err += dx; --y; }
    }
}

static uint8 camera_cross(void)
{
    int lb = corner(left_edge,0,0), lt = corner(left_edge,0,1);
    int rb = corner(right_edge,1,0), rt = corner(right_edge,1,1);
    if (lt < top_row || rt < top_row || lb <= lt || rb <= rt) return CAR_ELEM_NONE;
    bridge(left_edge,lb,lt);
    bridge(right_edge,rb,rt);
    return CAR_ELEM_CROSS;
}

uint8 car_camera_edges(int index, uint16 *left, uint16 *right, uint16 *y)
{
    int row;
    if (index < 0 || index > LAST_Y-top_row) return 0;
    row = LAST_Y-index;
    *left = (uint16)left_edge[row];
    *right = (uint16)right_edge[row];
    *y = (uint16)row;
    return 1;
}

/* 原文只建议用斜率或曲率。这里拟合双边有效行的中点直线，
 * 在可见段前方三分之一处计算像素误差，保留控制器原有的右正左负约定。 */
static uint8 camera_line_error(int16 *error)
{
    int y, n = 0, near_y = 0, far_y = 0;
    float sx = 0, sy = 0, sxy = 0, syy = 0, slope, offset;
    for (y = LAST_Y; y >= top_row; --y)
    {
        float x;
        if (!left_edge[y] || right_edge[y] == LAST_X || left_edge[y] >= right_edge[y]) continue;
        if (!n) near_y = y;
        far_y = y;
        x = (left_edge[y]+right_edge[y]-LAST_X)*0.5f;
        sx += x; sy += y; sxy += x*y; syy += y*y;
        ++n;
    }
    if (n < 3) return 0;
    slope = (n*sxy - sx*sy) / (n*syy - sy*sy);
    offset = sx/n + slope*((near_y+2*far_y)/3.0f - sy/n);
    *error = (int16)(offset + (offset < 0 ? -0.5f : 0.5f));
    return 1;
}

const char *car_camera_element_name(uint8 element)
{
    return element == CAR_ELEM_CROSS ? "CROSS" : "NONE";
}

void car_camera_init(car_state_t *state)
{
    state->camera_ok = 0;
    state->camera_frames = 0;
    state->first_gray = 0;
    state->good_frames = 0;
    state->frame_age = 0;
    state->track_error = 0;
    state->track_element = CAR_ELEM_NONE;
    memset(frame_snapshot, 0, sizeof(frame_snapshot));
    top_row = MT9V03X_H;
    if (mt9v03x_init() != 0) return;
    /* 保存库安装的 VSYNC 回调，再加门控；DMA/串口回调保持原样 */
    library_vsync = camera_vsync_handler;
    camera_vsync_handler = camera_vsync_guard;
    state->camera_ok = 1;
}

void car_camera_poll(car_state_t *state)
{
    uint32 age = (uint32)(car_control_time() - last_frame_tick);
    state->frame_age = (uint8)(age > 255 ? 255 : age);  /* 计数单位 10ms */

    if (state->camera_ok && mt9v03x_finish_flag)
    {
        uint8 valid;
        int16 error = 0;

        /* 标志为 1 时 DMA 已停止，VSYNC 门控阻止重启，复制快照不会被新帧覆盖 */
        memcpy(frame_snapshot, mt9v03x_image, sizeof(frame_snapshot));
        mt9v03x_finish_flag = 0;   /* 快照独立，允许下一次 VSYNC 启动 DMA */
        if (state->camera_frames < 0xFFFFFFFFU) ++state->camera_frames;

        camera_filter();
        if (state->camera_frames == 1) state->first_gray = raw_mean;
        camera_search();
        state->track_element = camera_cross();
        valid = camera_line_error(&error);
        state->track_error = error;
        if (!valid) state->good_frames = 0;
        else if (state->good_frames < 10) ++state->good_frames;
        state->frame_age = 0;
        last_frame_tick = car_control_time();
    }

    if (!state->camera_ok || state->frame_age >= CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS)
    {
        state->good_frames = 0;
    }
}
