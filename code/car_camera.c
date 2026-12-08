#include "car_modules.h"

/* 摄像头模块：多行黑边白路识别；不含环岛、交叉和单边补线。
 * 通过VSYNC入口保护已完成帧，复制为快照后才允许下一帧采集。
 */

/* 芯片手册描述752×480、10bit输出；本板使用逐飞模块的8位并口，
 * 保留库的188×120和配置协议，不能把裸芯片寄存器/引脚直接套到模块接口。
 * 逐飞库仍负责SCCB/UART配置、PCLK触发DMA和错误恢复。
 */
#if MT9V03X_W < 24 || MT9V03X_W > 752 || MT9V03X_H < 48 || MT9V03X_H > 480
#error Unsupported camera dimensions for this tracking algorithm
#endif
#if MT9V03X_IMAGE_SIZE > 65535
#error Camera image exceeds Seekfree DMA size limit
#endif

static uint8 frame_snapshot[MT9V03X_H][MT9V03X_W];
static callback_function library_vsync;
static uint32 last_frame_tick;

/* 已完成的DMA帧仍在使用时跳过新场同步，避免覆盖它。
 * ISR只做门控和库调用，不做拷贝、图像计算或刷屏。
 * 完成标志由库DMA回调置1，DMA此时已停止；主循环复制后清0。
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

static uint8 find_track(int16 *error)
{
    int row, x, low, high, threshold, start, end, width;
    int best_center, best_distance, distance, seed = MT9V03X_W / 2;
    int sum = 0, count = 0;
    // 从靠近车身的行往上扫描，每隔8行取样，减少计算量。
    for (row = MT9V03X_H - 15; row >= MT9V03X_H / 2; row -= 8)
    {
        // 找这一行最暗和最亮的灰度，用两者中点作为黑白分割阈值。
        low = 255;
        high = 0;
        for (x = 0; x < MT9V03X_W; ++x)
        {
            int value = frame_snapshot[row][x];
            if (value < low) low = value;
            if (value > high) high = value;
        }
        // 对比度太低时，不把整行强行判成赛道；35是待实车调整的阈值。
        if (high - low < 35) continue;
        threshold = (high + low) / 2;
        best_distance = MT9V03X_W;
        best_center = -1;
        x = 0;
        // 扫描所有连续白色区间；start包含在内，end指向区间后第一个像素。
        while (x < MT9V03X_W)
        {
            while (x < MT9V03X_W && frame_snapshot[row][x] <= threshold) ++x;
            start = x;
            while (x < MT9V03X_W && frame_snapshot[row][x] > threshold) ++x;
            end = x;
            width = end - start;
            // 拒绝触及图像边缘或小于20像素的区间，要求左右边界都在画面内。
            if (start < 2 || end > MT9V03X_W - 2 || width < 20) continue;
            /* 检查白区外侧相邻两点为暗色，减少细小噪点造成的误识别。 */
            if (frame_snapshot[row][start - 2] > threshold ||
                frame_snapshot[row][end + 1] > threshold) continue;
            // 同一行有多个白区时，选择最接近上一有效行中线的一个。
            distance = (start + end - 1) / 2 - seed;
            if (distance < 0) distance = -distance;
            if (distance < best_distance)
            {
                best_distance = distance;
                best_center = (start + end - 1) / 2;
            }
        }
        if (best_center >= 0)
        {
            seed = best_center;
            sum += seed;
            ++count;
        }
    }
    // 至少3行有效后求平均中线，再减去图像中心得到转向误差。
    if (count < 3) return 0;
    *error = (int16)(sum / count - MT9V03X_W / 2);
    return 1;
}
void car_camera_init(car_state_t *state)
{
    state->camera_ok = 0;
    state->camera_frames = 0;
    state->good_frames = 0;
    state->frame_age = 0;
    state->track_error = 0;
    memset(frame_snapshot, 0, sizeof(frame_snapshot));
    if (mt9v03x_init() != 0) return;
    // 保存库安装的VSYNC回调，再加门控；DMA/串口回调保持原样。
    library_vsync = camera_vsync_handler;
    camera_vsync_handler = camera_vsync_guard;
    state->camera_ok = 1;
}
void car_camera_poll(car_state_t *state)
{
    uint32 age = (uint32)(car_control_time() - last_frame_tick);
    state->frame_age = (uint8)(age > 255 ? 255 : age); // 计数单位10ms
    if (state->camera_ok && mt9v03x_finish_flag)
    {
        uint8 valid;
        // 标志为1时DMA已停止，VSYNC门控阻止重启，快照复制不会被新帧覆盖。
        memcpy(frame_snapshot, mt9v03x_image, sizeof(frame_snapshot));
        mt9v03x_finish_flag = 0; // 快照独立，允许下一次VSYNC启动DMA
        if (state->camera_frames < 0xFFFFFFFFU) ++state->camera_frames;
        valid = find_track(&state->track_error);
        state->frame_age = 0;
        last_frame_tick = car_control_time();
        if (valid)
        {
            if (state->good_frames < 10) ++state->good_frames;
        }
        else state->good_frames = 0;
    }
    if (!state->camera_ok || state->frame_age >= CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS) state->good_frames = 0;
}

