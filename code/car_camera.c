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
static uint8 road_width[MT9V03X_H];
static uint8 camera_line_error(int16 *error, car_state_t *state)
{
    int y, n = 0, near_y = 0, far_y = 0, filled = 0;
    float sx = 0, sy = 0, sxy = 0, syy = 0, slope, offset;
    for (y = LAST_Y; y >= top_row; --y)
    {
        int l = left_edge[y], r = right_edge[y], w = road_width[y];
        float x;
        if (l >= r) continue;
        if (!l || r == LAST_X)
        {
            /* Only infer an edge if the learned width would clip at the image border. */
            if (!state->running || state->track_element != CAR_ELEM_NONE ||
                !w || (!l && r == LAST_X) || r-l > w+8) continue;
            if (!l) l = r-w;
            else r = l+w;
            if (l+r < 0 || l+r > 2*LAST_X || !frame_snapshot[y][(l+r)/2]) continue;
            ++filled;
        }
        if (!n) near_y = y;
        far_y = y;
        x = (l+r-LAST_X)*0.5f;
        sx += x; sy += y; sxy += x*y; syy += y*y;
        ++n;
    }
    state->sharp_turn = 0;
    if (n < 3) return 0;
    slope = (n*sxy - sx*sy) / (n*syy - sy*sy);
    offset = sx/n + slope*((near_y+2*far_y)/3.0f - sy/n);
    /* Keep the centerline unchanged. Only boost steering on strong bends. */
    if (state->track_element == CAR_ELEM_NONE && n >= 12)
    {
        float shift = slope * (far_y - near_y);
        if (!filled && shift >= -10 && shift <= 10 && offset >= -8 && offset <= 8)
        {
            for (y=far_y; y<=near_y; ++y)
            {
                int w = right_edge[y]-left_edge[y];
                if (!left_edge[y] || right_edge[y] == LAST_X || w < 16) continue;
                road_width[y] = (uint8)(road_width[y] ? (3*road_width[y]+w+2)/4 : w);
            }
        }
        state->sharp_turn = (filled >= 6 && (offset <= -20 || offset >= 20)) ||
                            (shift < -24.0f && offset <= -12.0f) ||
                            (shift > 24.0f && offset >= 12.0f);
    }
    *error = (int16)(offset + (offset < 0 ? -0.5f : 0.5f));
    return 1;
}

/* Left island, approached along the right tangent. Learn the lane width
 * on the approach, then count two separate openings on the left. */
enum { L_FIRST=2, L_WAIT, L_ENTER, L_JOIN, L_ARC, L_OUT, L_EXIT, L_PASS, L_CLEAR };
static uint8 island, votes, entry_history, exit_fork;
static int guide;
static uint32 phase_start;
static int lane_width, strip, base_l, base_r;
static uint8 last_island, was_running;

const char *car_island_last(void)
{
    return car_camera_element_name(last_island);
}

int car_island_width(void) { return lane_width; }

static void island_set(uint8 phase, uint32 frame)
{
    island = phase;
    entry_history = exit_fork = 0;
    if (!phase || phase == L_FIRST) guide = 0;
    if (phase && phase != L_CLEAR) last_island = phase;
    phase_start = frame;
    votes = 0;
}

/* Look for a white branch above a dark island, with a dark right margin.
 * Preview is read-only. Steering still requires the first opening. */
static uint8 branch_left;
uint8 car_left_branch(void) { return branch_left; }

static uint8 left_branch_visible(void)
{
    int y, x, streak = 0;
    for (y = 28; y <= 62; ++y)
    {
        int road = 0, dark = 0, outside = 0;
        for (x = 12; x <= 94; ++x) road += frame_snapshot[y][x] != 0;
        for (x = 12; x < 44; ++x) dark += frame_snapshot[y+20][x] == 0;
        for (x = 166; x < 186; ++x) outside += frame_snapshot[y][x] == 0;
        if (road >= 78 && dark >= 24 && outside >= 16 &&
            frame_snapshot[y][110] && frame_snapshot[y+20][94])
        {
            if (++streak >= 5) return 1;
        }
        else streak = 0;
    }
    return 0;
}

/* Follow a continuous lane from the near field to the bend. Never
 * synthesize steering from a missing image or a disconnected patch. */
static int straight_half[MT9V03X_H];
static void island_arc_error(uint8 *valid, int16 *error)
{
    int y, mid = MT9V03X_W/2, prev_width = 0, clipped = 0;
    int sum = 0, count = 0, misses = 0;
    /* Keep the search seed centered, steer one third from the left. */
    int third = island == L_JOIN || island == L_ARC;
    int lost = 0, near_sum = 0, near_count = 0;
    for (y = 98; y >= 44; --y)
    {
        const uint8 *p = frame_snapshot[y];
        int l = mid, r = mid, width, next;
        if (!p[mid])
        {
            lost = 0;
            if (++misses > 2) break;
            continue;
        }
        while (l > 0 && p[l-1]) --l;
        while (r < LAST_X && p[r+1]) ++r;
        width = r-l+1;
        if (width < 14) break;
        if (third && !l && r < LAST_X-2)
        {
            /* Only a connected white lane with a visible opposite edge. */
            if (++lost >= 5)
            {
                *error = -40;
                *valid = 1;
                return;
            }
            continue;
        }
        lost = 0;
        /* At the right opening follow the visible inner edge to the tangent. */
        if (l > 2 && straight_half[y] &&
            (r == LAST_X || width > 2*straight_half[y]+12))
        {
            next = l+straight_half[y];
            prev_width = 2*straight_half[y];
            clipped = 0;
        }
        else if (r == LAST_X) break;
        else if (l == 0)
        {
            if (!prev_width || ++clipped > 10 || mid >= MT9V03X_W/2 ||
                width > prev_width+4) break;
            next = r+1-prev_width/2;
        }
        else
        {
            if (prev_width && magnitude(width-prev_width) > 12) break;
            next = (l+r+1)/2;
            prev_width = width;
            clipped = 0;
        }
        if (next < 2 || next > LAST_X-2 ||
            (y < 96 && magnitude(next-mid) > 7)) break;
        mid = next;
        misses = 0;
        if (third)
        {
            int offset = l + (r == LAST_X ? (2*straight_half[y]+1)/3 : (r-l+1)/3) - MT9V03X_W/2;
            if (y <= 60) { sum += offset; ++count; }
            else { near_sum += offset; ++near_count; }
        }
        else if (y <= 60) { sum += mid-MT9V03X_W/2; ++count; }
    }
    if (third && count < 6 && near_count >= 6)
    {
        sum = near_sum;
        count = near_count;
    }
    if (count >= 6)
    {
        int aim = sum/count;
        if (aim < -40) aim = -40;
        if (aim > 40) aim = 40;
        *error = (int16)aim;
        *valid = 1;
    }
}

/* Three hits in five frames to assert; three misses in a row to release. */
static void update_branch(uint8 hit)
{
    static uint8 history;
    uint8 bits, hits = 0;
    history = (uint8)(((history << 1) | hit) & 31);
    for (bits = history; bits; bits >>= 1) hits += bits & 1;
    if (hits >= 3) branch_left = 1;
    else if (!(history & 7)) branch_left = 0;
}


/* Fit the intact right edge across the approach; tolerate short gaps. */
static int right_straight(void)
{
    int y, first = -1, last = 0, good = 0, rise, span;
    for (y=strip-24; y<=strip+10; ++y)
        if (right_edge[y] < LAST_X && right_edge[y] > MT9V03X_W/2)
        {
            if (first < 0) first = y;
            last = y;
        }
    span = last-first;
    if (span < 24) return 0;
    rise = right_edge[last]-right_edge[first];
    if (rise < -6 || rise > span*2) return 0;
    for (y=first; y<=last; ++y)
        if (right_edge[y] < LAST_X &&
            magnitude((right_edge[y]-right_edge[first])*span-rise*(y-first)) <= 5*span)
            ++good;
    return good*5 >= 4*(span+1);
}

/* Lower corner: open edge above, continuous edge below. */
static int fork_row(const int *edge, int right)
{
    int y, k, hits, jump = lane_width/8;
    if (jump < 10) jump = 10;
    for (y=91; y>=32; --y)
    {
        if (edge[y+3] <= 2 || edge[y+3] >= LAST_X-2 ||
            magnitude(edge[y+6]-edge[y+3]) > 6) continue;
        hits = 0;
        for (k=1; k<=5; ++k)
        {
            int d = edge[y-k]-edge[y+3];
            if ((right ? d : -d) >= jump && frame_snapshot[y-k][MT9V03X_W/2]) ++hits;
        }
        if (hits >= 4) return y;
    }
    return 0;
}

/* Virtual center from near lane to the left fork, sampled at row 56.
 * Keep the last guide through brief corner loss, then blend into the arc. */
static void entry_guide(uint8 *valid, int16 *error, uint32 age)
{
    int row = fork_row(left_edge, 0), aim, near_x = 0;
    island_arc_error(valid,error);
    if (!*valid || (island == L_ENTER && age >= 22U)) return;
    if (row && island == L_ENTER)
    {
        if (left_edge[98] && right_edge[98] < LAST_X)
            near_x = (left_edge[98]+right_edge[98]-LAST_X)/2;
        aim = left_edge[row-4]+lane_width/4-MT9V03X_W/2;
        if (row < 56) aim = near_x+(aim-near_x)*42/(98-row);
        if (aim < -46) aim = -46;
        if (aim > -42) aim = -42;
        guide = guide ? (3*guide+aim)/4 : aim;
    }
    if (!guide) guide = -44;
    aim = guide;
    if (*error > aim) *error = (int16)aim;
}

/* Second opening only: follow the white run attached to the road.
 * An inset branch may never reach the fixed left preview window. */
static int inset_left_fork(void)
{
    int y, streak = 0, jump = lane_width/(island == L_WAIT ? 10 : 8);
    if (jump < 10) jump = 10;
    for (y=24; y<=78; ++y)
    {
        const uint8 *p = frame_snapshot[y], *below = frame_snapshot[y+14];
        int x = MT9V03X_W/2, dark = 0, k;
        if (p[x] && below[x] && right_edge[y] < LAST_X-2 &&
            right_edge[y] > x+6 && right_edge[y+14] < LAST_X-2 &&
            magnitude(right_edge[y+14]-right_edge[y]) <= 18)
        {
            while (x && p[x-1]) --x;
            if (x+jump < MT9V03X_W/2 && left_edge[y+14] >= x+jump)
                for (k=x; k<x+jump; ++k) dark += !below[k];
        }
        if (dark*4 >= jump*3)
        {
            if (++streak >= (island == L_WAIT ? 3 : 4)) return 1;
        }
        else streak = 0;
    }
    return 0;
}

/* Require a continuous near-field edge, not a white opening at x=0. */
static int exit_edge_visible(int left)
{
    int y, run = 0, prev = 0;
    for (y=94; y>=72; --y)
    {
        int x = left ? left_edge[y] : LAST_X-right_edge[y];
        if (x > 2 && x < MT9V03X_W/2 && frame_snapshot[y][MT9V03X_W/2])
        {
            run = run && magnitude(x-prev) <= 5 ? run+1 : 1;
            if (run >= 6) return 1;
        }
        else run = 0;
        prev = x;
    }
    return 0;
}

static int exit_left, exit_right;

static void exit_turn(uint8 *valid, int16 *error)
{
    /* A clipped left edge may invalidate ordinary two-edge tracking. */
    if (*valid || exit_right)
    {
        *valid = 1;
        *error = -50;
    }
}

static void island_update(uint8 running, uint32 frame, uint8 *element,
                          uint8 *valid, int16 *error)
{
    int y, l=0, r=0, white=0, n=0, width=0, gap, wide, normal, row;
    uint32 age = frame - phase_start;
    update_branch(*element != CAR_ELEM_CROSS && left_branch_visible());
    if (running && !was_running) last_island = 0;
    was_running = running;
    if (!running || *element == CAR_ELEM_CROSS ||
        (island && age > (island == L_ARC ? 600U : 160U)))
    {
        island_set(0, frame);
        if (!running && lane_width)
        {
            lane_width = 0;
            for (y=44; y<=98; ++y) straight_half[y] = 0;
        }
        return;
    }
    if (island == L_CLEAR)
    {
        if (age >= 18U && !branch_left) island_set(0, frame);
        return;
    }
    /* Select one strip with visible margins on approach. Never count
       the same opening twice by switching strips during the maneuver. */
    for (row = lane_width ? strip : 84; row >= 44; row -= 20)
    {
        l = r = white = n = 0;
        for (y = row; y < row+16; ++y)
        {
            if (!frame_snapshot[y][MT9V03X_W/2]) continue;
            ++white;
            l += left_edge[y]; r += right_edge[y];
            if (left_edge[y] && right_edge[y] < LAST_X) ++n;
        }
        if (white < 12)
        {
            if (lane_width) break;
            continue;
        }
        l /= white; r /= white; width = r-l;
        if (!island && n >= 12 && width >= 30 && l >= 13 && r <= LAST_X-13 &&
            magnitude(l+r-LAST_X) <= 28 && *valid && magnitude(*error) <= 16 &&
            (!lane_width || magnitude(width-lane_width) <= 6))
        {
            /* Learn perspective only on a centered approach. */
            for (y=44; y<=98; ++y)
                if (left_edge[y] && right_edge[y] < LAST_X &&
                    magnitude(left_edge[y]+right_edge[y]-LAST_X) <= 12 &&
                    right_edge[y]-left_edge[y] >= 16)
                    straight_half[y] = (right_edge[y]-left_edge[y]-1)/2;
            strip = row;
            base_l = lane_width ? (7*base_l+l+4)/8 : l;
            base_r = lane_width ? (7*base_r+r+4)/8 : r;
            lane_width = base_r-base_l;
        }
        if (lane_width) break;
    }
    if (!lane_width || white < 12)
    {
        votes = 0;
        entry_history = 0;
        if (island) *element = island;
        if (island == L_ENTER)
            entry_guide(valid,error,age);
        else if (island == L_JOIN || island == L_ARC || island == L_OUT || island == L_EXIT)
        {
            island_arc_error(valid,error);
            if (island == L_OUT || island == L_EXIT) exit_turn(valid,error);
        }
        return;
    }
    gap = lane_width/6;
    if (gap > base_l*2/3) gap = base_l*2/3;
    if (gap > (LAST_X-base_r)*2/3) gap = (LAST_X-base_r)*2/3;
    if (gap < 8) gap = 8;
    wide = width > lane_width + gap && base_l-l >= gap &&
           magnitude(r-base_r) <= 8 && r < LAST_X-2;
    normal = n >= 10 && magnitude(width-lane_width) <= gap;
    /* Only the approach uses the narrower opening threshold. */
    if (!island || island == L_FIRST || island == L_WAIT)
    {
        int entry_gap = (5*gap+7)/8;
        wide = width > lane_width+entry_gap && base_l-l >= entry_gap &&
               magnitude(r-base_r) <= 12 && r < LAST_X-2;
        if (wide) normal = 0;
    }
    if (!island || island == L_WAIT)
    {
        int opening = wide || (island == L_WAIT && (branch_left || inset_left_fork()));
        int hit = opening && right_straight();
        uint8 bits;
        /* Steer on the first second-fork hit; confirm with three in five. */
        entry_history = (uint8)(((entry_history << 1) | hit) & 31);
        votes = 0;
        for (bits=entry_history; bits; bits >>= 1) votes += bits & 1;
        if (votes >= 3) island_set(island ? L_ENTER : L_FIRST,frame);
        else if (island == L_WAIT && *valid && votes &&
                 (entry_history & (votes == 1 ? 3 : 7)))
        {
            int early = votes == 1 ? -16 : -28;
            if (*error > early) *error = (int16)early;
        }
        else if (!island && hit && *valid)
            *error = (int16)(r-(LAST_X+lane_width)/2);
    }
    else if (island == L_FIRST || island == L_PASS)
    {
        votes = normal && (island == L_FIRST || (!branch_left && !inset_left_fork() &&
                right_straight() && magnitude(l+r-LAST_X) <= 14)) ? votes+1 : 0;
        if (votes >= 3) island_set(island == L_FIRST ? L_WAIT : L_CLEAR,frame);
    }
    else if (island == L_ENTER)
    {
        votes = age >= 14U && !branch_left && !wide && normal ? votes+1 : 0;
        if (votes >= 3 || age >= 22U) island_set(L_JOIN,frame);
    }
    else if (island == L_JOIN)
    {
        votes = *valid && !wide && r < LAST_X-2 ? votes+1 : 0;
        if (age >= 8U && (votes >= 3 || age >= 20U)) island_set(L_ARC,frame);
    }
    else if (island == L_ARC || island == L_OUT)
    {
        int open_right = l > 2 && width > lane_width+gap &&
                         r-base_r >= gap && l <= base_l+8;
        if (island == L_ARC)
        {
            votes = age > 12U && (open_right || (fork_row(right_edge,1) &&
                    l > 2 && !wide)) ? votes+1 : 0;
            if (votes >= 2) island_set(L_OUT,frame);
        }
        else
        {
            votes = open_right ? votes+1 : 0;
            if (votes >= 2) island_set(L_EXIT,frame);
            else if (age > 12U && !open_right) island_set(L_ARC,frame);
        }
    }
    else if (island == L_EXIT)
    {
        /* Remember the fork even when it leaves the image before the edge returns. */
        if (!exit_fork)
        {
            votes = (wide || branch_left || inset_left_fork()) && right_straight() ? votes+1 : 0;
            if (votes >= 2) { exit_fork = 1; votes = 0; }
        }
        if (exit_fork)
        {
            votes = exit_left ? votes+1 : 0;
            if (votes >= 2) island_set(L_PASS,frame);
        }
    }
    if (!island || island == L_CLEAR) return;
    *element = island;
    age = frame-phase_start;
    if (island == L_ENTER)
        entry_guide(valid,error,age);
    else if (island == L_JOIN || island == L_ARC || island == L_OUT)
    {
        island_arc_error(valid,error);
        /* Start gently on the first exit vote, keep two votes to confirm. */
        if (island == L_ARC && votes == 1 && *valid && *error > -16) *error = -16;
        if (island == L_OUT) exit_turn(valid,error);
    }
    else if ((island == L_FIRST && wide) || (island == L_PASS && r < LAST_X-2))
    {
        *error = (int16)(r-(LAST_X+lane_width)/2);
        *valid = 1;
    }
    else if (island == L_EXIT)
    {
        island_arc_error(valid,error);
        exit_turn(valid,error);
    }
}

const char *car_camera_element_name(uint8 element)
{
    static const char *names[] = {"NONE","CROSS","L-FIRST","L-WAIT","L-ENTER","L-JOIN","L-ARC","L-OUT","L-EXIT","L-PASS","L-CLEAR"};
    return element <= L_CLEAR ? names[element] : "NONE";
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
    memset(road_width, 0, sizeof(road_width));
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
        if (island == L_ARC || island == L_OUT || island == L_EXIT)
        {
            exit_left = exit_edge_visible(1);
            exit_right = exit_edge_visible(0);
        }
        state->track_element = camera_cross();
        valid = camera_line_error(&error, state);
        // island_update(state->running, state->camera_frames, &state->track_element, &valid, &error);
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
