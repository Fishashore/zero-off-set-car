#ifndef CAR_CAMERA_H
#define CAR_CAMERA_H
#include "car_state.h"
void car_camera_init(car_state_t *state);
void car_camera_poll(car_state_t *state);
// 返回最近完整帧快照；初始化成功不等于已经收到图像，需检查camera_frames。
const uint8 *car_camera_frame(void);
#endif
