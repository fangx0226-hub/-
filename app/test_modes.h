/**
 * @file    test_modes.h
 * @brief   编译期测试模式入口（P1 软件骨架）
 * @layer   app
 *
 * 模式选择在 config/hal_config.h（TEST_MODE_* 宏）编译期完成：
 *   - 非动力模式 CAMERA/OBSERVE/ENCODER/SERVO：编译期无电机解锁路径；
 *   - 动力模式 BENCH/TRACK_LOW/RUN：共用同一套 control/outlet/guard；
 *   - 单模块自检/扫掠动作集中在 test_modes.c，不建多套工程。
 */

#ifndef TEST_MODES_H
#define TEST_MODES_H

#include "app_types.h"

void test_modes_init(void);
void test_modes_10ms(uint32 now_tick);

#endif /* TEST_MODES_H */
