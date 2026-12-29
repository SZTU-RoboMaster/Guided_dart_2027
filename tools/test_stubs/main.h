#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

uint32_t HAL_GetTick(void);

/* 主机测试只编译并链接 DAP 邮箱模块；ARM 上由 CMSIS 提供屏障指令。 */
static inline void __DMB(void)
{
}

#endif
