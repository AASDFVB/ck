/*
 * 应用核心：命令处理 + 1kHz 控制循环 + 状态上报。
 * 只依赖 bsp.h 与纯逻辑模块，可在 x86 host_test 上用 mock BSP 跑完整逻辑。
 */
#ifndef APP_H
#define APP_H

void app_init(void);
void app_poll(void); /* 主循环体：UART 解析 + 控制节拍 + CAN 反馈 + 状态上报 */

#endif /* APP_H */
