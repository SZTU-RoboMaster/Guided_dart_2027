#ifndef LORA_TELEMETRY_H__
#define LORA_TELEMETRY_H__

/* 初始化保活和飞行遥测调度器。 */
void lora_telemetry_init(void);

/* 主循环调用：保活 1 Hz，遥测预览 10 Hz。 */
void lora_telemetry_process(void);

/* 收到上行控制帧后短暂停发预览，让应答和后续请求优先占用空口。 */
void lora_telemetry_pause(void);

#endif /* LORA_TELEMETRY_H__ */
