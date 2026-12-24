#pragma once
static unsigned tokens, delays, busy;
static int task_id;
static TaskHandle_t xTaskGetCurrentTaskHandle(void){return &task_id;}
static void vTaskNotifyGiveFromISR(TaskHandle_t t,BaseType_t *wake){
 assert(t==&task_id);
 tokens++;
 *wake=pdTRUE;
}
static unsigned ulTaskNotifyTake(BaseType_t clear,unsigned wait){
 assert(clear && (wait==0 || wait==4));
 unsigned n=tokens;
 tokens=0;
 if(!n) now_ms+=wait;
 return n;
}
static void vTaskDelay(unsigned n){
 assert(n==1);
 ++now_ms;
 ++delays;
 if(busy==1) busy=0;
}
