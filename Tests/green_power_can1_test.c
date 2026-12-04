#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "green_power_can1.h"
int main(void)
{
    uint8_t data[8] = {0x13,0x00,0,0,0x12,0x34,0x56,0x78}, out[8];
    const uint32_t id = (1UL << 25U) | (1UL << 14U);
    GpCan1_Init();
    assert(!GpCan1_ControlReady());
    assert(!GpCan1_GetRaw(1U,0U,0U,out));
    assert(GpCan1_Observe(id,true,false,8U,data,0U));
    assert(GpCan1_GetRaw(1U,0U,14999U,out));
    assert(memcmp(data,out,8U)==0);
    assert(!GpCan1_GetRaw(1U,0U,15000U,out));
    assert(!GpCan1_Observe(id,false,false,8U,data,10U));
    assert(!GpCan1_Observe(id,true,true,8U,data,10U));
    assert(!GpCan1_Observe(id,true,false,3U,data,10U));
    assert(!GpCan1_Observe(1UL<<25U,true,false,8U,data,10U));
    assert(!GpCan1_Observe(id^(1UL<<25U),true,false,8U,data,10U));
    assert(!GpCan1_Observe(id,true,false,8U,0,10U));
    data[1]=0x77U;
    assert(!GpCan1_Observe(id,true,false,8U,data,10U));
    data[1]=0x60U;
    assert(GpCan1_Observe(id,true,false,8U,data,100U));
    assert(GpCan1_GetRaw(1U,0x60U,30099U,out));
    assert(!GpCan1_GetRaw(1U,0x60U,30100U,out));
    data[1]=0x1EU;
    assert(GpCan1_Observe(id,true,false,8U,data,100U));
    assert(GpCan1_GetRaw(1U,0x1EU,80099U,out));
    GpCan1_Tick(80100U);
    assert(!GpCan1_GetRaw(1U,0x1EU,80100U,out));
    data[1]=0x01U;
    uint32_t wrap = 0xFFFFFFF0U;
    assert(GpCan1_Observe(id,true,false,8U,data,wrap));
    assert(GpCan1_GetRaw(1U,1U,wrap+14999U,out));
    assert(!GpCan1_GetRaw(1U,1U,wrap+15000U,out));
    assert(!GpCan1_ControlReady());
    puts("Green Power CAN1 raw receiver tests passed");
    return 0;
}
