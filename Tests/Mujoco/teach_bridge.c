#include "dr_teach_stream.h"
static dr_teach_stream_t stream;
#if defined(_WIN32)
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif
EXPORT void TR_Reset(void) {DrTeach_Init(&stream);}
EXPORT void TR_Release(unsigned now) {DrTeach_ReleaseStart(&stream,now);}
EXPORT unsigned TR_Byte(unsigned b) {return DrTeach_Byte(&stream,(uint8_t)b);}
EXPORT unsigned TR_Step(unsigned now,unsigned ready,float *q)
{
    unsigned result=DrTeach_Step(&stream,now,(uint8_t)ready,q);
    if(result)DrTeach_AcceptStep(&stream,now);
    return result;
}
EXPORT void TR_Status(unsigned *out)
{
    out[0]=stream.status.session;out[1]=stream.status.state;out[2]=stream.status.accepted;
    out[3]=stream.status.free;out[4]=stream.status.ms;out[5]=stream.status.error;
}
