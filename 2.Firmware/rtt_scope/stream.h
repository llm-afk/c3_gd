#define FAST_FORMAT "C3_SCOPE_9F_V2"
static uint32_t fast_ring[4096];
typedef struct { uint32_t magic, seq; float angle[3], phase[3], volts, motor_c, board_c; uint32_t status; uint16_t ntc[2]; } scope_frame_t;
_Static_assert(sizeof(scope_frame_t)==52 && AXIS_FAST_HZ==10000, "scope format");
static void report_fast_pair(void)
{
    static uint32_t seq;
    scope_frame_t s={.magic=0x39504353u,.seq=seq++};
    for(unsigned i=0;i<3;i++) {
        unsigned status=latest.channel[i].status;
        s.status|=status<<(8*i);
        // CRC/header errors retain the actual 16-bit payload. No response has no angle.
        s.angle[i]=status==KTH_TIMEOUT ? NAN : latest.channel[i].raw*(360.f/65536.f);
        s.phase[i]=(2048.f-analog[i])*(1.f/GD_CODES_PER_A);
    }
    s.volts=bus();
    s.motor_c=motor();
    s.board_c=driver();
    s.ntc[0]=analog[4];s.ntc[1]=analog[5];
    SEGGER_RTT_WriteSkipNoLock(1,&s,sizeof s);
}
