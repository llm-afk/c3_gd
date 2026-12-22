// Native plant only. stdout is a binary stream of 20-byte replies for comparison.
#define PDO_SIM
#include "pdo_test.c"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

static void control(uint8_t action)
{
    uint8_t request[8] = {CS_W_2, 2, 0x20, 0, action}, reply[8];
    CHECK(sim_frame(0x601, request, 8, reply) == 8 && reply[0] == CS_W_ACK);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    unsigned seconds = (unsigned)strtoul(argv[1], NULL, 10);
    CHECK(seconds && seconds <= 86400);
#ifdef _WIN32
    CHECK(_setmode(_fileno(stdout), _O_BINARY) != -1);
#endif
    sim_init();
    control(SYS_ENABLE);
    const uint32_t start = axis_fb.fast_tick;
    uint8_t target[16] = {0}, reply[20];
    target[12] = 200;
    target[14] = 25;
    for (unsigned i = 0; i < seconds * AXIS_SLOW_HZ; ++i) {
        const float pos = .01f * sinf((i % 2000) * AXIS_TWO_PI_F / 2000);
        memcpy(target, &pos, 4);
        CHECK(sim_frame(0x101, target, sizeof target, reply) == sizeof reply);
        CHECK(!memcmp(reply + 16, (uint8_t[4]){0}, 4));
        CHECK(fwrite(reply, 1, sizeof reply, stdout) == sizeof reply);
        sim_step(1);
        CHECK(!axis_fb.fault_latched && isfinite(axis_fb.output_torque_nm));
        if (i >= 3) CHECK(enabled && axis_fb.state == AXIS_MIT);
    }
    CHECK(axis_fb.fast_tick - start == seconds * AXIS_FAST_HZ);
    control(SYS_DISABLE);
    sim_step(5);
    CHECK(!enabled && axis_idle(&axis_fb) && !axis_fb.pwm_enabled && starts == 1);
    fprintf(stderr, "PASS %u s model, %u PDO replies, %u fast ticks, disabled\n",
            seconds, seconds * AXIS_SLOW_HZ, seconds * AXIS_FAST_HZ);
    return 0;
}
