#include <assert.h>
#include "../fw/fixture_temp.h"
volatile bool fixture_motor_seen;
int main(void) {
    for(unsigned raw=0; raw<=4096; raw++) {
        bool normal=raw>462 && raw<2700;
        fixture_motor_seen=false;
        assert(fixture_motor_input(raw)==(normal || (raw>=4000 && raw<=4095)));
        fixture_motor_seen=true;
        assert(fixture_motor_input(raw)==normal);
    }
    return 0;
}
